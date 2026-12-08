// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The 72-bit messages of JT65, JT9 and JT4 (WSJT-X lib/packjt.f90): 12 six-bit symbols. Standard messages (two calls and a
//! locator / report / RO / RRR / 73), CQ / QRZ / DE (also CQ nnn, CQ DX, CQ aa), free text of up to 13 characters.
//! Port of the message part of core/src/hfdig/hfdig_wsjt.cpp.

const NBASE: i64 = 37 * 36 * 10 * 27 * 27 * 27; // 262177560
const NGBASE: i32 = 180 * 180;
const DE_CODE: i64 = 267_796_945;
const CALL_CHARS: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ ";
const TEXT_CHARS: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ +-./?";

fn nchar(c: u8) -> i64 {
    match c {
        b'0'..=b'9' => i64::from(c - b'0'),
        b'A'..=b'Z' => i64::from(c - b'A') + 10,
        b'a'..=b'z' => i64::from(c - b'a') + 10,
        _ => 36,
    }
}

fn upper_collapse(s: &str) -> String {
    s.to_ascii_uppercase()
        .split_whitespace()
        .collect::<Vec<_>>()
        .join(" ")
}

fn pack_call(call: &str) -> Option<i64> {
    match call {
        "CQ" => return Some(NBASE + 1),
        "QRZ" => return Some(NBASE + 2),
        "DE" => return Some(DE_CODE),
        _ => {}
    }
    let mut c: Vec<u8> = call.as_bytes().to_vec();
    if call.starts_with("3DA0") {
        c = [b"3D0".as_slice(), &c[4..]].concat();
    }
    if c.len() > 6 {
        return None;
    }
    if c.len() >= 3 && c.starts_with(b"3X") && c[2].is_ascii_uppercase() {
        c = [b"Q".as_slice(), &c[2..]].concat();
    }
    c.resize(6, b' ');
    let tmp: Vec<u8> = if c[2].is_ascii_digit() {
        c
    } else if c[1].is_ascii_digit() {
        if c[5] != b' ' {
            return None;
        }
        [b" ".as_slice(), &c[..5]].concat()
    } else {
        return None;
    };
    let tmp: Vec<u8> = tmp.iter().map(u8::to_ascii_uppercase).collect();
    let l = |c: u8| c.is_ascii_uppercase() || c == b' ';
    let d = |c: u8| c.is_ascii_digit();
    let ok = (l(tmp[0]) || d(tmp[0]))
        && (if l(tmp[1]) && tmp[1] != b' ' {
            true
        } else {
            d(tmp[1])
        })
        && d(tmp[2])
        && l(tmp[3])
        && l(tmp[4])
        && l(tmp[5]);
    if !ok {
        return None;
    }
    let mut n = nchar(tmp[0]);
    n = 36 * n + nchar(tmp[1]);
    n = 10 * n + nchar(tmp[2]);
    n = 27 * n + nchar(tmp[3]) - 10;
    n = 27 * n + nchar(tmp[4]) - 10;
    n = 27 * n + nchar(tmp[5]) - 10;
    Some(n)
}

fn unpack_call(n: i64) -> String {
    if !(0..NBASE).contains(&n) {
        return String::new();
    }
    let mut w = [b'.'; 6];
    let mut v = n;
    for k in (3..6).rev() {
        w[k] = CALL_CHARS[(v % 27 + 10) as usize];
        v /= 27;
    }
    w[2] = CALL_CHARS[(v % 10) as usize];
    v /= 10;
    w[1] = CALL_CHARS[(v % 36) as usize];
    v /= 36;
    w[0] = CALL_CHARS[v as usize];
    let mut s = String::from_utf8_lossy(&w).trim().to_owned();
    if s.starts_with("3D0") {
        s = format!("3DA0{}", &s[3..]);
    }
    if s.len() >= 2 && s.starts_with('Q') && s.as_bytes()[1].is_ascii_uppercase() {
        s = format!("3X{}", &s[1..]);
    }
    s
}

fn num(s: &str) -> Option<i32> {
    if s.is_empty() || s.len() > 3 {
        return None;
    }
    let (sg, rest) = match s.as_bytes()[0] {
        b'-' => (-1, &s[1..]),
        b'+' => (1, &s[1..]),
        _ => (1, s),
    };
    if rest.is_empty() || !rest.bytes().all(|c| c.is_ascii_digit()) {
        return None;
    }
    Some(sg * rest.parse::<i32>().ok()?)
}

/// The locator / report field -> 15 bits.
pub fn pack_grid15(g0: &str) -> Option<i32> {
    if g0.is_empty() {
        return Some(NGBASE + 1);
    }
    if g0.starts_with('-') {
        if let Some(n) = num(g0)
            && (1..=30).contains(&-n)
        {
            return Some(NGBASE + 1 - n);
        }
    } else if let Some(r) = g0.strip_prefix("R-") {
        if let Some(n) = num(&format!("-{r}"))
            && (1..=30).contains(&-n)
        {
            return Some(NGBASE + 31 - n);
        }
    } else if g0 == "RO" {
        return Some(NGBASE + 62);
    } else if g0 == "RRR" {
        return Some(NGBASE + 63);
    } else if g0 == "73" {
        return Some(NGBASE + 64);
    }
    // other reports travel as the "locators" KA00 .. KA99 / LA00 .. LA99
    let mut g = g0.to_owned();
    let (n, r) = if let Some(n) = num(g0) {
        (n, false)
    } else if let Some(n) = g0.strip_prefix('R').and_then(num) {
        (n, true)
    } else {
        (99, false)
    };
    if (-50..=49).contains(&n) {
        g = format!("{}{:02}", if r { "LA" } else { "KA" }, n + 50);
    }
    let b = g.as_bytes();
    if b.len() != 4
        || !(b'A'..=b'R').contains(&b[0])
        || !(b'A'..=b'R').contains(&b[1])
        || !b[2].is_ascii_digit()
        || !b[3].is_ascii_digit()
    {
        return None;
    }
    let x0 = 20 * i32::from(b[0] - b'A') + 2 * i32::from(b[2] - b'0');
    let y0 = 10 * i32::from(b[1] - b'A') + i32::from(b[3] - b'0');
    let dlong = 180.0 - (f64::from(x0) + 1.0 + 1.0 / 24.0);
    let lon = dlong as i32; // truncates toward zero, as Fortran int()
    Some(((lon + 180) / 2) * 180 + y0)
}

pub fn unpack_grid15(ng: i32) -> String {
    if (0..32400).contains(&ng) {
        let y = ng % 180;
        let a = ng / 180;
        let dlong = a * 2 - 180 + 2;
        let x = 180 - dlong;
        if !(0..360).contains(&x) {
            return String::new();
        }
        let g = [
            b'A' + (x / 20) as u8,
            b'A' + (y / 10) as u8,
            b'0' + ((x / 2) % 10) as u8,
            b'0' + (y % 10) as u8,
        ];
        let v = i32::from(g[2] - b'0') * 10 + i32::from(g[3] - b'0') - 50;
        if g[0] == b'K' && g[1] == b'A' {
            return format!("{v:+03}");
        }
        if g[0] == b'L' && g[1] == b'A' {
            return format!("R{v:+03}");
        }
        return String::from_utf8_lossy(&g).into_owned();
    }
    let n = ng - NGBASE - 1;
    match n {
        1..=30 => format!("-{n:02}"),
        31..=60 => format!("R-{:02}", n - 30),
        61 => "RO".into(),
        62 => "RRR".into(),
        63 => "73".into(),
        _ => String::new(),
    }
}

/// Text -> 12 six-bit symbols. Always succeeds (what is not a standard message goes as free text).
pub fn pack(text: &str) -> [u8; 12] {
    let mut msg = upper_collapse(text);
    msg.truncate(22);
    let mb = msg.as_bytes().to_vec();
    if msg.starts_with("CQ ")
        && mb.len() >= 4
        && mb[3].is_ascii_digit()
        && (mb.len() == 4 || mb[4] == b' ')
    {
        msg = format!("CQ 00{}", &msg[3..]);
    }
    if msg.starts_with("CQ DX ") {
        msg.replace_range(2..3, "9");
    }
    let mb = msg.as_bytes().to_vec();
    if mb.len() >= 6
        && msg.starts_with("CQ ")
        && mb[3].is_ascii_uppercase()
        && mb[4].is_ascii_uppercase()
        && mb[5] == b' '
    {
        msg = format!("E9{}", &msg[3..]);
    }
    let mut w: Vec<String> = msg.split(' ').map(str::to_owned).collect();
    let (mut nc1, mut nc2, mut ng) = (0i64, 0i64, 0i32);
    let mut done = false;
    if w.len() >= 3 && w[0] == "CQ" && w[1].len() == 3 && w[1].bytes().all(|c| c.is_ascii_digit()) {
        nc1 = NBASE + 3 + w[1].parse::<i64>().unwrap_or(0);
        let c3 = w.get(3).cloned().unwrap_or_default();
        if let (Some(n2), true, Some(g)) = (pack_call(&w[2]), w.len() <= 4, pack_grid15(&c3)) {
            nc2 = n2;
            ng = g;
            done = true;
        }
    } else if (2..=4).contains(&w.len()) {
        let mut c3 = w.get(2).cloned().unwrap_or_default();
        if w.len() == 4 && w[3] == "OOO" {
            w.pop();
        } else if w.len() == 4 {
            c3 = "~".into();
        }
        if let (Some(a), Some(b), Some(g)) = (pack_call(&w[0]), pack_call(&w[1]), pack_grid15(&c3))
            && b < NBASE
        {
            nc1 = a;
            nc2 = b;
            ng = g;
            done = true;
        }
    }
    if !done {
        let mut t: Vec<u8> = msg.bytes().take(13).collect();
        t.resize(13, b' ');
        let code = |c: u8| TEXT_CHARS.iter().position(|&x| x == c).unwrap_or(36) as i64;
        let (mut a1, mut a2, mut a3) = (0i64, 0i64, 0i64);
        for &c in &t[0..5] {
            a1 = a1 * 42 + code(c);
        }
        for &c in &t[5..10] {
            a2 = a2 * 42 + code(c);
        }
        for &c in &t[10..13] {
            a3 = a3 * 42 + code(c);
        }
        nc1 = a1 + a1 + i64::from(a3 & 32768 != 0);
        nc2 = a2 + a2 + i64::from(a3 & 65536 != 0);
        ng = (a3 & 32767) as i32 + 32768;
    }
    [
        ((nc1 >> 22) & 63) as u8,
        ((nc1 >> 16) & 63) as u8,
        ((nc1 >> 10) & 63) as u8,
        ((nc1 >> 4) & 63) as u8,
        (4 * (nc1 & 15) + ((nc2 >> 26) & 3)) as u8,
        ((nc2 >> 20) & 63) as u8,
        ((nc2 >> 14) & 63) as u8,
        ((nc2 >> 8) & 63) as u8,
        ((nc2 >> 2) & 63) as u8,
        (16 * (nc2 & 3) + i64::from((ng >> 12) & 15)) as u8,
        ((ng >> 6) & 63) as u8,
        (ng & 63) as u8,
    ]
}

/// 12 symbols -> (text, free text); empty text when not a valid message.
pub fn unpack(d: &[u8]) -> (String, bool) {
    let d: Vec<i64> = d.iter().take(12).map(|&v| i64::from(v & 63)).collect();
    if d.len() < 12 {
        return (String::new(), false);
    }
    let nc1 = (d[0] << 22) + (d[1] << 16) + (d[2] << 10) + (d[3] << 4) + ((d[4] >> 2) & 15);
    let nc2 = ((d[4] & 3) << 26)
        + (d[5] << 20)
        + (d[6] << 14)
        + (d[7] << 8)
        + (d[8] << 2)
        + ((d[9] >> 4) & 3);
    let ng = (((d[9] & 15) << 12) + (d[10] << 6) + d[11]) as i32;
    if ng >= 32768 {
        let (mut a1, mut a2, mut a3) = (nc1, nc2, i64::from(ng & 32767));
        if a1 & 1 != 0 {
            a3 += 32768;
        }
        a1 /= 2;
        if a2 & 1 != 0 {
            a3 += 65536;
        }
        a2 /= 2;
        let mut t = [b' '; 13];
        for i in (0..5).rev() {
            t[i] = TEXT_CHARS[(a1 % 42) as usize];
            a1 /= 42;
        }
        for i in (5..10).rev() {
            t[i] = TEXT_CHARS[(a2 % 42) as usize];
            a2 /= 42;
        }
        for i in (10..13).rev() {
            t[i] = TEXT_CHARS[(a3 % 42) as usize];
            a3 /= 42;
        }
        return (String::from_utf8_lossy(&t).trim_end().to_owned(), true);
    }
    if nc1 > DE_CODE || nc2 >= NBASE {
        return (String::new(), false);
    }
    let c2 = unpack_call(nc2);
    let c1 = if nc1 < NBASE {
        unpack_call(nc1)
    } else if nc1 == NBASE + 1 {
        "CQ".into()
    } else if nc1 == NBASE + 2 {
        "QRZ".into()
    } else if nc1 == DE_CODE {
        "DE".into()
    } else {
        let f = nc1 - NBASE - 3;
        if (0..=999).contains(&f) {
            format!("CQ {f:03}")
        } else {
            return (String::new(), false);
        }
    };
    if c1.is_empty() || c2.is_empty() {
        return (String::new(), false);
    }
    let grid = unpack_grid15(ng);
    let mut msg = format!("{c1} {c2}");
    if !grid.is_empty() {
        msg = format!("{msg} {grid}");
    }
    if msg.starts_with("CQ9DX ") {
        msg.replace_range(2..3, " ");
    }
    let mb = msg.as_bytes();
    if mb.len() >= 5
        && msg.starts_with("E9")
        && mb[2].is_ascii_uppercase()
        && mb[3].is_ascii_uppercase()
        && mb[4] == b' '
    {
        msg = format!("CQ {}", &msg[2..]);
    }
    if msg.starts_with("CQ 00") && msg.len() > 5 && msg.as_bytes()[5].is_ascii_digit() {
        msg = format!("CQ {}", &msg[5..]);
    }
    (msg, false)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jt_messages_round_trip() {
        for m in [
            "CQ K1ABC FN42",
            "K1ABC W9XYZ -12",
            "W9XYZ K1ABC R-05",
            "CQ DX G4ABC IO91",
            "TNX BOB 73 GL",
            "K1ABC W9XYZ RRR",
            "K1ABC W9XYZ 73",
            "K1ABC W9XYZ +05",
            "QRZ W9XYZ EN37",
        ] {
            let s = pack(m);
            assert_eq!(unpack(&s).0, m, "{m}");
        }
        assert!(unpack(&pack("TNX BOB 73 GL")).1);
    }
}
