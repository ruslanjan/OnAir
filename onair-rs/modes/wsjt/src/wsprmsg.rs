// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! WSPR's 50-bit messages (types 1, 2 and 3) and the 15-bit call hash (Bob Jenkins' lookup3 `hashlittle`, as WSJT-X's nhash.c).
//! Port of core/src/hfdig/hfdig_wspr.cpp (after WSJT-X wsprsim_utils.c / wsprd_utils.c and JTEncode).

use std::collections::BTreeMap;

/// lookup3 hashlittle() (public domain).
pub fn nhash(key: &[u8], initval: u32) -> u32 {
    let mut a = 0xdead_beefu32
        .wrapping_add(key.len() as u32)
        .wrapping_add(initval);
    let mut b = a;
    let mut c = a;
    let w = |k: &[u8], i: usize| u32::from(k.get(i).copied().unwrap_or(0));
    let mut k = key;
    while k.len() > 12 {
        a = a.wrapping_add(w(k, 0) | w(k, 1) << 8 | w(k, 2) << 16 | w(k, 3) << 24);
        b = b.wrapping_add(w(k, 4) | w(k, 5) << 8 | w(k, 6) << 16 | w(k, 7) << 24);
        c = c.wrapping_add(w(k, 8) | w(k, 9) << 8 | w(k, 10) << 16 | w(k, 11) << 24);
        a = a.wrapping_sub(c);
        a ^= c.rotate_left(4);
        c = c.wrapping_add(b);
        b = b.wrapping_sub(a);
        b ^= a.rotate_left(6);
        a = a.wrapping_add(c);
        c = c.wrapping_sub(b);
        c ^= b.rotate_left(8);
        b = b.wrapping_add(a);
        a = a.wrapping_sub(c);
        a ^= c.rotate_left(16);
        c = c.wrapping_add(b);
        b = b.wrapping_sub(a);
        b ^= a.rotate_left(19);
        a = a.wrapping_add(c);
        c = c.wrapping_sub(b);
        c ^= b.rotate_left(4);
        b = b.wrapping_add(a);
        k = &k[12..];
    }
    let n = k.len();
    if n == 0 {
        return c;
    }
    // the tail, as the switch with fall-through of the C code
    for i in (0..n).rev() {
        let v = w(k, i) << (8 * (i % 4));
        match i / 4 {
            0 => a = a.wrapping_add(v),
            1 => b = b.wrapping_add(v),
            _ => c = c.wrapping_add(v),
        }
    }
    c ^= b;
    c = c.wrapping_sub(b.rotate_left(14));
    a ^= c;
    a = a.wrapping_sub(c.rotate_left(11));
    b ^= a;
    b = b.wrapping_sub(a.rotate_left(25));
    c ^= b;
    c = c.wrapping_sub(b.rotate_left(16));
    a ^= c;
    a = a.wrapping_sub(c.rotate_left(4));
    b ^= a;
    b = b.wrapping_sub(a.rotate_left(14));
    c ^= b;
    c = c.wrapping_sub(b.rotate_left(24));
    c
}

fn hash15(call: &str) -> u32 {
    nhash(call.as_bytes(), 146) & 32767
}

fn code(c: u8) -> Option<u32> {
    match c {
        b'0'..=b'9' => Some(u32::from(c - b'0')),
        b'A'..=b'Z' => Some(u32::from(c - b'A') + 10),
        b' ' => Some(36),
        _ => None,
    }
}
fn uncode(v: u32) -> u8 {
    if v < 10 {
        b'0' + v as u8
    } else if v < 36 {
        b'A' + (v - 10) as u8
    } else {
        b' '
    }
}

fn pack_call(c: &str) -> Option<u32> {
    let b = c.as_bytes();
    if b.is_empty() || b.len() > 6 {
        return None;
    }
    let mut s: Vec<u8> = if b.len() > 2 && b[2].is_ascii_digit() {
        b.to_vec()
    } else if b.len() > 1 && b[1].is_ascii_digit() && b.len() <= 5 {
        [b" ".as_slice(), b].concat()
    } else {
        return None;
    };
    s.resize(6, b' ');
    let (c0, c1, c2) = (code(s[0])?, code(s[1])?, code(s[2])?);
    if c1 == 36 || c2 > 9 {
        return None;
    }
    let mut n = (c0 * 36 + c1) * 10 + c2;
    for &ch in &s[3..6] {
        let v = code(ch)?;
        if v < 10 {
            return None;
        }
        n = n * 27 + (v - 10);
    }
    Some(n)
}

fn unpack_call(mut n: u32) -> Option<String> {
    if n >= 262_177_560 {
        return None;
    }
    let mut c = [0u8; 6];
    for k in (3..6).rev() {
        c[k] = uncode(n % 27 + 10);
        n /= 27;
    }
    c[2] = uncode(n % 10);
    n /= 10;
    c[1] = uncode(n % 36);
    n /= 36;
    c[0] = uncode(n);
    let s = String::from_utf8_lossy(&c).trim().to_owned();
    if s.is_empty() { None } else { Some(s) }
}

fn valid_power(p: i32) -> bool {
    let u = p % 10;
    (0..=60).contains(&p) && (u == 0 || u == 3 || u == 7)
}

fn put50(n: u32, m: u32) -> [u8; 7] {
    [
        (n >> 20) as u8,
        (n >> 12) as u8,
        (n >> 4) as u8,
        (((n & 15) << 4) | ((m >> 18) & 15)) as u8,
        (m >> 10) as u8,
        (m >> 2) as u8,
        ((m & 3) << 6) as u8,
    ]
}

fn is_grid4(g: &[u8]) -> bool {
    g.len() >= 4
        && (b'A'..=b'R').contains(&g[0])
        && (b'A'..=b'R').contains(&g[1])
        && g[2].is_ascii_digit()
        && g[3].is_ascii_digit()
}

/// "K1ABC FN42 37", "PJ4/K1ABC 37" (type 2), "<K1ABC> FN42AX 37" (type 3) -> 50 bits in 7 bytes (MSB first).
pub fn pack(msg: &str) -> Option<[u8; 7]> {
    let up = msg.to_ascii_uppercase();
    let t: Vec<&str> = up.split_whitespace().collect();
    let last = *t.last()?;
    if !last.bytes().all(|c| c.is_ascii_digit()) || last.len() > 2 {
        return None;
    }
    let power: i32 = last.parse().ok()?;
    if !valid_power(power) {
        return None;
    }
    if t.len() == 3 && t[0].len() > 2 && t[0].starts_with('<') && t[0].ends_with('>') {
        let call = &t[0][1..t[0].len() - 1];
        let g = t[1];
        if g.len() != 6 {
            return None;
        }
        let n = pack_call(&format!("{}{}", &g[1..], &g[..1]))?;
        let ntype = -(power + 1);
        let m = (128 * hash15(call) as i32 + ntype + 64) as u32;
        return Some(put50(n, m));
    }
    if t.len() == 3 {
        let g = t[1].as_bytes();
        if g.len() != 4 || !is_grid4(g) {
            return None;
        }
        let n = pack_call(t[0])?;
        let m = (179 - 10 * u32::from(g[0] - b'A') - u32::from(g[2] - b'0')) * 180
            + 10 * u32::from(g[1] - b'A')
            + u32::from(g[3] - b'0');
        let m = m * 128 + power as u32 + 64;
        return Some(put50(n, m));
    }
    if t.len() == 2 {
        let c = t[0];
        let sl = c.find('/')?;
        if c[sl + 1..].contains('/') {
            return None;
        }
        let base;
        let mut ng: u32;
        if sl > 0 && sl <= 3 && c.len() - sl - 1 > 2 {
            let pfx = &c[..sl];
            base = &c[sl + 1..];
            let mut m: u32 = match pfx.len() {
                1 => 37 * 36 + 36,
                2 => 36,
                _ => 0,
            };
            for ch in pfx.bytes() {
                let v = code(ch)?;
                if v == 36 {
                    return None;
                }
                m = 37 * m + v;
            }
            ng = m;
        } else {
            base = &c[..sl];
            let sfx = &c.as_bytes()[sl + 1..];
            if sfx.len() == 1 && code(sfx[0]).is_some_and(|v| v < 36) {
                ng = 60000 + code(sfx[0])?;
            } else if sfx.len() == 2 && sfx[0].is_ascii_digit() && sfx[1].is_ascii_digit() {
                ng = 60000 + 26 + 10 * u32::from(sfx[0] - b'0') + u32::from(sfx[1] - b'0');
            } else {
                return None;
            }
        }
        let n = pack_call(base)?;
        let mut nadd = 1;
        if ng >= 32768 {
            ng -= 32768;
            nadd = 2;
        }
        let m = 128 * ng + (power + nadd) as u32 + 64;
        return Some(put50(n, m));
    }
    None
}

/// 50 bits -> (text, dBm); None when invalid. The hashes of type 1 / 2 calls go into `table`, type 3 messages are shown with them.
pub fn unpack(d: &[u8; 7], table: &mut BTreeMap<u32, String>) -> Option<(String, i32)> {
    let n1 =
        u32::from(d[0]) << 20 | u32::from(d[1]) << 12 | u32::from(d[2]) << 4 | u32::from(d[3] >> 4);
    let n2 = u32::from(d[3] & 15) << 18
        | u32::from(d[4]) << 10
        | u32::from(d[5]) << 2
        | u32::from(d[6] >> 6);
    let call = unpack_call(n1)?;
    let ntype = (n2 & 127) as i32 - 64;
    let ng = n2 >> 7;
    let remember = |table: &mut BTreeMap<u32, String>, c: &str| {
        if table.len() > 5000 {
            table.clear();
        }
        table.insert(hash15(c), c.to_owned());
    };
    if (0..=62).contains(&ntype) {
        let nu = ntype % 10;
        if nu == 0 || nu == 3 || nu == 7 {
            if ng >= 32400 {
                return None;
            }
            let a = (179 - ng / 180) / 10;
            let c = (179 - ng / 180) % 10;
            let bb = (ng % 180) / 10;
            let dd = ng % 10;
            if a > 17 || bb > 17 || call.len() > 6 || call.contains(' ') {
                return None;
            }
            let g = [
                b'A' + a as u8,
                b'A' + bb as u8,
                b'0' + c as u8,
                b'0' + dd as u8,
            ];
            remember(table, &call);
            return Some((
                format!("{call} {} {ntype}", String::from_utf8_lossy(&g)),
                ntype,
            ));
        }
        let mut nadd = nu;
        if nu > 3 {
            nadd = nu - 3;
        }
        if nu > 7 {
            nadd = nu - 7;
        }
        let n3 = ng + 32768 * (nadd as u32 - 1);
        let full = if n3 < 60000 {
            let mut v = n3;
            let mut p = [0u8; 3];
            p[2] = uncode(v % 37);
            v /= 37;
            p[1] = uncode(v % 37);
            v /= 37;
            if v >= 37 {
                return None;
            }
            p[0] = uncode(v);
            let pf = String::from_utf8_lossy(&p).into_owned();
            let pf = pf.rsplit(' ').next().unwrap_or("").to_owned();
            if pf.is_empty() {
                return None;
            }
            format!("{pf}/{call}")
        } else {
            let nc = n3 - 60000;
            match nc {
                0..=9 => format!("{call}/{}", (b'0' + nc as u8) as char),
                10..=35 => format!("{call}/{}", (b'A' + (nc - 10) as u8) as char),
                36..=125 => format!(
                    "{call}/{}{}",
                    (b'0' + ((nc - 26) / 10) as u8) as char,
                    (b'0' + ((nc - 26) % 10) as u8) as char
                ),
                _ => return None,
            }
        };
        let p = ntype - nadd;
        if !valid_power(p) {
            return None;
        }
        remember(table, &full);
        return Some((format!("{full} {p}"), p));
    }
    if ntype < 0 && ntype != -64 {
        let p = -(ntype + 1);
        if call.len() != 6 || !valid_power(p) {
            return None;
        }
        let g = format!("{}{}", &call[5..], &call[..5]);
        let gb = g.as_bytes();
        if !is_grid4(gb) || !(b'A'..=b'X').contains(&gb[4]) || !(b'A'..=b'X').contains(&gb[5]) {
            return None;
        }
        let ih = ((n2 as i32 - ntype - 64) / 128) as u32;
        let c = match table.get(&ih) {
            Some(c) => format!("<{c}>"),
            None => "<...>".to_owned(),
        };
        return Some((format!("{c} {g} {p}"), p));
    }
    None
}

/// "K1ABC FN42 37", "PJ4/K1ABC 30", "<K1ABC> FN42AX 37" -> the call and the grid.
pub fn call_grid(msg: &str) -> (String, String) {
    let t: Vec<&str> = msg.split_whitespace().collect();
    if t.is_empty() {
        return (String::new(), String::new());
    }
    let mut call = t[0];
    if call.len() > 2 && call.starts_with('<') {
        call = &call[1..call.len() - 1];
    }
    let call = if call == "..." {
        String::new()
    } else {
        call.to_owned()
    };
    let grid = if t.len() == 3 {
        t[1].to_owned()
    } else {
        String::new()
    };
    (call, grid)
}

/// The 162 channel symbols (0 .. 3) of a message.
pub fn symbols(msg: &str) -> Option<Vec<u8>> {
    let d = pack(msg)?;
    Some(symbols_of(&d))
}

pub fn symbols_of(d: &[u8; 7]) -> Vec<u8> {
    let coded = crate::conv::encode(d, 50);
    let ch = crate::conv::wspr_interleave(&coded);
    (0..162)
        .map(|i| crate::tables::WSPR_SYNC[i] + 2 * ch[i])
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wspr_messages_round_trip() {
        let mut t = BTreeMap::new();
        for m in [
            "K1ABC FN42 37",
            "G4XYZ IO91 23",
            "PJ4/K1ABC 30",
            "DL1XYZ/P 10",
            "K1ABC/12 0",
        ] {
            let d = pack(m).unwrap_or_else(|| panic!("{m}"));
            assert_eq!(unpack(&d, &mut t).map(|x| x.0).as_deref(), Some(m));
        }
        let d = pack("<K1ABC> FN42AX 37").unwrap();
        assert_eq!(unpack(&d, &mut t).unwrap().0, "<K1ABC> FN42AX 37");
        assert!(pack("K1ABC FN42 38").is_none());
        // lookup3 reference: hashlittle("", 0) = 0xdeadbeef, ("Four score and seven years ago", 0) = 0x17770551
        assert_eq!(nhash(b"", 0), 0xdead_beef);
        assert_eq!(nhash(b"Four score and seven years ago", 0), 0x1777_0551);
        assert_eq!(symbols("K1ABC FN42 37").unwrap().len(), 162);
    }
}
