// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn unpack77_inner(
    b: &[u8],
    hash: Option<&CallHash>,
    learned: &mut Vec<String>,
) -> String {
    if b.len() < 77 || b[..77].iter().all(|&v| v == 0) {
        return String::new();
    }
    let i3 = get_bits(b, 74, 3);
    let n3 = get_bits(b, 71, 3);
    fn learn(learned: &mut Vec<String>, c: &str) {
        if c.is_empty() || c.starts_with('<') || is_token(c) {
            return;
        }
        learned.push(strip_call(c).0.to_owned());
        learned.push(c.to_owned());
    }
    match (i3, n3) {
        (1 | 2, _) => {
            let na = get_bits(b, 0, 28) as u32;
            let nb = get_bits(b, 29, 28) as u32;
            let (ipa, ipb, ir) = (b[28], b[57], b[58]);
            let g = get_bits(b, 59, 15) as u32;
            let mut ca = unpack28(na, hash);
            let mut cb = unpack28(nb, hash);
            if ca.is_empty() || cb.is_empty() || is_token(&cb) {
                return String::new();
            }
            let suf = if i3 == 1 { "/R" } else { "/P" };
            if ipa != 0 && !is_token(&ca) && !ca.starts_with('<') {
                ca.push_str(suf);
            }
            if ipb != 0 && !cb.starts_with('<') {
                cb.push_str(suf);
            }
            let mut out = format!("{ca} {cb}");
            if g <= MAXGRID4 {
                if g == MAXGRID4 {
                    // no such square (32400 = "S" + ...): WSJT-X rejects it too
                    return String::new();
                }
                let gr = [
                    b'A' + (g / 1800) as u8,
                    b'A' + ((g / 100) % 18) as u8,
                    b'0' + ((g / 10) % 10) as u8,
                    b'0' + (g % 10) as u8,
                ];
                let gs = String::from_utf8_lossy(&gr);
                out += &if ir != 0 {
                    format!(" R {gs}")
                } else {
                    format!(" {gs}")
                };
            } else {
                let irpt = (g - MAXGRID4) as i32;
                if is_token(&ca) && ca.starts_with("CQ") && irpt >= 2 {
                    return String::new();
                }
                match irpt {
                    2 => out += " RRR",
                    3 => out += " RR73",
                    4 => out += " 73",
                    5.. => {
                        let mut isnr = irpt - 35;
                        if isnr > 50 {
                            isnr -= 101;
                        }
                        out += &format!(" {}{}", if ir != 0 { "R" } else { "" }, report(isnr));
                    }
                    _ => {}
                }
            }
            learn(learned, &ca);
            learn(learned, &cb);
            out
        }
        (0, 0) => {
            let mut v = Big::from_bits(b);
            let mut c = [b' '; 13];
            for k in (0..13).rev() {
                c[k] = A42[v.div_mod(42) as usize];
            }
            String::from_utf8_lossy(&c).trim().to_owned()
        }
        (0, 1) => {
            let c1 = unpack28(get_bits(b, 0, 28) as u32, hash);
            let c2 = unpack28(get_bits(b, 28, 28) as u32, hash);
            if c1.is_empty() || c2.is_empty() || is_token(&c1) || is_token(&c2) {
                return String::new();
            }
            let h = unpack_hashed(get_bits(b, 56, 10) as u32, 10, hash);
            let rpt = 2 * get_bits(b, 66, 5) as i32 - 30;
            learn(learned, &c1);
            learn(learned, &c2);
            format!("{c1} RR73; {c2} {h} {}", report(rpt))
        }
        (0, 3 | 4) => {
            let c1 = unpack28(get_bits(b, 0, 28) as u32, hash);
            let c2 = unpack28(get_bits(b, 28, 28) as u32, hash);
            if c1.is_empty() || c2.is_empty() || is_token(&c2) {
                return String::new();
            }
            let ir = b[56];
            let intx = get_bits(b, 57, 4);
            let ncl = get_bits(b, 61, 3) as u8;
            let isec = get_bits(b, 64, 7) as usize;
            if !(1..=86).contains(&isec) {
                return String::new();
            }
            let ntx = intx + if n3 == 3 { 1 } else { 17 };
            learn(learned, &c1);
            learn(learned, &c2);
            format!(
                "{c1} {c2}{}{ntx}{} {}",
                if ir != 0 { " R " } else { " " },
                (b'A' + ncl) as char,
                ARRL_SECTIONS[isec - 1]
            )
        }
        (0, 5) => {
            let mut v = Big::from_bits(b);
            let mut hx = [b'0'; 18];
            for k in (0..18).rev() {
                hx[k] = b"0123456789ABCDEF"[v.div_mod(16) as usize];
            }
            let s = String::from_utf8_lossy(&hx).into_owned();
            let t = s.trim_start_matches('0');
            if t.is_empty() {
                "0".into()
            } else {
                t.to_owned()
            }
        }
        (3, _) => {
            let itu = b[0];
            let c1 = unpack28(get_bits(b, 1, 28) as u32, hash);
            let c2 = unpack28(get_bits(b, 29, 28) as u32, hash);
            if c1.is_empty() || c2.is_empty() || is_token(&c2) {
                return String::new();
            }
            let ir = b[57];
            let irpt = get_bits(b, 58, 3) as u8;
            let nexch = get_bits(b, 61, 13) as usize;
            let ex = if nexch > 8000 {
                if nexch - 8000 > 171 {
                    return String::new();
                }
                rtty_mult(nexch - 8001)
            } else {
                if nexch < 1 {
                    return String::new();
                }
                format!("{nexch:04}")
            };
            learn(learned, &c1);
            learn(learned, &c2);
            format!(
                "{}{c1} {c2}{}5{}9 {ex}",
                if itu != 0 { "TU; " } else { "" },
                if ir != 0 { " R " } else { " " },
                (b'2' + irpt) as char
            )
        }
        (4, _) => {
            let h12 = get_bits(b, 0, 12) as u32;
            let mut n58 = get_bits(b, 12, 58);
            let (iflip, nrpt, icq) = (b[70], get_bits(b, 71, 2), b[73]);
            let mut c = [b' '; 11];
            for k in (0..11).rev() {
                c[k] = A38[(n58 % 38) as usize];
                n58 /= 38;
            }
            let plain = String::from_utf8_lossy(&c).trim().to_owned();
            if plain.is_empty() {
                return String::new();
            }
            learned.push(plain.clone());
            if icq != 0 {
                return format!("CQ {plain}");
            }
            let h = unpack_hashed(h12, 12, hash);
            let mut out = if iflip != 0 {
                format!("{plain} {h}")
            } else {
                format!("{h} {plain}")
            };
            match nrpt {
                1 => out += " RRR",
                2 => out += " RR73",
                3 => out += " 73",
                _ => {}
            }
            out
        }
        (5, _) => {
            let c1 = unpack_hashed(get_bits(b, 0, 12) as u32, 12, hash);
            let c2 = unpack_hashed(get_bits(b, 12, 22) as u32, 22, hash);
            let ir = b[34];
            let irpt = get_bits(b, 35, 3);
            let ser = get_bits(b, 38, 11);
            let mut g6 = get_bits(b, 49, 25) as u32;
            if g6 > 18_662_399 {
                return String::new();
            }
            let mut gr = [0u8; 6];
            gr[5] = b'A' + (g6 % 24) as u8;
            g6 /= 24;
            gr[4] = b'A' + (g6 % 24) as u8;
            g6 /= 24;
            gr[3] = b'0' + (g6 % 10) as u8;
            g6 /= 10;
            gr[2] = b'0' + (g6 % 10) as u8;
            g6 /= 10;
            gr[1] = b'A' + (g6 % 18) as u8;
            g6 /= 18;
            gr[0] = b'A' + g6 as u8;
            format!(
                "{c1} {c2}{}{:02}{:04} {}",
                if ir != 0 { " R " } else { " " },
                52 + irpt,
                ser,
                String::from_utf8_lossy(&gr)
            )
        }
        _ => String::new(),
    }
}

pub(super) fn is_grid_any(g: &str) -> bool {
    if g == "RR73" {
        return false;
    }
    if is_grid4(g) {
        return true;
    }
    let b = g.as_bytes();
    g.len() == 6
        && is_grid4(&g[..4])
        && (b'A'..=b'X').contains(&b[4])
        && (b'A'..=b'X').contains(&b[5])
}

/// The calling station and its grid of a decoded message ("CQ K1ABC FN42" -> K1ABC, FN42; "K1ABC W9XYZ EN37" -> W9XYZ, EN37).
pub fn call_and_grid(msg: &str) -> (String, String) {
    let t: Vec<&str> = msg.split_whitespace().collect();
    let bare = |s: &str| -> String {
        let s = if s.len() > 2 && s.starts_with('<') && s.ends_with('>') {
            &s[1..s.len() - 1]
        } else {
            s
        };
        if s == "..." {
            String::new()
        } else {
            s.to_owned()
        }
    };
    if t.is_empty() {
        return (String::new(), String::new());
    }
    if msg.contains(';') {
        // DXpedition "K1ABC RR73; W9XYZ <KH1/KH7Z> -08": the fox sends it
        let call = if t.len() == 5 && t[1] == "RR73;" {
            bare(t[3])
        } else {
            String::new()
        };
        return (call, String::new());
    }
    let mut first = 0;
    if t[0] == "CQ" {
        first = 1;
        if t.len() >= 3
            && (is_letters(t[1]) || is_digits(t[1]))
            && t[1].len() <= 4
            && !is_grid_any(t[2])
            && t[2] != "R"
        {
            first = 2;
        }
    }
    let last = t[t.len() - 1];
    let mut grid = String::new();
    let mut call;
    if t.len() >= 2 && is_grid_any(last) {
        grid = last.to_owned();
        let mut i = t.len() - 2;
        if t[i] == "R" && i > 0 {
            i -= 1;
        }
        call = bare(t[i]);
        if first == 0 && t.len() >= 3 && i == 0 {
            call = bare(t[0]);
        }
    } else if first > 0 && t.len() > first {
        call = bare(t[first]);
    } else if t.len() >= 2 {
        call = bare(t[1]);
    } else {
        call = String::new();
    }
    if is_digits(&call) || call == "R" || call == "RRR" || call == "73" {
        call.clear();
    }
    (call, grid)
}

/// The middle of a 4- or 6-character Maidenhead locator: (latitude, longitude).
pub fn grid_to_lat_lon(g: &str) -> Option<(f64, f64)> {
    let g = g.to_ascii_uppercase();
    if g.len() < 4 || !is_grid4(&g[..4]) {
        return None;
    }
    let b = g.as_bytes();
    let mut lon = f64::from(b[0] - b'A') * 20.0 - 180.0 + f64::from(b[2] - b'0') * 2.0;
    let mut lat = f64::from(b[1] - b'A') * 10.0 - 90.0 + f64::from(b[3] - b'0');
    if g.len() >= 6 && (b'A'..=b'X').contains(&b[4]) && (b'A'..=b'X').contains(&b[5]) {
        lon += f64::from(b[4] - b'A') * (2.0 / 24.0) + 1.0 / 24.0;
        lat += f64::from(b[5] - b'A') * (1.0 / 24.0) + 0.5 / 24.0;
    } else {
        lon += 1.0;
        lat += 0.5;
    }
    Some((lat, lon))
}
