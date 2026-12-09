// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Callsign -> 28 bits (6-character callsigns, /P, the @ groups); None when it cannot be packed.
pub fn pack_callsign(value: &str) -> Option<(u32, bool)> {
    let mut cs: String = value
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect::<String>()
        .to_ascii_uppercase();
    if let Some(i) = BASE_CALLS.iter().position(|b| *b == cs) {
        return Some((NBASE_CALL + 1 + i as u32, false));
    }
    let mut portable = false;
    if cs.len() > 2 && cs.ends_with("/P") {
        cs.truncate(cs.len() - 2);
        portable = true;
    }
    if let Some(r) = cs.strip_prefix("3DA0") {
        cs = format!("3D0{r}");
    }
    if cs.starts_with("3X") && cs.as_bytes().get(2).is_some_and(|c| c.is_ascii_uppercase()) {
        cs = format!("Q{}", &cs[2..]);
    }
    let n = cs.len();
    if !(2..=6).contains(&n) || !cs.is_ascii() {
        return None;
    }
    let mut perm = vec![cs.clone()];
    match n {
        2 => perm.push(format!(" {cs}   ")),
        3 => {
            perm.push(format!(" {cs}  "));
            perm.push(format!("{cs}   "));
        }
        4 => {
            perm.push(format!(" {cs} "));
            perm.push(format!("{cs}  "));
        }
        5 => {
            perm.push(format!(" {cs}"));
            perm.push(format!("{cs} "));
        }
        _ => {}
    }
    let fits = |p: &[u8]| {
        let an = |c: u8| c.is_ascii_digit() || c.is_ascii_uppercase();
        let al = |c: u8| c.is_ascii_uppercase() || c == b' ';
        p.len() == 6
            && (an(p[0]) || p[0] == b' ')
            && an(p[1])
            && p[2].is_ascii_digit()
            && al(p[3])
            && al(p[4])
            && al(p[5])
    };
    let m = perm.iter().rev().find(|p| fits(p.as_bytes()))?;
    let m = m.as_bytes();
    let mut v = al_idx(m[0])?;
    v = 36 * v + al_idx(m[1])?;
    v = 10 * v + al_idx(m[2])?;
    v = 27 * v + al_idx(m[3])? - 10;
    v = 27 * v + al_idx(m[4])? - 10;
    v = 27 * v + al_idx(m[5])? - 10;
    Some((v as u32, portable))
}

pub fn unpack_callsign(mut v: u32, portable: bool) -> String {
    if v > NBASE_CALL && ((v - NBASE_CALL - 1) as usize) < BASE_CALLS.len() {
        return BASE_CALLS[(v - NBASE_CALL - 1) as usize].into();
    }
    if v >= NBASE_CALL {
        return String::new();
    }
    let mut w = [b' '; 6];
    w[5] = ALNUM[(v % 27 + 10) as usize];
    v /= 27;
    w[4] = ALNUM[(v % 27 + 10) as usize];
    v /= 27;
    w[3] = ALNUM[(v % 27 + 10) as usize];
    v /= 27;
    w[2] = ALNUM[(v % 10) as usize];
    v /= 10;
    w[1] = ALNUM[(v % 36) as usize];
    v /= 36;
    w[0] = ALNUM[v.min(38) as usize];
    let mut cs = String::from_utf8_lossy(&w).to_string();
    if let Some(r) = cs.strip_prefix("3D0") {
        cs = format!("3DA0{r}");
    }
    if cs.starts_with('Q') && cs.as_bytes()[1].is_ascii_uppercase() {
        cs = format!("3X{}", &cs[1..]);
    }
    let mut cs = cs.trim().to_string();
    if portable {
        cs.push_str("/P");
    }
    cs
}

pub fn pack_alnum50(value: &str) -> Option<u64> {
    let mut w: Vec<u8> = value
        .to_ascii_uppercase()
        .bytes()
        .filter(|&c| al_idx(c).is_some())
        .collect();
    if w.len() > 3 && w[3] != b'/' {
        w.insert(3, b' ');
    }
    if w.len() > 7 && w[7] != b'/' {
        w.insert(7, b' ');
    }
    if w.len() > 11 {
        return None;
    }
    w.resize(11, b' ');
    let (a, b) = (38u64, 2u64);
    let mut v = al_idx(w[0])?;
    v = v * a + al_idx(w[1])?;
    v = v * a + al_idx(w[2])?;
    v = v * b + (w[3] == b'/') as u64;
    v = v * a + al_idx(w[4])?;
    v = v * a + al_idx(w[5])?;
    v = v * a + al_idx(w[6])?;
    v = v * b + (w[7] == b'/') as u64;
    v = v * a + al_idx(w[8])?;
    v = v * a + al_idx(w[9])?;
    v = v * a + al_idx(w[10])?;
    Some(v)
}

pub fn unpack_alnum50(mut v: u64) -> String {
    let mut w = [b' '; 11];
    for i in [10, 9, 8] {
        w[i] = ALNUM[(v % 38) as usize];
        v /= 38;
    }
    w[7] = if v % 2 == 1 { b'/' } else { b' ' };
    v /= 2;
    for i in [6, 5, 4] {
        w[i] = ALNUM[(v % 38) as usize];
        v /= 38;
    }
    w[3] = if v % 2 == 1 { b'/' } else { b' ' };
    v /= 2;
    for i in [2, 1] {
        w[i] = ALNUM[(v % 38) as usize];
        v /= 38;
    }
    w[0] = ALNUM[(v % 39).min(38) as usize];
    w.iter()
        .filter(|&&c| c != b' ')
        .map(|&c| c as char)
        .collect()
}

pub(super) fn valid_grid4(g: &[u8]) -> bool {
    g.len() >= 4
        && (b'A'..=b'R').contains(&g[0])
        && (b'A'..=b'R').contains(&g[1])
        && g[2].is_ascii_digit()
        && g[3].is_ascii_digit()
}

/// JS8Call's grid2deg: longitude positive to the WEST.
pub(super) fn grid2deg(g: &[u8]) -> (f64, f64) {
    let nlong = 180 - 20 * (g[0] - b'A') as i32;
    let n20d = 2 * (g[2] - b'0') as i32;
    let xminlong = 5.0 * (b'm' - b'a') as f64 + 2.5;
    let dlong = nlong as f64 - n20d as f64 - xminlong / 60.0;
    let nlat = -90 + 10 * (g[1] - b'A') as i32 + (g[3] - b'0') as i32;
    let xminlat = 2.5 * ((b'm' - b'a') as f64 + 0.5);
    (dlong, nlat as f64 + xminlat / 60.0)
}

pub(super) fn deg2grid4(mut dlong: f64, dlat: f64) -> String {
    if dlong < -180.0 {
        dlong += 360.0;
    }
    if dlong > 180.0 {
        dlong -= 360.0;
    }
    let nlong = (60.0 * (180.0 - dlong) / 5.0) as i32;
    let nlat = (60.0 * (dlat + 90.0) / 2.5) as i32;
    let c = |v: i32| v.clamp(0, 255) as u8;
    let g = [
        c(b'A' as i32 + nlong / 240),
        c(b'A' as i32 + nlat / 240),
        c(b'0' as i32 + (nlong - 240 * (nlong / 240)) / 24),
        c(b'0' as i32 + (nlat - 240 * (nlat / 240)) / 24),
    ];
    String::from_utf8_lossy(&g).to_string()
}

pub fn pack_grid(grid: &str) -> u16 {
    let g = grid.trim().to_ascii_uppercase();
    let b = g.as_bytes();
    if !valid_grid4(b) {
        return NMAX_GRID;
    }
    let (lo, la) = grid2deg(b);
    let ilong = lo as i32;
    let ilat = (la + 90.0) as i32;
    (((ilong + 180) / 2) * 180 + ilat) as u16
}

pub fn unpack_grid(v: u16) -> String {
    if v > NBASE_GRID {
        return String::new();
    }
    let dlat = (v % 180) as f64 - 90.0;
    let dlong = (v / 180) as f64 * 2.0 - 180.0 + 2.0;
    deg2grid4(dlong, dlat)
}

/// Centre of a 4-character locator (latitude, longitude; north and east positive).
pub fn grid_to_lat_lon(g: &str) -> Option<(f64, f64)> {
    let b = g.as_bytes();
    if !valid_grid4(b) {
        return None;
    }
    let lon = (b[0] - b'A') as f64 * 20.0 - 180.0 + (b[2] - b'0') as f64 * 2.0 + 1.0;
    let lat = (b[1] - b'A') as f64 * 10.0 - 90.0 + (b[3] - b'0') as f64 + 0.5;
    Some((lat, lon))
}

pub(super) fn pack_compound(kind: u8, call: &str, num: u16, bits3: u8) -> Option<[u8; 72]> {
    let c = pack_alnum50(call)?;
    let mut m = [0u8; 72];
    put_bits(&mut m, 0, 3, kind as u64);
    put_bits(&mut m, 3, 50, c);
    put_bits(&mut m, 53, 11, (num >> 5) as u64);
    put_bits(&mut m, 64, 5, (num & 31) as u64);
    put_bits(&mut m, 69, 3, (bits3 & 7) as u64);
    Some(m)
}

pub fn pack_heartbeat(call: &str, grid: &str) -> Option<[u8; 72]> {
    pack_compound(FrameType::Heartbeat as u8, call, pack_grid(grid), 0)
}

pub fn pack_cq(call: &str, grid: &str, cq_index: u8) -> Option<[u8; 72]> {
    pack_compound(
        FrameType::Heartbeat as u8,
        call,
        pack_grid(grid) | (1 << 15),
        cq_index,
    )
}

pub fn pack_directed(from: &str, to: &str, cmd: u8, num: i32) -> Option<[u8; 72]> {
    let (f, pf) = pack_callsign(from)?;
    let (t, pt) = pack_callsign(to)?;
    if cmd > 31 {
        return None;
    }
    let inum = if cmd == 25 || cmd == 29 {
        num.clamp(-30, 31) + 31
    } else {
        0
    };
    let mut m = [0u8; 72];
    put_bits(&mut m, 0, 3, FrameType::Directed as u64);
    put_bits(&mut m, 3, 28, f as u64);
    put_bits(&mut m, 31, 28, t as u64);
    put_bits(&mut m, 59, 5, cmd as u64);
    put_bits(
        &mut m,
        64,
        8,
        (((pf as i32) << 7) | ((pt as i32) << 6) | inum) as u64,
    );
    Some(m)
}

/// Huffman coded free text: as much of `text` as fits; the characters taken (0: none).
pub fn pack_data(text: &str) -> (usize, [u8; 72]) {
    let mut b: Vec<u8> = vec![1, 0];
    let mut taken = 0;
    for ch in text.to_ascii_uppercase().bytes() {
        let Some((_, code)) = HUFF.iter().find(|h| h.0 == ch) else {
            return (0, [0; 72]);
        };
        if b.len() + code.len() >= 72 {
            break;
        }
        b.extend(code.bytes().map(|c| (c == b'1') as u8));
        taken += 1;
    }
    let mut i = 0;
    while b.len() < 72 {
        b.push((i != 0) as u8);
        i += 1;
    }
    let mut m = [0u8; 72];
    m.copy_from_slice(&b);
    (taken, m)
}

/// A whole message as JS8Call sends it: a directed frame, then data frames with the text.
pub fn build_message(from: &str, to: &str, cmd: u8, num: i32, text: &str) -> Vec<([u8; 72], u8)> {
    let Some(f) = pack_directed(from, to, cmd, num) else {
        return Vec::new();
    };
    let mut v = vec![(f, FIRST)];
    let mut rest = text.to_string();
    while !rest.is_empty() {
        let (n, d) = pack_data(&rest);
        if n == 0 {
            break;
        }
        v.push((d, 0));
        rest = rest[n..].to_string();
    }
    if let Some(l) = v.last_mut() {
        l.1 |= LAST;
    }
    v
}

pub fn unpack_frame(m: &[u8], flags: u8) -> Frame {
    let mut f = Frame {
        flags,
        ..Frame::default()
    };
    if flags & FAST_DATA != 0 {
        f.kind = Some(FrameType::Data);
        f.compressed = true;
        return f;
    }
    if m[0] != 0 {
        f.kind = Some(FrameType::Data);
        f.compressed = m[1] != 0;
        if f.compressed {
            return f;
        }
        let last0 = (1..72).rev().find(|&i| m[i] == 0).unwrap_or(0);
        let bits = &m[2..last0.max(2)];
        let mut p = 0;
        'outer: while p < bits.len() {
            for (c, code) in HUFF {
                let l = code.len();
                if p + l <= bits.len()
                    && code
                        .bytes()
                        .zip(&bits[p..p + l])
                        .all(|(a, &b)| (a == b'1') as u8 == b)
                {
                    f.text.push(*c as char);
                    p += l;
                    continue 'outer;
                }
            }
            break;
        }
        return f;
    }
    let kind = get_bits(m, 0, 3) as u8;
    if kind == FrameType::Directed as u8 {
        let from = get_bits(m, 3, 28) as u32;
        let to = get_bits(m, 31, 28) as u32;
        let cmd = get_bits(m, 59, 5) as u8;
        let extra = get_bits(m, 64, 8) as i32;
        let (pf, pt) = ((extra >> 7) & 1 == 1, (extra >> 6) & 1 == 1);
        let extra = extra % 64;
        f.from = unpack_callsign(from, pf);
        f.to = unpack_callsign(to, pt);
        f.cmd_code = Some(cmd);
        f.cmd = CMDS[cmd as usize].into();
        if extra != 0 {
            f.num = if cmd == 25 || cmd == 29 {
                format_snr(extra - 31)
            } else {
                (extra - 31).to_string()
            };
        }
        if !f.from.is_empty() && !f.to.is_empty() {
            f.kind = Some(FrameType::Directed);
        }
        return f;
    }
    let c = get_bits(m, 3, 50);
    let num = ((get_bits(m, 53, 11) << 5) | get_bits(m, 64, 5)) as u16;
    let bits3 = get_bits(m, 69, 3) as usize;
    f.from = unpack_alnum50(c);
    if f.from.is_empty() {
        return f;
    }
    f.kind = match kind {
        0 => Some(FrameType::Heartbeat),
        1 => Some(FrameType::Compound),
        2 => Some(FrameType::CompoundDirected),
        _ => None,
    };
    if kind == 0 {
        f.grid = unpack_grid(num & 0x7FFF);
        f.cq = (num >> 15) & 1 == 1;
        if f.cq {
            f.cq_text = CQS[bits3].into();
        }
    } else if num <= NBASE_GRID {
        f.grid = unpack_grid(num);
    } else if (NUSER_GRID..NMAX_GRID).contains(&num) {
        let v = num - NUSER_GRID;
        if v & 0x80 != 0 {
            let code = if v & 0x40 != 0 { 29 } else { 25 };
            f.cmd_code = Some(code);
            f.num = format_snr((v & 0x3F) as i32 - 31);
        } else {
            f.cmd_code = Some((v & 0x7F).min(31) as u8);
        }
        f.cmd = command_text(f.cmd_code.unwrap_or(0)).into();
    }
    f
}

impl Frame {
    /// The frame as JS8Call shows it.
    pub fn display(&self) -> String {
        let num = if self.num.is_empty() {
            String::new()
        } else {
            format!(" {}", self.num)
        };
        match self.kind {
            Some(FrameType::Heartbeat) => format!(
                "{}: {}{}",
                self.from,
                if self.cq {
                    format!("@ALLCALL {}", self.cq_text)
                } else {
                    "@HB HEARTBEAT".into()
                },
                if self.grid.is_empty() {
                    String::new()
                } else {
                    format!(" {}", self.grid)
                }
            ),
            Some(FrameType::Compound) | Some(FrameType::CompoundDirected) => format!(
                "{}:{}{}{num}",
                self.from,
                if self.grid.is_empty() {
                    String::new()
                } else {
                    format!(" {}", self.grid)
                },
                self.cmd
            ),
            Some(FrameType::Directed) => format!("{}: {}{}{num}", self.from, self.to, self.cmd),
            Some(FrameType::Data) => {
                if self.compressed {
                    "[compressed]".into()
                } else {
                    self.text.clone()
                }
            }
            None => String::new(),
        }
    }
}
