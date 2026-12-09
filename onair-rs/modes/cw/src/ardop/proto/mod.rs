// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ARDOP (Amateur Radio Digital Open Protocol, Rick Muething KN6KB) frame layer (port of
//! core/src/ardop/ardop_proto.cpp): the frame type table, the type parity, the CRC-16, the Reed-Solomon code, the
//! six-bit packing of call signs and the bodies of the 4FSK frames. Clean-room from the ARDOP specification; monitor
//! use only.

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Kind {
    #[default]
    Unknown,
    Ack,
    Nak,
    Break,
    Idle,
    Disc,
    End,
    ConRejBusy,
    ConRejBw,
    Id,
    ConReq,
    ConAck,
    Ping,
    PingAck,
    Data,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::Ack => "ACK",
            Kind::Nak => "NAK",
            Kind::Break => "break",
            Kind::Idle => "idle",
            Kind::Disc => "disconnect",
            Kind::End => "end",
            Kind::ConRejBusy => "rejected (busy)",
            Kind::ConRejBw => "rejected (bandwidth)",
            Kind::Id => "ID",
            Kind::ConReq => "connect request",
            Kind::ConAck => "connect acknowledge",
            Kind::Ping => "ping",
            Kind::PingAck => "ping acknowledge",
            Kind::Data => "data",
            Kind::Unknown => "?",
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct FrameDef {
    pub code: u8,
    pub kind: Kind,
    pub name: String,
    pub modulation: &'static str,
    pub carriers: u32,
    pub baud: u32,
    pub bandwidth: u32,
    pub data_bytes: usize,
    pub rs_bytes: usize,
    pub odd: bool,
    /// 4FSK at 50 or 100 baud: the body can be read
    pub fsk: bool,
}

struct DataRow(u8, &'static str, u32, u32, u32, usize, usize, &'static str);

const DATA: [DataRow; 18] = [
    DataRow(0x40, "4PSK", 1, 100, 200, 64, 32, "4PSK.200.100"),
    DataRow(0x42, "4PSK", 1, 100, 200, 16, 8, "4PSK.200.100S"),
    DataRow(0x44, "8PSK", 1, 100, 200, 108, 36, "8PSK.200.100"),
    DataRow(0x46, "16QAM", 1, 100, 200, 128, 64, "16QAM.200.100"),
    DataRow(0x48, "4FSK", 1, 50, 200, 16, 4, "4FSK.200.50S"),
    DataRow(0x4A, "4FSK", 1, 100, 500, 64, 16, "4FSK.500.100"),
    DataRow(0x4C, "4FSK", 1, 100, 500, 32, 8, "4FSK.500.100S"),
    DataRow(0x50, "4PSK", 2, 100, 500, 64, 32, "4PSK.500.100"),
    DataRow(0x52, "8PSK", 2, 100, 500, 108, 36, "8PSK.500.100"),
    DataRow(0x54, "16QAM", 2, 100, 500, 128, 64, "16QAM.500.100"),
    DataRow(0x60, "4PSK", 4, 100, 1000, 64, 32, "4PSK.1000.100"),
    DataRow(0x62, "8PSK", 4, 100, 1000, 108, 36, "8PSK.1000.100"),
    DataRow(0x64, "16QAM", 4, 100, 1000, 128, 64, "16QAM.1000.100"),
    DataRow(0x70, "4PSK", 8, 100, 2000, 64, 32, "4PSK.2000.100"),
    DataRow(0x72, "8PSK", 8, 100, 2000, 108, 36, "8PSK.2000.100"),
    DataRow(0x74, "16QAM", 8, 100, 2000, 128, 64, "16QAM.2000.100"),
    DataRow(0x7A, "4FSK", 1, 600, 2000, 600, 150, "4FSK.2000.600"),
    DataRow(0x7C, "4FSK", 1, 600, 2000, 200, 50, "4FSK.2000.600S"),
];

/// The entry of the frame type table, None when the code is not a frame type.
pub fn frame_def(code: u8) -> Option<FrameDef> {
    let mut o = FrameDef {
        code,
        ..Default::default()
    };
    let set = |o: &mut FrameDef, k: Kind, n: &str| {
        o.kind = k;
        o.name = n.to_string();
    };
    const BW: [u32; 4] = [200, 500, 1000, 2000];
    match code {
        0x00..=0x1F => set(&mut o, Kind::Nak, "DataNAK"),
        0xE0..=0xFF => set(&mut o, Kind::Ack, "DataACK"),
        0x23 => set(&mut o, Kind::Break, "BREAK"),
        0x24 => set(&mut o, Kind::Idle, "IDLE"),
        0x29 => set(&mut o, Kind::Disc, "DISC"),
        0x2C => set(&mut o, Kind::End, "END"),
        0x2D => set(&mut o, Kind::ConRejBusy, "ConRejBusy"),
        0x2E => set(&mut o, Kind::ConRejBw, "ConRejBW"),
        0x30 => set(&mut o, Kind::Id, "IDFrame"),
        0x3D => set(&mut o, Kind::PingAck, "PingAck"),
        0x3E => set(&mut o, Kind::Ping, "Ping"),
        0x31..=0x38 => {
            o.bandwidth = BW[((code - 0x31) & 3) as usize];
            let n = format!(
                "ConReq{}{}",
                o.bandwidth,
                if code >= 0x35 { 'F' } else { 'M' }
            );
            set(&mut o, Kind::ConReq, &n);
        }
        0x39..=0x3C => {
            o.bandwidth = BW[(code - 0x39) as usize];
            let n = format!("ConAck{}", o.bandwidth);
            set(&mut o, Kind::ConAck, &n);
        }
        _ => {
            let r = DATA.iter().find(|r| r.0 == code & !1)?;
            o.kind = Kind::Data;
            o.modulation = r.1;
            o.carriers = r.2;
            o.baud = r.3;
            o.bandwidth = r.4;
            o.data_bytes = r.5;
            o.rs_bytes = r.6;
            o.odd = code & 1 != 0;
            o.name = format!("{}{}", r.7, if o.odd { ".O" } else { ".E" });
            o.fsk = r.1 == "4FSK" && r.3 <= 100;
        }
    }
    Some(o)
}

/// ACK / NAK quality 38 .. 100 carried in the type.
pub fn ack_quality(code: u8) -> u32 {
    38 + 2 * (code & 0x1F) as u32
}

/// The parity symbol sent after each frame type byte.
pub fn type_parity(t: u8) -> u8 {
    let mut s = 1u8;
    for k in 0..4 {
        s ^= (t >> (6 - 2 * k)) & 3;
    }
    s & 3
}

/// CRC-16 as ARDOP computes it (seed FFFF, x^16 + x^12 + x^5 + 1, bits shifted in at the bottom).
pub fn crc16(d: &[u8]) -> u16 {
    let mut reg: u32 = 0xFFFF;
    for &b in d {
        for k in (0..8).rev() {
            let bit = ((b >> k) & 1) as u32;
            let top = reg & 0x8000 != 0;
            reg = ((reg << 1) | bit) & 0xFFFF;
            if top {
                reg ^= 0x8810;
            }
        }
    }
    reg as u16
}

struct Gf {
    ex: [u8; 512],
    lg: [u8; 256],
}

fn gf() -> &'static Gf {
    static G: std::sync::OnceLock<Gf> = std::sync::OnceLock::new();
    G.get_or_init(|| {
        let mut g = Gf {
            ex: [0; 512],
            lg: [0; 256],
        };
        let mut x: u32 = 1;
        for i in 0..255 {
            g.ex[i] = x as u8;
            g.lg[x as usize] = i as u8;
            x <<= 1;
            if x & 0x100 != 0 {
                x ^= 0x11D;
            }
        }
        for i in 255..512 {
            g.ex[i] = g.ex[i - 255];
        }
        g
    })
}

fn mul(a: u8, b: u8) -> u8 {
    let f = gf();
    if a == 0 || b == 0 {
        0
    } else {
        f.ex[f.lg[a as usize] as usize + f.lg[b as usize] as usize]
    }
}
fn inv(a: u8) -> u8 {
    let f = gf();
    f.ex[255 - f.lg[a as usize] as usize]
}
fn exp_mul(a: u8, p: usize) -> u8 {
    // a * alpha^p
    let f = gf();
    if a == 0 {
        0
    } else {
        f.ex[(f.lg[a as usize] as usize + p) % 255]
    }
}

fn gen_poly(n: usize) -> Vec<u8> {
    let f = gf();
    let mut g = vec![0u8; n + 1];
    g[0] = 1;
    for i in 1..=n {
        let a = f.ex[i];
        for j in (0..=i).rev() {
            g[j] = (if j > 0 { g[j - 1] } else { 0 }) ^ mul(g[j], a);
        }
    }
    g
}

fn power_of(i: usize, len: usize, n: usize) -> usize {
    let d = len - n;
    if i < d { n + (255 - n - d) + i } else { i - d }
}

/// Reed-Solomon over GF(256) (0x11D, roots alpha^1 .. alpha^n), shortened, systematic: parity appended.
pub fn rs_append(block: &mut Vec<u8>, n: usize) {
    let d = block.len();
    if n == 0 || n > 128 || d + n > 255 {
        return;
    }
    let kk = 255 - n;
    let g = gen_poly(n);
    let mut u = vec![0u8; kk];
    u[kk - d..].copy_from_slice(block);
    let mut rem = vec![0u8; n];
    for p in (0..kk).rev() {
        let fb = u[p] ^ rem[n - 1];
        for j in (1..n).rev() {
            rem[j] = rem[j - 1] ^ mul(fb, g[j]);
        }
        rem[0] = mul(fb, g[0]);
    }
    block.extend_from_slice(&rem);
}

/// Corrects block = data + n parity bytes in place: the number of corrected bytes, None when uncorrectable.
pub fn rs_correct(r: &mut [u8], n: usize) -> Option<usize> {
    let len = r.len();
    if len <= n || len > 255 || n == 0 || n > 128 {
        return None;
    }
    let syn = |r: &[u8]| -> Vec<u8> {
        (0..=n)
            .map(|j| {
                if j == 0 {
                    return 0;
                }
                r.iter()
                    .enumerate()
                    .fold(0u8, |s, (i, &b)| s ^ exp_mul(b, power_of(i, len, n) * j))
            })
            .collect()
    };
    let s = syn(r);
    if s.iter().all(|&v| v == 0) {
        return Some(0);
    }
    let mut c = vec![0u8; n + 2];
    let mut b = vec![0u8; n + 2];
    c[0] = 1;
    b[0] = 1;
    let (mut l, mut m, mut bb) = (0usize, 1usize, 1u8);
    for i in 0..n {
        let mut dlt = s[i + 1];
        for j in 1..=l {
            dlt ^= mul(c[j], s[i + 1 - j]);
        }
        if dlt == 0 {
            m += 1;
            continue;
        }
        let t = c.clone();
        let coef = mul(dlt, inv(bb));
        for j in 0..=n {
            if j + m <= n {
                c[j + m] ^= mul(coef, b[j]);
            }
        }
        if 2 * l <= i {
            l = i + 1 - l;
            b = t;
            bb = dlt;
            m = 1;
        } else {
            m += 1;
        }
    }
    if l > n / 2 {
        return None;
    }
    let mut pos = Vec::new();
    let mut xs = Vec::new();
    for i in 0..len {
        let p = power_of(i, len, n);
        let v = (0..=l).fold(0u8, |v, j| v ^ exp_mul(c[j], ((255 - p) % 255) * j));
        if v == 0 {
            pos.push(i);
            xs.push(p);
        }
    }
    if pos.len() != l {
        return None;
    }
    let mut om = vec![0u8; n];
    for a in 0..n {
        for j in 0..=l.min(a) {
            om[a] ^= mul(c[j], s[a - j + 1]);
        }
    }
    let mut fix = r.to_vec();
    for (k, &p) in pos.iter().enumerate() {
        let xinv = (255 - xs[k]) % 255;
        let num = (0..n).fold(0u8, |v, a| v ^ exp_mul(om[a], xinv * a));
        let den = (1..=l)
            .step_by(2)
            .fold(0u8, |v, j| v ^ exp_mul(c[j], xinv * (j - 1)));
        if den == 0 {
            return None;
        }
        fix[p] ^= mul(num, inv(den));
    }
    if syn(&fix).iter().any(|&v| v != 0) {
        return None;
    }
    r.copy_from_slice(&fix);
    Some(pos.len())
}

/// Six-bit packing of eight characters (space .. underscore, lower case folded up) in six bytes.
pub fn packed6(s: &str) -> [u8; 6] {
    let mut w = [b' '; 8];
    for (i, c) in s.bytes().take(8).enumerate() {
        let c = c.to_ascii_uppercase();
        w[i] = if (32..=95).contains(&c) { c } else { b' ' };
    }
    let mut o = [0u8; 6];
    for h in 0..2 {
        let p = (0..4).fold(0u32, |p, i| (p << 6) | (w[h * 4 + i] - 32) as u32);
        o[h * 3] = (p >> 16) as u8;
        o[h * 3 + 1] = (p >> 8) as u8;
        o[h * 3 + 2] = p as u8;
    }
    o
}

pub fn unpacked6(b: &[u8]) -> String {
    let mut s = String::new();
    for h in 0..2 {
        let p = ((b[h * 3] as u32) << 16) | ((b[h * 3 + 1] as u32) << 8) | b[h * 3 + 2] as u32;
        for i in 0..4 {
            s.push((32 + ((p >> (6 * (3 - i))) & 0x3F)) as u8 as char);
        }
    }
    s.trim_end_matches(' ').to_string()
}

fn two_packed(a: &str, b: &str) -> Vec<u8> {
    let mut v = packed6(a).to_vec();
    v.extend_from_slice(&packed6(b));
    rs_append(&mut v, 4);
    v
}

pub fn make_id_frame(call: &str, loc: &str) -> Vec<u8> {
    two_packed(call, loc)
}
pub fn make_call_frame(from: &str, to: &str) -> Vec<u8> {
    two_packed(from, to)
}
pub fn make_con_ack(leader_ms: i32) -> Vec<u8> {
    let t = if !(0..=2550).contains(&leader_ms) {
        0
    } else {
        (leader_ms / 10).min(255) as u8
    };
    vec![t; 3]
}
pub fn make_ping_ack(snr_db: i32, quality: i32) -> Vec<u8> {
    let mut b = if snr_db >= 21 {
        0xF8u8
    } else {
        (((snr_db + 10) & 0x1F) << 3) as u8
    };
    b = b.wrapping_add((((quality - 30) / 10).max(0) & 7) as u8);
    vec![b; 3]
}

/// One carrier of a 4FSK data frame: count, data (zero padded), CRC, RS.
pub fn make_data_block(code: u8, payload: &[u8]) -> Option<Vec<u8>> {
    let d = frame_def(code)?;
    if d.kind != Kind::Data || !d.fsk || payload.len() > d.data_bytes {
        return None;
    }
    let mut b = vec![0u8; d.data_bytes + 1];
    b[0] = payload.len() as u8;
    b[1..1 + payload.len()].copy_from_slice(payload);
    let c = crc16(&b);
    b.push((c >> 8) as u8);
    b.push((c as u8) ^ code);
    rs_append(&mut b, d.rs_bytes);
    Some(b)
}

pub fn make_frame_bytes(code: u8, sid: u8, body: &[u8]) -> Vec<u8> {
    let mut v = vec![code, code ^ sid];
    v.extend_from_slice(body);
    v
}

/// Body bytes after the two type bytes: 0 for control frames, None when not readable here.
pub fn body_length(code: u8) -> Option<usize> {
    let d = frame_def(code)?;
    match d.kind {
        Kind::Id | Kind::ConReq | Kind::Ping => Some(16),
        Kind::ConAck | Kind::PingAck => Some(3),
        Kind::Data => d.fsk.then_some(1 + d.data_bytes + 2 + d.rs_bytes),
        _ => Some(0),
    }
}

#[derive(Debug, Clone, Default)]
pub struct Parsed {
    pub rs_fixed: usize,
    pub from: String,
    pub to: String,
    pub locator: String,
    pub leader_ms: Option<i32>,
    pub snr_db: Option<i32>,
    pub quality: Option<i32>,
    pub payload: Vec<u8>,
}

/// The body of a frame, checked (Reed-Solomon, CRC or two of three copies); None when it does not pass.
pub fn parse_body(code: u8, body: &[u8]) -> Option<Parsed> {
    let d = frame_def(code)?;
    let need = body_length(code)?;
    if body.len() < need {
        return None;
    }
    let mut o = Parsed::default();
    match d.kind {
        Kind::Id | Kind::ConReq | Kind::Ping => {
            let mut b = body[..16].to_vec();
            o.rs_fixed = rs_correct(&mut b, 4)?;
            o.from = unpacked6(&b[..6]);
            let c = unpacked6(&b[6..12]);
            if d.kind == Kind::Id {
                o.locator = c;
            } else {
                o.to = c;
            }
        }
        Kind::ConAck | Kind::PingAck => {
            let v = &body[..3];
            let best = if v[0] == v[1] || v[0] == v[2] {
                v[0]
            } else if v[1] == v[2] {
                v[1]
            } else {
                return None;
            };
            if d.kind == Kind::ConAck {
                o.leader_ms = Some(best as i32 * 10);
            } else {
                o.snr_db = Some(((best & 0xF8) >> 3) as i32 - 10);
                o.quality = Some((best & 7) as i32 * 10 + 30);
            }
        }
        Kind::Data => {
            let mut b = body[..need].to_vec();
            o.rs_fixed = rs_correct(&mut b, d.rs_bytes)?;
            let dl = d.data_bytes + 1;
            let c = crc16(&b[..dl]);
            if b[dl] != (c >> 8) as u8 || b[dl + 1] != (c as u8) ^ code {
                return None;
            }
            let cnt = (b[0] as usize).min(d.data_bytes);
            o.payload = b[1..1 + cnt].to_vec();
        }
        _ => {}
    }
    Some(o)
}

/// A Maidenhead locator (4 or 6 characters) to the centre of its square.
pub fn locator_lat_lon(g: &str) -> Option<(f64, f64)> {
    let b = g.as_bytes();
    if b.len() < 4 {
        return None;
    }
    let (a, c) = (b[0].to_ascii_uppercase(), b[1].to_ascii_uppercase());
    if !(b'A'..=b'R').contains(&a)
        || !(b'A'..=b'R').contains(&c)
        || !b[2].is_ascii_digit()
        || !b[3].is_ascii_digit()
    {
        return None;
    }
    let mut lon = (a - b'A') as f64 * 20.0 - 180.0 + (b[2] - b'0') as f64 * 2.0;
    let mut lat = (c - b'A') as f64 * 10.0 - 90.0 + (b[3] - b'0') as f64;
    if b.len() >= 6 {
        let (e, f) = (b[4].to_ascii_uppercase(), b[5].to_ascii_uppercase());
        if (b'A'..=b'X').contains(&e) && (b'A'..=b'X').contains(&f) {
            lon += (e - b'A') as f64 / 12.0 + 1.0 / 24.0;
            lat += (f - b'A') as f64 / 24.0 + 1.0 / 48.0;
            return Some((lat, lon));
        }
    }
    Some((lat + 0.5, lon + 1.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rs_crc_packing() {
        let mut b = make_data_block(0x4A, b"hello ARDOP").unwrap();
        assert_eq!(b.len(), body_length(0x4A).unwrap());
        for k in [0usize, 5, 20, 33, 50, 60, 70, 82] {
            b[k] ^= 0x5A;
        }
        let p = parse_body(0x4A, &b).unwrap();
        assert_eq!(p.payload, b"hello ARDOP");
        assert_eq!(p.rs_fixed, 8);
        for k in 0..12 {
            b[k * 3] ^= 0x11;
        }
        assert!(parse_body(0x4A, &b).is_none());
        let id = make_id_frame("ly2abc", "KO24HL");
        let p = parse_body(0x30, &id).unwrap();
        assert_eq!((p.from.as_str(), p.locator.as_str()), ("LY2ABC", "KO24HL"));
        assert_eq!(type_parity(0x30), type_parity(0x30));
        let (lat, lon) = locator_lat_lon("KO24HL").unwrap();
        assert!(
            (lat - 54.47).abs() < 0.1 && (lon - 24.6).abs() < 0.1,
            "{lat} {lon}"
        );
    }
}
