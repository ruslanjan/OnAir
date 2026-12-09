// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Yaesu System Fusion (C4FM) air interface (port of `core/src/fusion/fusion_proto.cpp`), written from Yaesu's public "Amateur Radio
//! Digital Specs" (revision 1.01): a frame is 100 ms = 960 bits = 480 dibits at 4800 symbols/s: the frame sync (40 bits, D471C9634D),
//! the FICH (200 bits) and a 720 bit payload. FICH: 32 bits + CRC-16 in four Golay (24,12) words, K=5 rate 1/2 code, dibit
//! interleaver. DCH units: 20 bytes in 360 bits or 10 bytes in 200 bits (V/D mode 2), PN9 whitening and CRC. V/D mode 2 voice:
//! 49 bits in 104 (the first 27 three times). The layout is bit-identical to what MMDVMHost writes (tested in the C++ app).

use std::sync::OnceLock;

pub const SYNC_WORD: u64 = 0xD4_71C9_634D;
pub const FRAME_BITS: usize = 960;
pub const FRAME_DIBITS: usize = 480;
pub const SYNC_DIBITS: usize = 20;

/// Dibit to symbol level (Table 3-1): 00 = +1, 01 = +3, 10 = -1, 11 = -3.
pub fn dibit_level(d: u8) -> i8 {
    match d & 3 {
        0 => 1,
        1 => 3,
        2 => -1,
        _ => -3,
    }
}
pub fn level_dibit(l: i8) -> u8 {
    match l {
        1 => 0,
        3 => 1,
        -1 => 2,
        _ => 3,
    }
}

pub fn sync_levels() -> [i8; SYNC_DIBITS] {
    let mut o = [0i8; SYNC_DIBITS];
    for (i, v) in o.iter_mut().enumerate() {
        *v = dibit_level(((SYNC_WORD >> (38 - 2 * i)) & 3) as u8);
    }
    o
}

/// Written in rows of `row_len` items of `unit` values, read by columns (or back).
fn ilv<T: Copy + Default>(inp: &[T], row_len: usize, unit: usize, inverse: bool) -> Vec<T> {
    let items = inp.len() / unit;
    if row_len == 0 || !items.is_multiple_of(row_len) {
        return inp.to_vec();
    }
    let depth = items / row_len;
    let mut out = vec![T::default(); inp.len()];
    for k in 0..items {
        let src = (k % depth) * row_len + k / depth;
        let (a, b) = if inverse { (k, src) } else { (src, k) };
        for u in 0..unit {
            out[b * unit + u] = inp[a * unit + u];
        }
    }
    out
}

fn put_bits(out: &mut Vec<u8>, v: u32, n: usize) {
    for b in (0..n).rev() {
        out.push(((v >> b) & 1) as u8);
    }
}
fn get_bits(p: &[u8]) -> u32 {
    p.iter().fold(0, |v, &b| (v << 1) | u32::from(b & 1))
}
fn bytes_to_bits(p: &[u8], out: &mut Vec<u8>) {
    for &x in p {
        for b in (0..8).rev() {
            out.push((x >> b) & 1);
        }
    }
}
fn bits_to_bytes(bits: &[u8], out: &mut [u8]) {
    out.iter_mut().for_each(|v| *v = 0);
    for (i, &b) in bits.iter().enumerate() {
        if b != 0 && i / 8 < out.len() {
            out[i / 8] |= 0x80 >> (i % 8);
        }
    }
}

/// x^16 + x^12 + x^5 + 1, start 0, MSB first, inverted.
pub fn crc16(bits: &[u8]) -> u16 {
    let mut c: u16 = 0;
    for &b in bits {
        let fb = ((c >> 15) & 1) ^ u16::from(b & 1);
        c <<= 1;
        if fb != 0 {
            c ^= 0x1021;
        }
    }
    !c
}

fn golay23(d: u16) -> u32 {
    let mut r = u32::from(d) << 11;
    for b in (11..=22).rev() {
        if r & (1 << b) != 0 {
            r ^= 0xC75 << (b - 11);
        }
    }
    (u32::from(d) << 11) | (r & 0x7FF)
}

pub fn golay24(d: u16) -> u32 {
    let c = golay23(d & 0xFFF);
    (c << 1) | (c.count_ones() & 1)
}

/// The nearest codeword within 3 errors: (data, errors).
pub fn golay24_decode(w: u32) -> Option<(u16, u32)> {
    static T: OnceLock<Vec<u32>> = OnceLock::new();
    let t = T.get_or_init(|| (0..4096u16).map(golay24).collect());
    let mut best = (99, 0usize);
    for (i, &c) in t.iter().enumerate() {
        let d = ((w ^ c) & 0xFF_FFFF).count_ones();
        if d < best.0 {
            best = (d, i);
        }
    }
    (best.0 <= 3).then_some((best.1 as u16, best.0))
}

/// Rate 1/2, K=5, G1 = 1 + x^3 + x^4, G2 = 1 + x + x^2 + x^4.
pub fn conv_encode(inp: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(inp.len() * 2);
    let mut h = [0u8; 5];
    for &b in inp {
        h[0] = b & 1;
        out.push(h[0] ^ h[3] ^ h[4]);
        out.push(h[0] ^ h[1] ^ h[2] ^ h[4]);
        for k in (1..5).rev() {
            h[k] = h[k - 1];
        }
    }
    out
}

/// Soft Viterbi (positive = a 1): the bits (tail included) and the coded bits that disagree with the re-encoded path.
pub fn conv_decode_soft(soft: &[f32]) -> (Vec<u8>, u32) {
    let n = soft.len() / 2;
    const INF: f32 = 1e30;
    let mut pm = [INF; 16];
    pm[0] = 0.0;
    let mut from = vec![[0u8; 16]; n];
    let mut inp = vec![[0u8; 16]; n];
    for t in 0..n {
        let mut npm = [INF; 16];
        let (a, b) = (soft[2 * t], soft[2 * t + 1]);
        for s in 0..16usize {
            if pm[s] >= INF {
                continue;
            }
            for u in 0..2usize {
                let (h1, h2, h3, h4) = (s & 1, (s >> 1) & 1, (s >> 2) & 1, (s >> 3) & 1);
                let o1 = u ^ h3 ^ h4;
                let o2 = u ^ h1 ^ h2 ^ h4;
                let m = pm[s] + if o1 != 0 { -a } else { a } + if o2 != 0 { -b } else { b };
                let ns = ((s << 1) | u) & 15;
                if m < npm[ns] {
                    npm[ns] = m;
                    from[t][ns] = s as u8;
                    inp[t][ns] = u as u8;
                }
            }
        }
        pm = npm;
    }
    let mut out = vec![0u8; n];
    let mut s = 0usize;
    for t in (0..n).rev() {
        out[t] = inp[t][s];
        s = from[t][s] as usize;
    }
    let re = conv_encode(&out);
    let err = re
        .iter()
        .zip(soft)
        .filter(|(r, s)| (**s > 0.0) != (**r != 0))
        .count() as u32;
    (out, err)
}

/// PN(9,5), register 111001001, restarted per unit.
pub fn whiten(bits: &mut [u8]) {
    let mut s = [1u8, 0, 0, 1, 0, 0, 1, 1, 1];
    for b in bits.iter_mut() {
        *b ^= s[0];
        let fb = s[0] ^ s[4];
        for k in 0..8 {
            s[k] = s[k + 1];
        }
        s[8] = fb;
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fich {
    /// Frame type: 0 header, 1 communication, 2 terminator, 3 test.
    pub fi: u8,
    /// Callsign information (2: callsigns 1, 2 and 3).
    pub cs: u8,
    /// Call mode: 0 group / CQ, 3 individual.
    pub cm: u8,
    pub bn: u8,
    pub bt: u8,
    pub fn_: u8,
    pub ft: u8,
    /// Message routing: 0 direct, 1 downlink (uplink idle), 2 downlink (uplink busy).
    pub mr: u8,
    pub voip: u8,
    /// Data type: 0 V/D mode 1, 1 data FR, 2 V/D mode 2, 3 voice FR.
    pub dt: u8,
    pub sql_off: u8,
    pub sql_code: u8,
}

impl Default for Fich {
    fn default() -> Self {
        Fich {
            fi: 1,
            cs: 2,
            cm: 0,
            bn: 0,
            bt: 0,
            fn_: 0,
            ft: 0,
            mr: 0,
            voip: 0,
            dt: 0,
            sql_off: 0,
            sql_code: 0,
        }
    }
}

pub fn fich_pack(f: &Fich) -> u32 {
    (u32::from(f.fi & 3) << 30)
        | (u32::from(f.cs & 3) << 28)
        | (u32::from(f.cm & 3) << 26)
        | (u32::from(f.bn & 3) << 24)
        | (u32::from(f.bt & 3) << 22)
        | (u32::from(f.fn_ & 7) << 19)
        | (u32::from(f.ft & 7) << 16)
        | (u32::from(f.mr & 7) << 11)
        | (u32::from(f.voip & 1) << 10)
        | (u32::from(f.dt & 3) << 8)
        | (u32::from(f.sql_off & 1) << 7)
        | u32::from(f.sql_code & 127)
}

pub fn fich_unpack(w: u32) -> Fich {
    Fich {
        fi: ((w >> 30) & 3) as u8,
        cs: ((w >> 28) & 3) as u8,
        cm: ((w >> 26) & 3) as u8,
        bn: ((w >> 24) & 3) as u8,
        bt: ((w >> 22) & 3) as u8,
        fn_: ((w >> 19) & 7) as u8,
        ft: ((w >> 16) & 7) as u8,
        mr: ((w >> 11) & 7) as u8,
        voip: ((w >> 10) & 1) as u8,
        dt: ((w >> 8) & 3) as u8,
        sql_off: ((w >> 7) & 1) as u8,
        sql_code: (w & 127) as u8,
    }
}

pub fn fich_encode(f: &Fich) -> Vec<u8> {
    let mut b = Vec::new();
    put_bits(&mut b, fich_pack(f), 32);
    let c = crc16(&b);
    put_bits(&mut b, u32::from(c), 16);
    let mut g = Vec::new();
    for i in 0..4 {
        put_bits(
            &mut g,
            golay24(get_bits(&b[12 * i..12 * i + 12]) as u16),
            24,
        );
    }
    g.extend_from_slice(&[0; 4]);
    ilv(&conv_encode(&g), 5, 2, false)
}

/// The FICH from 200 soft values; None when a Golay word or the CRC fails. Also the corrected bit count.
pub fn fich_decode(soft: &[f32]) -> Option<(Fich, u32)> {
    let (g, mut fixes) = conv_decode_soft(&ilv(&soft[..200], 5, 2, true));
    let mut d = Vec::new();
    for i in 0..4 {
        let (v, e) = golay24_decode(get_bits(&g[24 * i..24 * i + 24]))?;
        fixes += e;
        put_bits(&mut d, u32::from(v), 12);
    }
    if u32::from(crc16(&d[..32])) != get_bits(&d[32..48]) {
        return None;
    }
    Some((fich_unpack(get_bits(&d[..32])), fixes))
}

pub fn dch_encode(bytes: &[u8]) -> Vec<u8> {
    let mut b = Vec::new();
    bytes_to_bits(bytes, &mut b);
    whiten(&mut b);
    let c = crc16(&b);
    put_bits(&mut b, u32::from(c), 16);
    b.extend_from_slice(&[0; 4]);
    ilv(
        &conv_encode(&b),
        if bytes.len() == 20 { 9 } else { 5 },
        2,
        false,
    )
}

/// A DCH unit from its soft values (360 for 20 bytes, 200 for 10); None when the CRC fails.
pub fn dch_decode(soft: &[f32]) -> Option<Vec<u8>> {
    let nbytes = if soft.len() == 360 { 20 } else { 10 };
    let rows = if nbytes == 20 { 9 } else { 5 };
    let (d, _) = conv_decode_soft(&ilv(soft, rows, 2, true));
    let n = nbytes * 8;
    if d.len() < n + 16 || u32::from(crc16(&d[..n])) != get_bits(&d[n..n + 16]) {
        return None;
    }
    let mut w = d[..n].to_vec();
    whiten(&mut w);
    let mut out = vec![0u8; nbytes];
    bits_to_bytes(&w, &mut out);
    Some(out)
}

pub fn vd2_voice_encode(v: &[u8]) -> Vec<u8> {
    let mut b = Vec::with_capacity(104);
    for i in 0..27 {
        for _ in 0..3 {
            b.push(v[i] & 1);
        }
    }
    for i in 27..49 {
        b.push(v[i] & 1);
    }
    b.push(0);
    whiten(&mut b);
    ilv(&b, 26, 1, false)
}

pub fn vd2_voice_decode(bits104: &[u8]) -> [u8; 49] {
    let mut b = ilv(bits104, 26, 1, true);
    whiten(&mut b);
    let mut o = [0u8; 49];
    for i in 0..27 {
        o[i] = u8::from(b[3 * i] + b[3 * i + 1] + b[3 * i + 2] >= 2);
    }
    o[27..49].copy_from_slice(&b[81..103]);
    o
}

/// Kind 1 V/D mode 1 channel frame (9 bytes), 2 V/D mode 2 (49 bits in 7 bytes), 3 voice FR channel frame (18 bytes).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VoiceUnit {
    pub kind: u8,
    pub bytes: Vec<u8>,
}

#[derive(Clone, Debug, Default)]
pub struct FrameContent {
    pub fich: Fich,
    pub units: Vec<Vec<u8>>,
    pub unit_ok: Vec<bool>,
    pub voice: Vec<VoiceUnit>,
}

/// The 960 bits of a frame (sync included); None when the content does not fit its data type.
pub fn build_frame_bits(c: &FrameContent) -> Option<Vec<u8>> {
    let mut out = Vec::with_capacity(FRAME_BITS);
    put_bits(&mut out, (SYNC_WORD >> 8) as u32, 32);
    put_bits(&mut out, (SYNC_WORD & 0xFF) as u32, 8);
    out.extend(fich_encode(&c.fich));
    let f = &c.fich;
    let hdr = f.fi == 0 || f.fi == 2;
    let unit = |i: usize, n: usize| {
        c.units
            .get(i)
            .filter(|u| u.len() == n)
            .map(|u| dch_encode(u))
    };
    if hdr || f.dt == 1 {
        let (u0, u1) = (unit(0, 20)?, unit(1, 20)?);
        for i in 0..5 {
            out.extend_from_slice(&u0[72 * i..72 * (i + 1)]);
            out.extend_from_slice(&u1[72 * i..72 * (i + 1)]);
        }
    } else if f.dt == 0 {
        let u = unit(0, 20)?;
        if c.voice.len() != 5 {
            return None;
        }
        for i in 0..5 {
            if c.voice[i].bytes.len() != 9 {
                return None;
            }
            out.extend_from_slice(&u[72 * i..72 * (i + 1)]);
            bytes_to_bits(&c.voice[i].bytes, &mut out);
        }
    } else if f.dt == 2 {
        let u = unit(0, 10)?;
        if c.voice.len() != 5 {
            return None;
        }
        for i in 0..5 {
            if c.voice[i].bytes.len() != 7 {
                return None;
            }
            let mut v = Vec::new();
            bytes_to_bits(&c.voice[i].bytes, &mut v);
            out.extend_from_slice(&u[40 * i..40 * (i + 1)]);
            out.extend(vd2_voice_encode(&v));
        }
    } else {
        if f.fn_ == 0 && f.ft == 1 {
            let u = unit(0, 20)?;
            if c.voice.len() != 2 {
                return None;
            }
            out.extend_from_slice(&u);
            out.extend_from_slice(&[0; 72]); // reserved
        } else if c.voice.len() != 5 {
            return None;
        }
        for v in &c.voice {
            if v.bytes.len() != 18 {
                return None;
            }
            bytes_to_bits(&v.bytes, &mut out);
        }
    }
    (out.len() == FRAME_BITS).then_some(out)
}

/// Reads a frame from 960 hard bits and their soft values (positive = 1); None when the FICH does not check.
pub fn parse_frame(b: &[u8], sf: &[f32]) -> Option<FrameContent> {
    if b.len() < FRAME_BITS || sf.len() < FRAME_BITS {
        return None;
    }
    let (fich, _) = fich_decode(&sf[40..240])?;
    let mut c = FrameContent {
        fich,
        ..FrameContent::default()
    };
    let p = &b[240..];
    let sp = &sf[240..];
    let add_unit = |c: &mut FrameContent, at: &[usize]| {
        let soft: Vec<f32> = at.iter().map(|&k| sp[k]).collect();
        let d = dch_decode(&soft);
        c.unit_ok.push(d.is_some());
        c.units.push(d.unwrap_or_default());
    };
    let span = |v: &mut Vec<usize>, from: usize, n: usize| v.extend(from..from + n);
    let hdr = fich.fi == 0 || fich.fi == 2;
    if hdr || fich.dt == 1 {
        let (mut a0, mut a1) = (Vec::new(), Vec::new());
        for i in 0..5 {
            span(&mut a0, 144 * i, 72);
            span(&mut a1, 144 * i + 72, 72);
        }
        add_unit(&mut c, &a0);
        add_unit(&mut c, &a1);
    } else if fich.dt == 0 {
        let mut at = Vec::new();
        for i in 0..5 {
            span(&mut at, 144 * i, 72);
            let mut v = vec![0u8; 9];
            bits_to_bytes(&p[144 * i + 72..144 * i + 144], &mut v);
            c.voice.push(VoiceUnit { kind: 1, bytes: v });
        }
        add_unit(&mut c, &at);
    } else if fich.dt == 2 {
        let mut at = Vec::new();
        for i in 0..5 {
            span(&mut at, 144 * i, 40);
            let v49 = vd2_voice_decode(&p[144 * i + 40..144 * i + 144]);
            let mut v = vec![0u8; 7];
            bits_to_bytes(&v49, &mut v);
            c.voice.push(VoiceUnit { kind: 2, bytes: v });
        }
        add_unit(&mut c, &at);
    } else if fich.fn_ == 0 && fich.ft == 1 {
        let at: Vec<usize> = (0..360).collect();
        add_unit(&mut c, &at);
        for i in 0..2 {
            let mut v = vec![0u8; 18];
            bits_to_bytes(&p[432 + 144 * i..432 + 144 * (i + 1)], &mut v);
            c.voice.push(VoiceUnit { kind: 3, bytes: v });
        }
    } else {
        for i in 0..5 {
            let mut v = vec![0u8; 18];
            bits_to_bytes(&p[144 * i..144 * (i + 1)], &mut v);
            c.voice.push(VoiceUnit { kind: 3, bytes: v });
        }
    }
    Some(c)
}

/// Printable ASCII, trailing spaces removed, NUL as space, others as '.'.
pub fn trim_field(p: &[u8]) -> String {
    let s: String = p
        .iter()
        .map(|&c| {
            if (32..127).contains(&c) {
                c as char
            } else if c == 0 {
                ' '
            } else {
                '.'
            }
        })
        .collect();
    s.trim_end().to_owned()
}

pub fn pad_field(s: &str, n: usize) -> Vec<u8> {
    let mut v: Vec<u8> = s.bytes().take(n).collect();
    v.resize(n, b' ');
    v
}

/// Fusion GPS in the slow data (tags 0x22 0x62 or 0x47 0x64, packed digit latitude and longitude, the radio model byte; layout as
/// in Jonathan Naylor's YSFGateway): (lat, lon, radio).
pub fn gps_parse(b: &[u8]) -> Option<(f64, f64, String)> {
    let n = b.len();
    if n < 15 || !((b[1] == 0x22 && b[2] == 0x62) || (b[1] == 0x47 && b[2] == 0x64)) {
        return None;
    }
    let mut end = None;
    for i in (1..n - 1).rev() {
        if b[i] != 0x03 {
            continue;
        }
        let c = b[..=i].iter().fold(0u8, |a, &x| a.wrapping_add(x));
        if c == b[i + 1] {
            end = Some(i);
            break;
        }
    }
    if end? < 14 {
        return None;
    }
    if (5..=10).any(|i| !matches!(b[i] >> 4, 5 | 3)) {
        return None;
    }
    let dig = |x: u8| u32::from(x & 15);
    let la_d = dig(b[5]) * 10 + dig(b[6]);
    let la_m = dig(b[7]) * 10 + dig(b[8]);
    let la_f = dig(b[9]) * 10 + dig(b[10]);
    if la_d > 89 || la_m > 59 || la_f > 99 {
        return None;
    }
    let lat_s = if b[8] >> 4 == 5 { 1.0 } else { -1.0 };
    let lon_s = if b[10] >> 4 == 3 { 1.0 } else { -1.0 };
    let v = b[11];
    let lo_d = if b[9] >> 4 == 5 {
        match v {
            0x76..=0x7F => i32::from(v) - 0x76,
            0x6C..=0x75 => 100 + i32::from(v) - 0x6C,
            0x26..=0x6B => 110 + i32::from(v) - 0x26,
            _ => -1,
        }
    } else if (0x26..=0x7F).contains(&v) {
        10 + i32::from(v) - 0x26
    } else {
        -1
    };
    let m = b[12];
    let lo_m = match m {
        0x58..=0x61 => i32::from(m) - 0x58,
        0x26..=0x57 => 10 + i32::from(m) - 0x26,
        _ => -1,
    };
    let fr = if (0x1C..=0x7F).contains(&b[13]) {
        i32::from(b[13]) - 0x1C
    } else {
        -1
    };
    if lo_d < 0 || lo_m < 0 || !(0..=99).contains(&fr) || lo_d > 179 || lo_m > 59 {
        return None;
    }
    let lat = lat_s * (f64::from(la_d) + (f64::from(la_m) + f64::from(la_f) * 0.01) / 60.0);
    let lon = lon_s * (f64::from(lo_d) + (f64::from(lo_m) + f64::from(fr) * 0.01) / 60.0);
    Some((lat, lon, radio_name(b[4])))
}

pub fn radio_name(b: u8) -> String {
    match b {
        0x20 => "DR-2X".into(),
        0x24 => "FT-1D".into(),
        0x25 => "FTM-400D".into(),
        0x26 => "DR-1X".into(),
        0x27 => "FT-991A".into(),
        0x28 => "FT-2D".into(),
        0x29 => "FTM-100D".into(),
        0x30 => "FT-3D".into(),
        0x31 => "FTM-300D".into(),
        0x33 => "FT-5D".into(),
        _ => format!("0x{b:02X}"),
    }
}

/// A GPS block that [`gps_parse`] reads (for the test signal).
pub fn gps_block(lat: f64, lon: f64, radio: u8) -> Vec<u8> {
    let mut b = vec![0u8; 16];
    b[1] = 0x22;
    b[2] = 0x62;
    b[3] = 0x00;
    b[4] = radio;
    let (la, lo) = (lat.abs(), lon.abs());
    let la_d = la as u32;
    let la_mm = ((la - f64::from(la_d)) * 6000.0).round() as u32; // minutes * 100
    let (la_m, la_f) = ((la_mm / 100).min(59), la_mm % 100);
    let lo_d = lo as u32;
    let lo_mm = ((lo - f64::from(lo_d)) * 6000.0).round() as u32;
    let (lo_m, lo_f) = ((lo_mm / 100).min(59), lo_mm % 100);
    let hi_lon = if (10..100).contains(&lo_d) {
        0x30
    } else {
        0x50
    };
    b[5] = 0x50 | (la_d / 10) as u8;
    b[6] = 0x50 | (la_d % 10) as u8;
    b[7] = 0x50 | (la_m / 10) as u8;
    b[8] = (if lat >= 0.0 { 0x50 } else { 0x30 }) | (la_m % 10) as u8;
    b[9] = hi_lon | (la_f / 10) as u8;
    b[10] = (if lon >= 0.0 { 0x30 } else { 0x50 }) | (la_f % 10) as u8;
    b[11] = match lo_d {
        0..=9 => 0x76 + lo_d as u8,
        10..=99 => 0x26 + (lo_d - 10) as u8,
        100..=109 => 0x6C + (lo_d - 100) as u8,
        _ => 0x26 + (lo_d.min(179) - 110) as u8,
    };
    b[12] = if lo_m < 10 {
        0x58 + lo_m as u8
    } else {
        0x26 + (lo_m - 10) as u8
    };
    b[13] = 0x1C + lo_f as u8;
    b[14] = 0x03;
    b[15] = b[..15].iter().fold(0u8, |a, &x| a.wrapping_add(x));
    b
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn golay_crc_fich_dch() {
        for d in [0u16, 0x123, 0xFFF] {
            assert_eq!(golay24_decode(golay24(d) ^ 0x10_0101), Some((d, 3)));
        }
        let f = Fich {
            fi: 1,
            dt: 2,
            fn_: 5,
            ft: 7,
            sql_code: 42,
            ..Fich::default()
        };
        let soft: Vec<f32> = fich_encode(&f)
            .iter()
            .map(|&b| if b != 0 { 1.0 } else { -1.0 })
            .collect();
        assert_eq!(fich_decode(&soft).map(|x| x.0), Some(f));
        for n in [10, 20] {
            let u: Vec<u8> = (0..n as u8).map(|x| x.wrapping_mul(37)).collect();
            let mut soft: Vec<f32> = dch_encode(&u)
                .iter()
                .map(|&b| if b != 0 { 1.0 } else { -1.0 })
                .collect();
            soft[3] = -soft[3];
            soft[50] = -soft[50];
            assert_eq!(dch_decode(&soft), Some(u));
        }
        let v: Vec<u8> = (0..49).map(|i| (i * 7 % 3 == 0) as u8).collect();
        assert_eq!(&vd2_voice_decode(&vd2_voice_encode(&v))[..], &v[..]);
        for (la, lo) in [
            (54.6872, 25.2797),
            (-33.86, 151.21),
            (40.0, -3.7),
            (1.5, 5.25),
            (60.0, 105.5),
        ] {
            let (a, b, r) = gps_parse(&gps_block(la, lo, 0x30)).unwrap();
            assert!((a - la).abs() < 2e-4 && (b - lo).abs() < 2e-4, "{a} {b}");
            assert_eq!(r, "FT-3D");
        }
    }
}
