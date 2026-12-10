// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MAC/packet codes and tables (port of `mac_proto.cpp`). D2-MAC/packet
//! follows ETS 300 250 (EBU SPB 489): line structure, sync words, the
//! special data of line 625 (FSD, UDT, SDF, RDF with their BCH codes), bit
//! interleaving and energy dispersal, duobinary coding, the vision signal
//! (3:2 luminance, 3:1 colour difference), packets (Golay (23,12) header,
//! 91 bytes), companded sound (14/10 bit near-instantaneous law), the
//! service identification channel and the modulation (13.5 MHz/V, linear
//! pre-emphasis, 25 Hz energy dispersal). D-MAC's burst is laid out by
//! analogy (not checked against EBU Tech. 3258), as in the C++.
use std::sync::OnceLock;

pub const CLOCK_HZ: f64 = 20.25e6;
pub const LINE_SAMPLES: usize = 1296;
pub const LINES: usize = 625;
pub const DEV_HZ_PER_V: f64 = 13.5e6;
pub const DISPERSAL_HZ_PP: f64 = 600e3;
pub const DATA_AMP: f32 = 0.4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Variant {
    D2,
    D,
}

pub const SUBFRAME_BITS: usize = 99;
pub const PACKET_BITS: usize = 751;
pub const PACKET_BYTES: usize = 91;
pub const DATA_LINES: usize = 623;

pub const CLAMP_FIRST: usize = 211;
pub const CLAMP_LAST: usize = 225;
pub const CHROMA_FIRST: usize = 236;
pub const CHROMA_N: usize = 349;
pub const LUMA_FIRST: usize = 590;
pub const LUMA_N: usize = 697;
pub const FIELD1_FIRST: usize = 23;
pub const FIELD2_FIRST: usize = 335;
pub const FIELD_ROWS: usize = 288;
/// E'U on odd lines, E'V on even lines.
pub fn chroma_is_u(line: usize) -> bool {
    line & 1 == 1
}
pub const REF_GREY: (usize, usize) = (222, 360);
pub const REF_WHITE: (usize, usize) = (384, 522);
pub const REF_BLACK: (usize, usize) = (546, 684);
pub const U_SCALE: f32 = 0.733;
pub const V_SCALE: f32 = 0.927;
pub const PRE_A: f64 = std::f64::consts::FRAC_1_SQRT_2;
pub const PRE_F1: f64 = 0.84e6;
pub const PRE_F2: f64 = 1.5e6;

pub const LSW_W1: u8 = 0x0B;

/// Bit i (0..5) of W1 or W2 (= not W1), first transmitted first.
pub fn lsw_bit(w1: bool, i: usize) -> u8 {
    let b = (LSW_W1 >> (5 - i)) & 1;
    if w1 { b } else { 1 - b }
}

/// The 96-bit frame synchronising sequence of line 625 (inverted on odd frames).
pub fn fsd_bit(i: usize) -> u8 {
    const SEQ: [u8; 12] = [
        0x55, 0x55, 0x55, 0x55, 0x65, 0xAE, 0xF3, 0x15, 0x3F, 0x41, 0xC2, 0x46,
    ];
    (SEQ[(i >> 3) % 12] >> (7 - (i & 7))) & 1
}

pub const CLAMP_MARKER: u32 = 0xEAF3_927F;

// ---------------------------------------------------------------- Golay (23,12)

const GOLAY_G: u32 = 0xC75;

fn poly_mod(mut v: u32, deg: u32, g: u32, gdeg: u32) -> u32 {
    let mut b = deg as i32 - 1;
    while b >= gdeg as i32 {
        if (v >> b) & 1 == 1 {
            v ^= g << (b as u32 - gdeg);
        }
        b -= 1;
    }
    v
}

pub fn golay23_encode(info: &[u8; 12]) -> [u8; 23] {
    let m = info.iter().fold(0u32, |m, &b| (m << 1) | (b & 1) as u32);
    let r = poly_mod(m << 11, 23, GOLAY_G, 11);
    let c = (m << 11) | r;
    let mut out = [0u8; 23];
    for (i, o) in out.iter_mut().enumerate() {
        *o = ((c >> (22 - i)) & 1) as u8;
    }
    out
}

/// Decodes (always: the code is perfect); returns the corrected errors.
pub fn golay23_decode(inp: &[u8]) -> ([u8; 12], u32) {
    let mut c = inp
        .iter()
        .take(23)
        .fold(0u32, |c, &b| (c << 1) | (b & 1) as u32);
    let s = poly_mod(c, 23, GOLAY_G, 11) as usize;
    let e = golay_table()[s];
    let e = if e == u32::MAX { 0 } else { e };
    c ^= e;
    let mut info = [0u8; 12];
    for (i, o) in info.iter_mut().enumerate() {
        *o = ((c >> (22 - i)) & 1) as u8;
    }
    (info, e.count_ones())
}

// ---------------------------------------------------------------- BCH (127,113) shortened

const BCH_G: u32 =
    (1 << 14) | (1 << 9) | (1 << 8) | (1 << 6) | (1 << 5) | (1 << 4) | (1 << 2) | (1 << 1) | 1;

fn bch_rem(bits: &[u8]) -> u32 {
    let mut r = 0u32;
    for &b in bits {
        r = (r << 1) | (b & 1) as u32;
        if (r >> 14) & 1 == 1 {
            r ^= BCH_G;
        }
    }
    r & 0x3FFF
}

/// k message bits then 14 check bits.
pub fn bch_encode(msg: &[u8]) -> Vec<u8> {
    let mut t: Vec<u8> = msg.iter().map(|b| b & 1).collect();
    t.extend_from_slice(&[0; 14]);
    let r = bch_rem(&t);
    let mut out: Vec<u8> = msg.iter().map(|b| b & 1).collect();
    for i in 0..14 {
        out.push(((r >> (13 - i)) & 1) as u8);
    }
    out
}

// ---------------------------------------------------------------- Hamming 8/4, CRC

pub fn ham84(d: u8) -> u8 {
    let (d1, d2, d3, d4) = (d & 1, (d >> 1) & 1, (d >> 2) & 1, (d >> 3) & 1);
    let b1 = 1 ^ d1 ^ d4 ^ d3;
    let b3 = d2 ^ (1 ^ d1) ^ d4;
    let b5 = d3 ^ d2 ^ (1 ^ d1);
    let b7 = d4 ^ d3 ^ d2;
    b1 | d1 << 1 | b3 << 2 | d2 << 3 | b5 << 4 | d3 << 5 | b7 << 6 | d4 << 7
}

/// Byte to nibble; None with two errors.
pub fn unham84(byte: u8) -> Option<u8> {
    static T: OnceLock<[i8; 256]> = OnceLock::new();
    let t = T.get_or_init(|| {
        let mut t = [-1i8; 256];
        for d in 0..16u8 {
            let c = ham84(d);
            t[c as usize] = d as i8;
            for b in 0..8 {
                t[(c ^ (1 << b)) as usize] = d as i8;
            }
        }
        t
    });
    let v = t[byte as usize];
    (v >= 0).then_some(v as u8)
}

/// CRC x^16 + x^12 + x^5 + 1, bytes LSB first into an MSB-first register.
pub fn crc16(bytes: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &by in bytes {
        for b in 0..8 {
            let bit = ((by >> b) & 1) as u16;
            let fb = ((crc >> 15) & 1) ^ bit;
            crc <<= 1;
            if fb == 1 {
                crc ^= 0x1021;
            }
        }
    }
    crc
}

/// Transmitted position t carries packet bit perm[t].
pub fn interleave() -> &'static Vec<usize> {
    static P: OnceLock<Vec<usize>> = OnceLock::new();
    P.get_or_init(|| {
        let mut v = Vec::with_capacity(PACKET_BITS);
        for r in 0..94 {
            for k in 0..8 {
                let idx = r + 94 * k;
                if idx < PACKET_BITS {
                    v.push(idx);
                }
            }
        }
        v
    })
}

/// The energy dispersal bits of one frame: (line - 1) * line625_bits + (bit - 7).
pub fn prbs_frame(v: Variant) -> &'static Vec<u8> {
    static T: [OnceLock<Vec<u8>>; 2] = [OnceLock::new(), OnceLock::new()];
    T[(v == Variant::D) as usize].get_or_init(|| {
        let per = v.line625_bits();
        let mut s = 0x7FFFu32;
        (0..per * LINES)
            .map(|_| {
                let o = (s ^ (s >> 14)) & 1;
                s = ((s << 1) | o) & 0x7FFF;
                o as u8
            })
            .collect()
    })
}

// ---------------------------------------------------------------- packets

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Packet {
    pub address: u16,
    pub ci: u8,
    pub data: [u8; PACKET_BYTES],
}

impl Default for Packet {
    fn default() -> Self {
        Packet {
            address: 1023,
            ci: 0,
            data: [0; PACKET_BYTES],
        }
    }
}

// ---------------------------------------------------------------- sound

pub const PT_BC1: u8 = 0xC7;
pub const PT_BC2: u8 = 0xF8;
pub const PT_BI1: u8 = 0x00;
pub const PT_BI2: u8 = 0x3F;

const SCALE_CODE: [u32; 9] = [0, 7, 6, 5, 3, 4, 2, 1, 0];

fn coding_range_of(code: u32) -> u32 {
    match code {
        7 => 1,
        6 => 2,
        5 => 3,
        3 => 4,
        _ => 5,
    }
}

fn sf_samples(stereo: bool, fe: usize, bit: usize) -> [usize; 9] {
    let mut idx = [0usize; 9];
    for (k, x) in idx.iter_mut().enumerate() {
        *x = if stereo {
            1 + 6 * k + fe + 2 * bit
        } else {
            (if fe == 1 { 28 } else { 1 }) + 3 * k + bit
        };
    }
    idx
}

fn parity6(s10: u16) -> u16 {
    (((s10 >> 4) & 0x3F).count_ones() & 1) as u16
}

// ---------------------------------------------------------------- service identification

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SiParam {
    pub pi: u8,
    pub field: Vec<u8>,
    pub group: Vec<SiParam>,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SiCommand {
    pub ci: u8,
    pub params: Vec<SiParam>,
}

pub const CI_NETWORK: u8 = 0x10;
pub const CI_TV: u8 = 0x90;
pub const PI_NWO: u8 = 0x10;
pub const PI_NWNAME: u8 = 0x14;
pub const PI_LISTX: u8 = 0x18;
pub const PI_SREF: u8 = 0x40;
pub const PI_PG: u8 = 0x80;
pub const PI_ACCM: u8 = 0x88;
pub const PI_VCONF: u8 = 0x90;
pub const PI_TVSOUND: u8 = 0xA4;
pub const CA_EUROCRYPT: u8 = 0x40;

fn put_len(n: usize, out: &mut Vec<u8>) {
    if n < 255 {
        out.push(n as u8);
    } else {
        out.push(255);
        out.push((n >> 8) as u8);
        out.push(n as u8);
    }
}

fn put_params(ps: &[SiParam], out: &mut Vec<u8>) {
    for p in ps {
        let mut f = p.field.clone();
        if p.pi == PI_PG {
            f.clear();
            put_params(&p.group, &mut f);
        }
        out.push(p.pi);
        put_len(f.len(), out);
        out.extend_from_slice(&f);
    }
}

fn read_li(b: &[u8], i: &mut usize) -> Option<usize> {
    let mut li = *b.get(*i)? as usize;
    *i += 1;
    if li == 255 {
        if *i + 2 > b.len() {
            return None;
        }
        li = (b[*i] as usize) << 8 | b[*i + 1] as usize;
        *i += 2;
    }
    (*i + li <= b.len()).then_some(li)
}

pub fn si_encode_commands(cmds: &[SiCommand]) -> Vec<u8> {
    let mut out = Vec::new();
    for c in cmds {
        let mut body = Vec::new();
        put_params(&c.params, &mut body);
        out.push(c.ci);
        put_len(body.len(), &mut out);
        out.extend_from_slice(&body);
    }
    out
}

pub fn si_parse_commands(b: &[u8]) -> Option<Vec<SiCommand>> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let ci = b[i];
        i += 1;
        let li = read_li(b, &mut i)?;
        let params = get_params(&b[i..i + li], 0)?;
        i += li;
        out.push(SiCommand { ci, params });
    }
    Some(out)
}

/// Reassembles data groups from address-0 packets.
#[derive(Clone, Debug, Default)]
pub struct SiAssembler {
    buf: Vec<u8>,
    want: usize,
    have: usize,
    tg: u8,
    last: usize,
    last_ci: Option<u8>,
    pub groups_ok: u64,
    pub groups_bad: u64,
    pub packets_bad: u64,
    pub golay_packets: u64,
}

/// RDS / EBU Latin text (the ASCII part kept).
pub fn si_text(f: &[u8], from: usize) -> String {
    let mut s = String::new();
    for &c in f.iter().skip(from) {
        if (0x20..0x7F).contains(&c) {
            s.push(c as char);
        } else if c != 0 {
            s.push('?');
        }
    }
    s.trim_end().to_owned()
}

pub fn ca_system_name(ca: u8) -> &'static str {
    if ca == CA_EUROCRYPT {
        "EuroCrypt"
    } else {
        "conditional access"
    }
}

// ---------------------------------------------------------------- line 625

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sdf {
    pub chid: u16,
    pub sdfscr: u8,
    pub mvscg: u8,
    pub cafcnt: u32,
    pub sift: bool,
}

impl Default for Sdf {
    fn default() -> Self {
        Sdf {
            chid: 0,
            sdfscr: 0,
            mvscg: 0xFF,
            cafcnt: 0,
            sift: true,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Rdf {
    pub tdmcid: i32,
    pub fcnt: u32,
    pub udf: bool,
    pub fln1: u32,
    pub lln1: u32,
    pub fln2: u32,
    pub lln2: u32,
    pub fcp: u32,
    pub lcp: u32,
    pub links: bool,
}

fn put_bits(out: &mut Vec<u8>, v: u32, n: usize) {
    for i in 0..n {
        out.push(((v >> i) & 1) as u8);
    }
}

fn get_bits(p: &[u8], at: &mut usize, n: usize) -> u32 {
    let mut v = 0;
    for i in 0..n {
        v |= (*p.get(*at).unwrap_or(&0) as u32 & 1) << i;
        *at += 1;
    }
    v
}

/// First-order IIR (bilinear transform of gain (1 + s/wz) / (1 + s/wp)).
pub fn pre_emphasis(fs: f64) -> crate::util::Iir1 {
    crate::util::Iir1::shelf(PRE_F1, PRE_F2, PRE_A, fs)
}
pub fn de_emphasis(fs: f64) -> crate::util::Iir1 {
    crate::util::Iir1::shelf(PRE_F2, PRE_F1, 1.0 / PRE_A, fs)
}

mod line625_decode;
mod si_assembler;
pub use line625_decode::*;
pub use si_assembler::*;

#[cfg(test)]
mod tests;
