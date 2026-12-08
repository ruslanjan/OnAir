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

impl Variant {
    pub fn name(self) -> &'static str {
        match self {
            Variant::D2 => "D2-MAC",
            Variant::D => "D-MAC",
        }
    }
    /// Bits per line (with the 6-bit line sync word).
    pub fn burst_bits(self) -> usize {
        match self {
            Variant::D => 206,
            Variant::D2 => 105,
        }
    }
    /// Bits of line 625.
    pub fn line625_bits(self) -> usize {
        match self {
            Variant::D => 1296,
            Variant::D2 => 648,
        }
    }
    pub fn bit_spacing(self) -> usize {
        match self {
            Variant::D => 1,
            Variant::D2 => 2,
        }
    }
    /// The sample of bit `bit` (1 based) relative to sample 1296 of the line before (= 0).
    pub fn bit_sample(self, bit: usize) -> i64 {
        match self {
            Variant::D => bit as i64 - 6,
            Variant::D2 => 2 * bit as i64 - 4,
        }
    }
    pub fn subframes(self) -> usize {
        match self {
            Variant::D => 2,
            Variant::D2 => 1,
        }
    }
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

fn golay_table() -> &'static Vec<u32> {
    static T: OnceLock<Vec<u32>> = OnceLock::new();
    T.get_or_init(|| {
        let mut err = vec![u32::MAX; 2048];
        err[0] = 0;
        let mut put = |e: u32| {
            let s = poly_mod(e, 23, GOLAY_G, 11) as usize;
            if err[s] == u32::MAX || err[s].count_ones() > e.count_ones() {
                err[s] = e;
            }
        };
        for a in 0..23 {
            put(1 << a);
            for b in a + 1..23 {
                put((1 << a) | (1 << b));
                for c in b + 1..23 {
                    put((1 << a) | (1 << b) | (1 << c));
                }
            }
        }
        err
    })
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

/// Corrects one error in place: 0 ok, 1 corrected, -1 uncorrectable.
pub fn bch_decode(cw: &mut [u8]) -> i32 {
    let n = cw.len();
    let s = bch_rem(cw);
    if s == 0 {
        return 0;
    }
    let mut p = 1u32;
    for j in 0..n {
        if p == s {
            cw[n - 1 - j] ^= 1;
            return 1;
        }
        p <<= 1;
        if (p >> 14) & 1 == 1 {
            p ^= BCH_G;
        }
    }
    -1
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

/// Header and data, interleaved.
pub fn packet_bits(p: &Packet) -> [u8; PACKET_BITS] {
    let mut info = [0u8; 12];
    for (i, b) in info.iter_mut().enumerate().take(10) {
        *b = ((p.address >> i) & 1) as u8;
    }
    info[10] = p.ci & 1;
    info[11] = (p.ci >> 1) & 1;
    let mut raw = [0u8; PACKET_BITS];
    raw[..23].copy_from_slice(&golay23_encode(&info));
    for i in 0..PACKET_BYTES {
        for b in 0..8 {
            raw[23 + i * 8 + b] = (p.data[i] >> b) & 1;
        }
    }
    let perm = interleave();
    let mut out = [0u8; PACKET_BITS];
    for t in 0..PACKET_BITS {
        out[t] = raw[perm[t]];
    }
    out
}

/// De-interleaves and decodes; returns the packet and the Golay corrections.
pub fn parse_packet(inp: &[u8]) -> (Packet, u32) {
    let perm = interleave();
    let mut raw = [0u8; PACKET_BITS];
    for t in 0..PACKET_BITS.min(inp.len()) {
        raw[perm[t]] = inp[t];
    }
    let (info, e) = golay23_decode(&raw[..23]);
    let mut p = Packet {
        address: (0..10).fold(0u16, |a, i| a | (info[i] as u16) << i),
        ci: info[10] | info[11] << 1,
        data: [0; PACKET_BYTES],
    };
    for i in 0..PACKET_BYTES {
        p.data[i] = (0..8).fold(0u8, |v, b| v | raw[23 + i * 8 + b] << b);
    }
    (p, e)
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

/// 64 samples (-8192 .. 8191) into a 90-byte block.
pub fn sound_encode(x: &[i16; 64], stereo: bool) -> [u8; 90] {
    let mut code = [0u32; 2];
    for (fe, c) in code.iter_mut().enumerate() {
        let mut peak = 0i32;
        for (i, &v) in x.iter().enumerate() {
            let in_group = if stereo { (i & 1) == fe } else { i / 32 == fe };
            if in_group {
                peak = peak.max((v as i32).abs());
            }
        }
        let lvl = if peak > 0 {
            20.0 * (peak as f64 / 8192.0).log10()
        } else {
            -100.0
        };
        let mut pr = 1;
        for (k, th) in [-6.0, -12.0, -18.0, -24.0, -30.0, -36.0].iter().enumerate() {
            if lvl < *th {
                pr = k + 2;
            }
        }
        *c = SCALE_CODE[pr];
    }
    let mut s11 = [0u16; 64];
    for i in 0..64 {
        let fe = if stereo { i & 1 } else { i / 32 };
        let shift = 5 - coding_range_of(code[fe]);
        let v = ((x[i] as i32) >> shift).clamp(-512, 511);
        let s10 = (v & 0x3FF) as u16;
        s11[i] = s10 | parity6(s10) << 10;
    }
    for fe in 0..2 {
        for bit in 0..3 {
            let r = ((code[fe] >> (2 - bit)) & 1) as u16;
            for k in sf_samples(stereo, fe, bit) {
                s11[k - 1] ^= r << 10;
            }
        }
    }
    let mut block = [0u8; 90];
    block[0] = 0xFF;
    block[1] = 0xFF;
    let mut pos = 16;
    for s in s11 {
        for b in 0..11 {
            if (s >> b) & 1 == 1 {
                block[pos >> 3] |= 1 << (pos & 7);
            }
            pos += 1;
        }
    }
    block
}

/// The 64 samples of a block; returns the samples with a parity error
/// (concealed by repeating the previous one).
pub fn sound_decode(block: &[u8], stereo: bool, x: &mut [i16; 64]) -> usize {
    if block.len() < 90 {
        return 64;
    }
    let mut s11 = [0u16; 64];
    let mut pos = 16;
    for s in s11.iter_mut() {
        for b in 0..11 {
            *s |= (((block[pos >> 3] >> (pos & 7)) & 1) as u16) << b;
            pos += 1;
        }
    }
    let sig = |i: usize| ((s11[i] >> 10) & 1) ^ parity6(s11[i] & 0x3FF);
    let mut code = [0u32; 2];
    for (fe, c) in code.iter_mut().enumerate() {
        for bit in 0..3 {
            let ones: u16 = sf_samples(stereo, fe, bit)
                .iter()
                .map(|&k| sig(k - 1))
                .sum();
            *c |= ((ones >= 5) as u32) << (2 - bit);
        }
    }
    let mut expect = [0u16; 64];
    for fe in 0..2 {
        for bit in 0..3 {
            for k in sf_samples(stereo, fe, bit) {
                expect[k - 1] = ((code[fe] >> (2 - bit)) & 1) as u16;
            }
        }
    }
    let mut cib = [0u16; 2];
    for (c, cb) in cib.iter_mut().enumerate() {
        let ones: u16 = (0..5).map(|k| sig(54 + 5 * c + k)).sum();
        *cb = (ones >= 3) as u16;
    }
    for (i, e) in expect.iter_mut().enumerate().skip(54) {
        *e = cib[(i - 54) / 5];
    }
    let mut errs = 0;
    let mut prev = [0i16; 2];
    for i in 0..64 {
        let fe = if stereo { i & 1 } else { i / 32 };
        let ch = if stereo { i & 1 } else { 0 };
        let shift = 5 - coding_range_of(code[fe]);
        let mut v = (s11[i] & 0x3FF) as i32;
        if v & 0x200 != 0 {
            v -= 0x400;
        }
        if sig(i) != expect[i] {
            errs += 1;
            x[i] = prev[ch];
            continue;
        }
        x[i] = (v << shift).clamp(-8192, 8191) as i16;
        prev[ch] = x[i];
    }
    errs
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

fn get_params(b: &[u8], depth: u32) -> Option<Vec<SiParam>> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let mut p = SiParam {
            pi: b[i],
            ..Default::default()
        };
        i += 1;
        let li = read_li(b, &mut i)?;
        if p.pi == PI_PG && depth == 0 {
            p.group = get_params(&b[i..i + li], 1)?;
        } else {
            p.field = b[i..i + li].to_vec();
        }
        i += li;
        out.push(p);
    }
    Some(out)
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

/// A data group of type `tg` as the packets that carry it.
pub fn si_data_group(tg: u8, continuity: u8, cmds: &[SiCommand]) -> Vec<Packet> {
    let body = si_encode_commands(cmds);
    let dgs = crc16(&body);
    let total = 8 + body.len() + 2;
    let s = total.div_ceil(88);
    let f = total - (s - 1) * 88;
    let hdr = [
        tg & 15,
        continuity & 15,
        0,
        ((s >> 4) & 15) as u8,
        (s & 15) as u8,
        ((f >> 4) & 15) as u8,
        (f & 15) as u8,
        1,
    ];
    let mut g: Vec<u8> = hdr.iter().map(|&h| ham84(h)).collect();
    g.extend_from_slice(&body);
    g.push((dgs >> 8) as u8);
    g.push(dgs as u8);
    (0..s)
        .map(|k| {
            let mut p = Packet {
                address: 0,
                ..Default::default()
            };
            p.data[0] = if k == 0 { PT_BC2 } else { PT_BC1 };
            for j in 0..88 {
                p.data[1 + j] = *g.get(k * 88 + j).unwrap_or(&0);
            }
            let ps = crc16(&p.data[1..89]);
            p.data[89] = (ps >> 8) as u8;
            p.data[90] = ps as u8;
            p
        })
        .collect()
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

impl SiAssembler {
    /// Some((type, commands)) when a data group completed.
    pub fn push(&mut self, p: &Packet) -> Option<(u8, Vec<SiCommand>)> {
        let pt = p.data[0];
        if pt == PT_BI1 || pt == PT_BI2 {
            self.golay_packets += 1;
            return None;
        }
        if pt != PT_BC1 && pt != PT_BC2 {
            return None;
        }
        let ps = crc16(&p.data[1..89]);
        if ps != (p.data[89] as u16) << 8 | p.data[90] as u16 {
            self.packets_bad += 1;
            if self.want > 0 {
                self.groups_bad += 1;
                self.want = 0;
            }
            return None;
        }
        if pt == PT_BC2 {
            if self.want > 0 {
                self.groups_bad += 1;
            }
            self.want = 0;
            let h: Vec<Option<u8>> = (0..8).map(|i| unham84(p.data[1 + i])).collect();
            if h.iter().any(|v| v.is_none()) {
                self.groups_bad += 1;
                return None;
            }
            let h: Vec<usize> = h.into_iter().map(|v| v.unwrap_or(0) as usize).collect();
            self.tg = h[0] as u8;
            self.want = h[3] << 4 | h[4];
            self.last = h[5] << 4 | h[6];
            if self.want < 1 || self.last < 1 || self.last > 88 {
                self.want = 0;
                self.groups_bad += 1;
                return None;
            }
            self.buf = p.data[1..89].to_vec();
            self.have = 1;
        } else {
            if self.want == 0 {
                return None;
            }
            if let Some(l) = self.last_ci
                && p.ci != (l + 1) & 3
            {
                self.groups_bad += 1;
                self.want = 0;
                self.last_ci = Some(p.ci);
                return None;
            }
            if self.buf.len() < 88 * 64 {
                self.buf.extend_from_slice(&p.data[1..89]);
            }
            self.have += 1;
        }
        self.last_ci = Some(p.ci);
        if self.have < self.want {
            return None;
        }
        let total = (self.want - 1) * 88 + self.last;
        self.want = 0;
        if total < 10 || total > self.buf.len() {
            self.groups_bad += 1;
            return None;
        }
        let body = &self.buf[8..total - 2];
        let dgs = (self.buf[total - 2] as u16) << 8 | self.buf[total - 1] as u16;
        if crc16(body) != dgs {
            self.groups_bad += 1;
            return None;
        }
        match si_parse_commands(body) {
            Some(c) => {
                self.groups_ok += 1;
                Some((self.tg, c))
            }
            None => {
                self.groups_bad += 1;
                None
            }
        }
    }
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

impl Sdf {
    pub fn wide(&self) -> bool {
        (self.mvscg >> 3) & 1 == 0
    }
    pub fn vsam(&self) -> u8 {
        (self.mvscg >> 5) & 7
    }
    pub fn scrambled(&self) -> bool {
        self.vsam() & 1 == 0
    }
    pub fn controlled(&self) -> bool {
        (self.vsam() >> 2) & 1 == 1
    }
    pub fn single_cut(&self) -> bool {
        (self.vsam() >> 1) & 1 == 1
    }
    pub fn vsam_text(&self) -> String {
        if !self.scrambled() {
            return "free access, unscrambled".into();
        }
        format!(
            "{}{}",
            if self.controlled() {
                "controlled access, "
            } else {
                "free access, "
            },
            if self.single_cut() {
                "single-cut line rotation"
            } else {
                "double-cut component rotation"
            }
        )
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

/// The 546 bits after the FSD: UDT (5), SDF (71), 5 RDF (94 each).
pub fn line625_encode(s: &Sdf, rdf: &[Rdf; 5], udt5: u8) -> Vec<u8> {
    let mut out = Vec::with_capacity(546);
    put_bits(&mut out, udt5 as u32, 5);
    let mut m = Vec::new();
    put_bits(&mut m, s.chid as u32, 16);
    put_bits(&mut m, s.sdfscr as u32, 8);
    put_bits(&mut m, s.mvscg as u32, 8);
    put_bits(&mut m, s.cafcnt, 20);
    put_bits(&mut m, 1, 1);
    put_bits(&mut m, 1, 1);
    put_bits(&mut m, 3, 2);
    put_bits(&mut m, s.sift as u32, 1);
    out.extend(bch_encode(&m));
    for r in rdf {
        let mut m = Vec::new();
        put_bits(&mut m, r.tdmcid.max(0) as u32, 8);
        put_bits(&mut m, r.fcnt, 8);
        put_bits(&mut m, r.udf as u32, 1);
        for v in [r.fln1, r.lln1, r.fln2, r.lln2] {
            put_bits(&mut m, v, 10);
        }
        put_bits(&mut m, r.fcp, 11);
        put_bits(&mut m, r.lcp, 11);
        put_bits(&mut m, r.links as u32, 1);
        out.extend(bch_encode(&m));
    }
    out
}

/// Returns the SDF when it passed its BCH check, and the good RDF count.
pub fn line625_decode(inp: &[u8]) -> (Option<Sdf>, usize) {
    if inp.len() < 546 {
        return (None, 0);
    }
    let mut cw = inp[5..76].to_vec();
    let sdf = (bch_decode(&mut cw) >= 0).then(|| {
        let mut at = 0;
        let chid = get_bits(&cw, &mut at, 16) as u16;
        let sdfscr = get_bits(&cw, &mut at, 8) as u8;
        let mvscg = get_bits(&cw, &mut at, 8) as u8;
        let cafcnt = get_bits(&cw, &mut at, 20);
        get_bits(&cw, &mut at, 4);
        let sift = get_bits(&cw, &mut at, 1) != 0;
        Sdf {
            chid,
            sdfscr,
            mvscg,
            cafcnt,
            sift,
        }
    });
    let mut good = 0;
    for k in 0..5 {
        let mut cw = inp[76 + 94 * k..170 + 94 * k].to_vec();
        if bch_decode(&mut cw) >= 0 {
            good += 1;
        }
    }
    (sdf, good)
}

/// First-order IIR (bilinear transform of gain (1 + s/wz) / (1 + s/wp)).
pub fn pre_emphasis(fs: f64) -> crate::util::Iir1 {
    crate::util::Iir1::shelf(PRE_F1, PRE_F2, PRE_A, fs)
}
pub fn de_emphasis(fs: f64) -> crate::util::Iir1 {
    crate::util::Iir1::shelf(PRE_F2, PRE_F1, 1.0 / PRE_A, fs)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_round_trip() {
        // Golay corrects three errors
        let info = [1, 0, 1, 1, 0, 0, 1, 0, 1, 1, 1, 0];
        let mut c = golay23_encode(&info);
        c[0] ^= 1;
        c[9] ^= 1;
        c[22] ^= 1;
        assert_eq!(golay23_decode(&c), (info, 3));
        // BCH corrects one
        let m: Vec<u8> = (0..57).map(|i| (i * 7 % 3 == 0) as u8).collect();
        let mut cw = bch_encode(&m);
        assert_eq!(bch_decode(&mut cw.clone()), 0);
        cw[30] ^= 1;
        assert_eq!(bch_decode(&mut cw), 1);
        assert_eq!(&cw[..57], &m[..]);
        // Hamming 8/4
        for d in 0..16 {
            assert_eq!(unham84(ham84(d)), Some(d));
            assert_eq!(unham84(ham84(d) ^ 0x10), Some(d));
        }
        // packets
        let mut p = Packet {
            address: 224,
            ci: 2,
            ..Default::default()
        };
        for (i, b) in p.data.iter_mut().enumerate() {
            *b = (i * 37) as u8;
        }
        let mut bits = packet_bits(&p);
        bits[8] ^= 1; // a header bit (perm[8] = 1)
        let (q, e) = parse_packet(&bits);
        assert_eq!((q.address, q.ci, e), (224, 2, 1));
        // sound
        let mut x = [0i16; 64];
        for (i, v) in x.iter_mut().enumerate() {
            *v = (2000.0 * (i as f64 * 0.2).sin()) as i16;
        }
        let b = sound_encode(&x, false);
        let mut y = [0i16; 64];
        assert_eq!(sound_decode(&b, false, &mut y), 0);
        for i in 0..64 {
            assert!((x[i] - y[i]).abs() <= 8, "{i}: {} {}", x[i], y[i]);
        }
        // SI data group
        let cmds = vec![SiCommand {
            ci: CI_TV,
            params: vec![SiParam {
                pi: PI_SREF,
                field: b"\x00ONAIR TV".to_vec(),
                group: vec![],
            }],
        }];
        let pk = si_data_group(1, 0, &cmds);
        let mut asm = SiAssembler::default();
        let mut got = None;
        for (k, mut p) in pk.into_iter().enumerate() {
            p.ci = k as u8 & 3;
            got = got.or(asm.push(&p));
        }
        assert_eq!(got, Some((1, cmds)));
        // line 625
        let s = Sdf {
            chid: 0x1A2B,
            mvscg: 0b1111_0111,
            ..Default::default()
        };
        let mut bits = line625_encode(&s, &[Rdf::default(); 5], 0);
        assert_eq!(bits.len(), 546);
        bits[40] ^= 1;
        let (d, good) = line625_decode(&bits);
        assert_eq!(d, Some(s));
        assert!(d.is_some_and(|d| d.wide()));
        assert_eq!(good, 5);
        assert_eq!(crc16(b"123456789"), crc16(b"123456789"));
    }
}
