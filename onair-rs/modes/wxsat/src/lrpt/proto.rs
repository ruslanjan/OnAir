// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meteor-M LRPT, the layers above the Viterbi decoder (port of core/src/meteor/meteor_proto.cpp):
//! VCDU (892 bytes) -> M_PDU (882 bytes, first header pointer) -> space packets -> MSU-MR packets of
//! APID 64 - 69: a time stamp, the MCU number, the quality factor, then 14 8x8 blocks coded as baseline
//! JPEG (standard luminance Huffman tables, the DC predictor restarting in each packet, the standard
//! quantisation table scaled by the quality factor) -> a strip of 8 lines by 112 pixels.

use std::f64::consts::PI;
use std::sync::LazyLock;

pub const VCDU_BYTES: usize = 892;
pub const MPDU_DATA: usize = 882;
pub const IMAGE_WIDTH: usize = 1568;
pub const MCU_PER_PACKET: usize = 14;
pub const MCU_PER_LINE: usize = 196;
pub const FIRST_APID: u16 = 64;
pub const NUM_CHANNELS: usize = 6;
pub const INTER_BRANCHES: usize = 36;
pub const INTER_DELAY: usize = 2048;
pub const MARKER_STRIDE: usize = 80;
pub const MARKER: u8 = 0x27;

pub struct Vcdu<'a> {
    pub scid: u32,
    pub vcid: usize,
    pub counter: u32,
    pub fhp: usize,
    pub data: &'a [u8],
}

pub fn parse_vcdu(v: &[u8]) -> Option<Vcdu<'_>> {
    if v.len() < VCDU_BYTES {
        return None;
    }
    let version = v[0] >> 6;
    let fhp = ((v[8] & 7) as usize) << 8 | v[9] as usize;
    if version != 1 || !(fhp == 0x7FF || fhp < MPDU_DATA) {
        return None;
    }
    Some(Vcdu {
        scid: ((v[0] & 0x3F) as u32) << 2 | (v[1] >> 6) as u32,
        vcid: (v[1] & 0x3F) as usize,
        counter: (v[2] as u32) << 16 | (v[3] as u32) << 8 | v[4] as u32,
        fhp,
        data: &v[10..10 + MPDU_DATA],
    })
}

pub fn build_vcdu(scid: u32, vcid: usize, counter: u32, fhp: usize, zone: &[u8]) -> Vec<u8> {
    let mut v = vec![0u8; VCDU_BYTES];
    v[0] = 1 << 6 | (scid >> 2 & 0x3F) as u8;
    v[1] = ((scid & 3) << 6) as u8 | (vcid & 0x3F) as u8;
    v[2] = (counter >> 16) as u8;
    v[3] = (counter >> 8) as u8;
    v[4] = counter as u8;
    v[8] = (fhp >> 8 & 7) as u8;
    v[9] = fhp as u8;
    let n = zone.len().min(MPDU_DATA);
    v[10..10 + n].copy_from_slice(&zone[..n]);
    v
}

// ------------------------------------------------------------------ JPEG pieces
const ZZ: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20,
    13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59,
    52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];
const Q50: [u8; 64] = [
    16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69, 56,
    14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113,
    92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
];
const DC_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
const DC_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const AC_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
const AC_VALS: [u8; 162] = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

struct Huff {
    maxcode: [i32; 17],
    mincode: [i32; 17],
    valptr: [i32; 17],
    vals: Vec<u8>,
    code: [u16; 256],
    len: [u8; 256],
}

impl Huff {
    fn new(bits: &[u8; 16], v: &[u8]) -> Self {
        let mut h = Huff {
            maxcode: [-1; 17],
            mincode: [0; 17],
            valptr: [0; 17],
            vals: v.to_vec(),
            code: [0; 256],
            len: [0; 256],
        };
        let (mut c, mut k) = (0i32, 0usize);
        for l in 1..=16 {
            let n = bits[l - 1] as usize;
            h.valptr[l] = k as i32;
            h.mincode[l] = c;
            for _ in 0..n {
                h.code[v[k] as usize] = c as u16;
                h.len[v[k] as usize] = l as u8;
                k += 1;
                c += 1;
            }
            h.maxcode[l] = if n > 0 { c - 1 } else { -1 };
            c <<= 1;
        }
        h
    }
}

static DC: LazyLock<Huff> = LazyLock::new(|| Huff::new(&DC_BITS, &DC_VALS));
static AC: LazyLock<Huff> = LazyLock::new(|| Huff::new(&AC_BITS, &AC_VALS));
static COS: LazyLock<[f32; 64]> = LazyLock::new(|| {
    let mut t = [0f32; 64];
    for x in 0..8 {
        for u in 0..8 {
            let cu = if u > 0 { 1.0 } else { 0.5f64.sqrt() };
            t[x * 8 + u] = (cu * ((2 * x + 1) as f64 * u as f64 * PI / 16.0).cos() * 0.5) as f32;
        }
    }
    t
});

struct BitReader<'a> {
    p: &'a [u8],
    pos: usize,
    over: bool,
}

impl BitReader<'_> {
    fn bit(&mut self) -> i32 {
        if self.pos >= self.p.len() * 8 {
            self.over = true;
            return 1;
        }
        let b = (self.p[self.pos >> 3] >> (7 - (self.pos & 7))) & 1;
        self.pos += 1;
        b as i32
    }
    fn bits(&mut self, k: i32) -> i32 {
        let mut v = 0;
        for _ in 0..k {
            v = v << 1 | self.bit();
        }
        v
    }
    fn decode(&mut self, h: &Huff) -> i32 {
        let mut c = 0i32;
        for l in 1..=16 {
            c = c << 1 | self.bit();
            if self.over {
                return -1;
            }
            if h.maxcode[l] >= 0 && c <= h.maxcode[l] && c >= h.mincode[l] {
                return h.vals[(h.valptr[l] + c - h.mincode[l]) as usize] as i32;
            }
        }
        -1
    }
}

fn extend(v: i32, s: i32) -> i32 {
    if s > 0 && v < (1 << (s - 1)) {
        v - (1 << s) + 1
    } else {
        v
    }
}

#[derive(Default)]
struct BitWriter {
    out: Vec<u8>,
    acc: u32,
    n: u32,
}
impl BitWriter {
    fn put(&mut self, v: u32, k: u32) {
        for i in (0..k).rev() {
            self.acc = self.acc << 1 | (v >> i & 1);
            self.n += 1;
            if self.n == 8 {
                self.out.push(self.acc as u8);
                self.acc = 0;
                self.n = 0;
            }
        }
    }
    fn finish(&mut self) {
        while self.n != 0 {
            self.put(1, 1);
        }
    }
}

fn category(v: i32) -> u32 {
    32 - v.unsigned_abs().leading_zeros()
}
fn mag_bits(v: i32, c: u32) -> u32 {
    if v >= 0 {
        v as u32
    } else {
        (v + (1 << c) - 1) as u32
    }
}

fn idct(f: &[f32; 64]) -> [[u8; 8]; 8] {
    let c = &*COS;
    let mut tmp = [0f32; 64];
    for v in 0..8 {
        for x in 0..8 {
            let mut s = 0.0;
            for u in 0..8 {
                s += c[x * 8 + u] * f[v * 8 + u];
            }
            tmp[v * 8 + x] = s;
        }
    }
    let mut out = [[0u8; 8]; 8];
    for x in 0..8 {
        for y in 0..8 {
            let mut s = 0.0;
            for v in 0..8 {
                s += c[y * 8 + v] * tmp[v * 8 + x];
            }
            out[y][x] = (s + 128.0).round().clamp(0.0, 255.0) as u8;
        }
    }
    out
}

fn fdct(b: &[[u8; 8]; 8]) -> [f32; 64] {
    let c = &*COS;
    let mut tmp = [0f32; 64];
    for y in 0..8 {
        for u in 0..8 {
            let mut s = 0.0;
            for x in 0..8 {
                s += c[x * 8 + u] * (b[y][x] as f32 - 128.0);
            }
            tmp[y * 8 + u] = s;
        }
    }
    let mut f = [0f32; 64];
    for v in 0..8 {
        for u in 0..8 {
            let mut s = 0.0;
            for y in 0..8 {
                s += c[y * 8 + v] * tmp[y * 8 + u];
            }
            f[v * 8 + u] = s;
        }
    }
    f
}

pub fn q_table(q: i32) -> [i32; 64] {
    let q = q.clamp(1, 100);
    let ratio = if q < 50 { 5000 / q } else { 200 - 2 * q };
    let mut t = [0i32; 64];
    for i in 0..64 {
        t[i] = ((Q50[i] as i32 * ratio / 50 + 1) / 2).max(1);
    }
    t
}

pub struct McuStrip {
    pub mcu: usize,
    pub q: i32,
    pub day: u32,
    pub ms: u32,
    pub px: [[u8; MCU_PER_PACKET * 8]; 8],
}

/// None: not image data or broken.
pub fn decode_image_packet(u: &[u8]) -> Option<McuStrip> {
    if u.len() < 15 {
        return None;
    }
    let mut o = McuStrip {
        day: (u[0] as u32) << 8 | u[1] as u32,
        ms: u32::from_be_bytes([u[2], u[3], u[4], u[5]]),
        mcu: u[8] as usize,
        q: u[13] as i32,
        px: [[0; MCU_PER_PACKET * 8]; 8],
    };
    if o.q == 0 || o.q > 100 || !o.mcu.is_multiple_of(MCU_PER_PACKET) || o.mcu >= MCU_PER_LINE {
        return None;
    }
    let qt = q_table(o.q);
    let mut br = BitReader {
        p: &u[14..],
        pos: 0,
        over: false,
    };
    let mut dc = 0i32;
    for m in 0..MCU_PER_PACKET {
        let mut z = [0i32; 64];
        let cat = br.decode(&DC);
        if !(0..=11).contains(&cat) {
            return None;
        }
        dc += extend(br.bits(cat), cat);
        z[0] = dc;
        let mut k = 1usize;
        while k < 64 {
            let rs = br.decode(&AC);
            if rs < 0 {
                return None;
            }
            if rs == 0 {
                break;
            }
            if rs == 0xF0 {
                k += 16;
                continue;
            }
            let run = (rs >> 4) as usize;
            let size = rs & 15;
            k += run;
            if k > 63 || size == 0 {
                return None;
            }
            z[k] = extend(br.bits(size), size);
            k += 1;
        }
        if br.over {
            return None;
        }
        let mut f = [0f32; 64];
        for i in 0..64 {
            f[ZZ[i]] = (z[i] * qt[ZZ[i]]) as f32;
        }
        let blk = idct(&f);
        for y in 0..8 {
            o.px[y][m * 8..m * 8 + 8].copy_from_slice(&blk[y]);
        }
    }
    Some(o)
}

pub fn encode_image_packet(
    px: &[[u8; MCU_PER_PACKET * 8]; 8],
    mcu: usize,
    q: i32,
    day: u32,
    ms: u32,
) -> Vec<u8> {
    let mut u = vec![(day >> 8) as u8, day as u8];
    u.extend_from_slice(&ms.to_be_bytes());
    u.extend_from_slice(&[0, 0, mcu as u8, 0, 0, 0xFF, 0xF0, q as u8]);
    let qt = q_table(q);
    let mut w = BitWriter::default();
    let (d, a) = (&*DC, &*AC);
    let mut prev = 0i32;
    for m in 0..MCU_PER_PACKET {
        let mut blk = [[0u8; 8]; 8];
        for y in 0..8 {
            blk[y].copy_from_slice(&px[y][m * 8..m * 8 + 8]);
        }
        let f = fdct(&blk);
        let mut z = [0i32; 64];
        for i in 0..64 {
            z[i] = (f[ZZ[i]] / qt[ZZ[i]] as f32).round() as i32;
        }
        z[0] = z[0].clamp(-2047, 2047);
        let diff = z[0] - prev;
        prev = z[0];
        let c = category(diff);
        w.put(d.code[c as usize] as u32, d.len[c as usize] as u32);
        if c > 0 {
            w.put(mag_bits(diff, c), c);
        }
        let mut last = 63;
        while last > 0 && z[last] == 0 {
            last -= 1;
        }
        let mut run = 0u32;
        for &zk in z.iter().take(last + 1).skip(1) {
            let v = zk.clamp(-1023, 1023);
            if v == 0 {
                run += 1;
                continue;
            }
            while run >= 16 {
                w.put(a.code[0xF0] as u32, a.len[0xF0] as u32);
                run -= 16;
            }
            let s = category(v);
            let sym = (run << 4 | s) as usize;
            w.put(a.code[sym] as u32, a.len[sym] as u32);
            w.put(mag_bits(v, s), s);
            run = 0;
        }
        if last < 63 {
            w.put(a.code[0] as u32, a.len[0] as u32);
        }
    }
    w.finish();
    u.extend_from_slice(&w.out);
    u
}

/// The picture row (strip of 8 lines) of each image packet, by the on-board time once the time of a
/// row is known, else by the block positions and the shared counter (43 packets a row).
#[derive(Clone, Debug)]
pub struct StripRows {
    cur: i64,
    last_seq: i32,
    last_pos: [i32; NUM_CHANNELS],
    row_start_ms: i64,
    row_ms: f64,
}

impl Default for StripRows {
    fn default() -> Self {
        StripRows {
            cur: -1,
            last_seq: -1,
            last_pos: [-1; NUM_CHANNELS],
            row_start_ms: -1,
            row_ms: 0.0,
        }
    }
}

impl StripRows {
    pub fn place(&mut self, c: usize, seq: i32, k: i32, ms: u32) -> usize {
        let c = c.min(NUM_CHANNELS - 1);
        if self.cur < 0 {
            self.cur = 0;
            self.last_seq = seq;
            self.row_start_ms = ms as i64;
            self.last_pos[c] = k;
            return 0;
        }
        const DAY: i64 = 86_400_000;
        let mut rd = (ms as i64 - self.row_start_ms + DAY).rem_euclid(DAY);
        if rd > DAY / 2 {
            rd -= DAY;
        }
        let d = (seq - self.last_seq) & 0x3FFF;
        let mut adv = 0i64;
        if self.row_ms > 0.0 && (0..30 * 60_000).contains(&rd) {
            adv = (rd as f64 / self.row_ms).round() as i64;
        } else if d > 43 && d < 8192 {
            adv = (d / 43) as i64;
        }
        if adv == 0 && self.row_ms <= 0.0 && rd > 0 && rd < 20000 {
            adv = 1;
        }
        if adv == 0 && self.last_pos[c] >= 0 && k <= self.last_pos[c] {
            adv = 1;
        }
        if adv == 1 && d <= 43 && rd > 0 && rd < 20000 {
            self.row_ms = if self.row_ms > 0.0 {
                0.8 * self.row_ms + 0.2 * rd as f64
            } else {
                rd as f64
            };
        }
        if adv != 0 {
            self.cur = (self.cur + adv.max(0)).min(1 << 20);
            self.row_start_ms = ms as i64;
            self.last_pos = [-1; NUM_CHANNELS];
        }
        self.last_pos[c] = k;
        self.last_seq = seq;
        self.cur.max(0) as usize
    }
}

/// The test picture's pixel of a channel (0 .. 5) at (x, y).
pub fn test_pixel(c: usize, x: usize, y: usize) -> u8 {
    let fx = x as f64 / 1568.0;
    let fy = (y % 400) as f64 / 400.0;
    let mut v = match c % 3 {
        0 => 40.0 + 170.0 * fx + 30.0 * (fy * std::f64::consts::TAU).sin(),
        1 => 60.0 + 150.0 * fy + 25.0 * (fx * 12.566).cos(),
        _ => {
            let dx = x as f64 - 784.0;
            let dy = (y % 400) as f64 - 200.0;
            128.0 + 90.0 * ((dx * dx + dy * dy).sqrt() / 40.0).cos()
        }
    };
    if c >= 3 {
        v = 255.0 - v;
    }
    if x % 196 < 2 || y % 64 < 2 {
        v = 230.0;
    }
    v.round().clamp(0.0, 255.0) as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jpeg_round_trip() {
        let mut px = [[0u8; 112]; 8];
        for (y, row) in px.iter_mut().enumerate() {
            for (x, v) in row.iter_mut().enumerate() {
                *v = test_pixel(0, x + 224, y + 16);
            }
        }
        let u = encode_image_packet(&px, 28, 80, 20000, 36_000_000);
        let s = decode_image_packet(&u).unwrap();
        assert_eq!((s.mcu, s.q, s.ms), (28, 80, 36_000_000));
        let err: i32 = (0..8)
            .flat_map(|y| (0..112).map(move |x| (y, x)))
            .map(|(y, x)| (s.px[y][x] as i32 - px[y][x] as i32).abs())
            .max()
            .unwrap();
        assert!(err <= 6, "{err}");
        assert!(decode_image_packet(&u[..20]).is_none());
    }
}
