// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-C constellations (EN 300 429 sections 7 to 9), port of `core/src/dvbc/dvbc_map.cpp`: the quadrant rule,
//! the differential coding of the two most significant bits, the byte to symbol mapping and the root raised cosine.

use onair_core::Complex32;
use std::sync::OnceLock;

/// QAM index 0..4: 16, 32, 64, 128, 256-QAM.
pub const NUM_QAM: usize = 5;

pub fn qam_bits(q: usize) -> usize {
    4 + q
}

pub fn qam_name(q: usize) -> &'static str {
    ["16-QAM", "32-QAM", "64-QAM", "128-QAM", "256-QAM"]
        .get(q)
        .copied()
        .unwrap_or("QAM ?")
}

/// Transport stream bit rate of a channel.
pub fn net_bitrate(q: usize, symbol_rate: f64) -> f64 {
    symbol_rate * qam_bits(q) as f64 * 188.0 / 204.0
}

/// Quadrant number (0..3, turning by 90 degrees each) of the two MSBs I Q: 00 -> 0, 10 -> 1, 11 -> 2, 01 -> 3.
pub fn quad_of(iq: usize) -> usize {
    [0, 3, 1, 2][iq & 3]
}
pub fn iq_of(quad: usize) -> usize {
    [0, 2, 3, 1][quad & 3]
}

/// One constellation, unit mean energy; the symbol value is the m-tuple, its two MSBs the quadrant.
pub struct Constellation {
    pub q: usize,
    pub order: usize,
    pub bits: usize,
    /// The grid step: points at odd multiples of `unit`.
    pub unit: f32,
    /// Decision grid cells per axis.
    pub cells: usize,
    pub pts: Vec<Complex32>,
    /// cells x cells: the nearest symbol of each grid cell.
    pub lut: Vec<u16>,
}

impl Constellation {
    #[inline]
    pub fn cell_of(&self, z: Complex32) -> usize {
        let k = 1.0 / (2.0 * self.unit);
        let c = self.cells as i32;
        let f = |v: f32| -> usize {
            let v = if v.is_finite() { v * k } else { 0.0 };
            let i = (v.clamp(-64.0, 64.0) + 64.0) as i32 - 64 + c / 2;
            i.clamp(0, c - 1) as usize
        };
        f(z.im) * self.cells + f(z.re)
    }
    /// The nearest symbol value.
    #[inline]
    pub fn decide(&self, z: Complex32) -> usize {
        self.lut[self.cell_of(z)] as usize
    }
}

fn square_lsb(ix: i32, iy: i32, half: i32) -> i32 {
    let gi = ix ^ (ix >> 1);
    let gq = iy ^ (iy >> 1);
    let mut v = 0;
    for j in 0..half {
        v |= ((gi >> j) & 1) << (2 * j) | ((gq >> j) & 1) << (2 * j + 1);
    }
    v
}

// 32-QAM quadrant 1 (figure 7): coordinates 1, 3, 5 without the corner (5, 5); [y][x]
const K32: [[i32; 3]; 3] = [[0, 1, 3], [4, 5, 7], [6, 2, -1]];

fn build(q: usize) -> Constellation {
    let order = 16usize << q;
    let bits = qam_bits(q);
    let lsb_bits = bits - 2;
    let mut q1: Vec<((i32, i32), i32)> = Vec::new();
    let cells;
    if q == 0 || q == 2 || q == 4 {
        let n = 1i32 << (lsb_bits / 2);
        for y in 0..n {
            for x in 0..n {
                q1.push((
                    (2 * x + 1, 2 * y + 1),
                    square_lsb(x, y, lsb_bits as i32 / 2),
                ));
            }
        }
        cells = 2 * n as usize;
    } else if q == 1 {
        for (y, row) in K32.iter().enumerate() {
            for (x, &v) in row.iter().enumerate() {
                if v >= 0 {
                    q1.push(((2 * x as i32 + 1, 2 * y as i32 + 1), v));
                }
            }
        }
        cells = 6;
    } else {
        // 128-QAM: 36 positions without the 2 x 2 corner; the inner 4 x 4 square as 64-QAM, the two strips outside it
        // with LSB 4 set, the strip on the right mirrored onto the strip on top
        for y in 0..6i32 {
            for x in 0..6i32 {
                if x >= 4 && y >= 4 {
                    continue;
                }
                let v = if x < 4 && y < 4 {
                    square_lsb(x, y, 2)
                } else if x >= 4 {
                    16 | square_lsb(x - 4, y, 1) | ((y >> 1) & 1) << 3 | (((y >> 1) ^ y) & 1) << 1
                } else {
                    16 | 4
                        | square_lsb(y - 4, x, 1)
                        | ((x >> 1) & 1) << 3
                        | (((x >> 1) ^ x) & 1) << 1
                };
                q1.push(((2 * x + 1, 2 * y + 1), v));
            }
        }
        cells = 12;
    }
    // the quadrant must be a bijection onto 0..2^lsb: repair duplicates deterministically
    {
        let mut used = vec![0u8; 1 << lsb_bits];
        let mut dup = Vec::new();
        for (i, p) in q1.iter_mut().enumerate() {
            p.1 &= (1 << lsb_bits) - 1;
            if used[p.1 as usize] > 0 {
                dup.push(i);
            }
            used[p.1 as usize] = 1;
        }
        let mut free = 0usize;
        for i in dup {
            while used[free] != 0 {
                free += 1;
            }
            q1[i].1 = free as i32;
            used[free] = 1;
        }
    }
    let mut pts = vec![Complex32::new(0.0, 0.0); order];
    let mut e2 = 0.0f64;
    for quad in 0..4 {
        for &((x0, y0), v) in &q1 {
            let (mut x, mut y) = (x0, y0);
            for _ in 0..quad {
                let t = x;
                x = -y;
                y = t;
            }
            let sym = (iq_of(quad) << lsb_bits) | v as usize;
            pts[sym] = Complex32::new(x as f32, y as f32);
            e2 += (x * x + y * y) as f64;
        }
    }
    e2 /= order as f64;
    let s = (1.0 / e2.sqrt()) as f32;
    for p in pts.iter_mut() {
        *p *= s;
    }
    let mut lut = vec![0u16; cells * cells];
    for iy in 0..cells {
        for ix in 0..cells {
            let z = Complex32::new(
                (2.0 * (ix as f32 - (cells / 2) as f32) + 1.0) * s,
                (2.0 * (iy as f32 - (cells / 2) as f32) + 1.0) * s,
            );
            let mut best = 0;
            let mut bd = f32::MAX;
            for (k, p) in pts.iter().enumerate() {
                let d = (z - p).norm_sqr();
                if d < bd {
                    bd = d;
                    best = k;
                }
            }
            lut[iy * cells + ix] = best as u16;
        }
    }
    Constellation {
        q,
        order,
        bits,
        unit: s,
        cells,
        pts,
        lut,
    }
}

/// The constellation of QAM index `q` (0..4), built once.
pub fn constellation(q: usize) -> &'static Constellation {
    static ALL: OnceLock<Vec<Constellation>> = OnceLock::new();
    &ALL.get_or_init(|| (0..NUM_QAM).map(build).collect())[q.min(NUM_QAM - 1)]
}

/// Transmit mapping: bytes to symbols, MSB first, with the differential coding of section 8.
pub struct Mapper {
    c: &'static Constellation,
    acc: u32,
    nacc: usize,
    prev_quad: usize,
}

impl Mapper {
    pub fn new(q: usize) -> Self {
        Mapper {
            c: constellation(q),
            acc: 0,
            nacc: 0,
            prev_quad: 0,
        }
    }
    pub fn push(&mut self, bytes: &[u8], out: &mut Vec<Complex32>) {
        let m = self.c.bits;
        let lsb = m - 2;
        for &b in bytes {
            self.acc = (self.acc << 8) | b as u32;
            self.nacc += 8;
            while self.nacc >= m {
                let v = ((self.acc >> (self.nacc - m)) & ((1 << m) - 1)) as usize;
                self.nacc -= m;
                // AB 00: same quadrant, 10: +90, 11: +180, 01: +270
                self.prev_quad = (self.prev_quad + quad_of(v >> lsb)) & 3;
                out.push(self.c.pts[(iq_of(self.prev_quad) << lsb) | (v & ((1 << lsb) - 1))]);
            }
            self.acc &= 0xFFFF;
        }
    }
}

/// Receive: a decided symbol value to its m bits (one bit per byte, MSB first), undoing the differential coding.
#[derive(Clone, Default)]
pub struct Demapper {
    m: usize,
    prev_quad: usize,
}

impl Demapper {
    pub fn new(q: usize) -> Self {
        Demapper {
            m: qam_bits(q),
            prev_quad: 0,
        }
    }
    pub fn push(&mut self, sym: usize, bits: &mut Vec<u8>) {
        let m = self.m.max(2);
        let quad = quad_of(sym >> (m - 2));
        let d = (quad + 4 - self.prev_quad) & 3;
        self.prev_quad = quad;
        let v = (iq_of(d) << (m - 2)) | (sym & ((1 << (m - 2)) - 1));
        for b in (0..m).rev() {
            bits.push(((v >> b) & 1) as u8);
        }
    }
}

/// Root raised cosine pulse, t in symbols.
pub fn rrc(t: f64, b: f64) -> f64 {
    use std::f64::consts::PI;
    if t.abs() < 1e-9 {
        return 1.0 - b + 4.0 * b / PI;
    }
    if (t.abs() - 1.0 / (4.0 * b)).abs() < 1e-9 {
        return b / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * b)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * b)).cos());
    }
    ((PI * t * (1.0 - b)).sin() + 4.0 * b * t * (PI * t * (1.0 + b)).cos())
        / (PI * t * (1.0 - 16.0 * b * b * t * t))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constellations_are_bijective_and_quarter_turn_safe() {
        for q in 0..NUM_QAM {
            let c = constellation(q);
            let e: f32 = c.pts.iter().map(|p| p.norm_sqr()).sum::<f32>() / c.order as f32;
            assert!((e - 1.0).abs() < 1e-4);
            for (s, p) in c.pts.iter().enumerate() {
                assert_eq!(c.decide(*p), s, "q {q} sym {s}");
                // a quarter turn keeps the LSBs
                let r = c.decide(*p * Complex32::new(0.0, 1.0));
                let lsb = (1 << (c.bits - 2)) - 1;
                assert_eq!(r & lsb, s & lsb);
            }
        }
    }

    #[test]
    fn map_demap_roundtrip_with_rotation() {
        for q in 0..NUM_QAM {
            let bytes: Vec<u8> = (0..255u32).map(|i| (i * 37 + 11) as u8).collect();
            let mut m = Mapper::new(q);
            let mut s = Vec::new();
            m.push(&bytes, &mut s);
            let c = constellation(q);
            for rot in 0..4 {
                let r = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)][rot];
                let mut d = Demapper::new(q);
                let mut bits = Vec::new();
                for z in &s {
                    d.push(c.decide(*z * Complex32::new(r.0, r.1)), &mut bits);
                }
                // after the first symbol the bits are the same whatever the rotation
                let m = qam_bits(q);
                let mut want = Vec::new();
                for b in &bytes {
                    for k in (0..8).rev() {
                        want.push((b >> k) & 1);
                    }
                }
                assert_eq!(bits[m..want.len() / m * m], want[m..want.len() / m * m]);
            }
        }
    }
}
