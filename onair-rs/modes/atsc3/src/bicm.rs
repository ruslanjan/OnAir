// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC 3.0 bit-interleaved coding and modulation of one PLP (A/322 section 6): outer code (BCH, CRC or none), LDPC,
//! parity interleaver, group-wise and block bit interleavers and the constellation (QPSK, 16 to 256 point 2D
//! non-uniform, 1024 and 4096 point 1D non-uniform). After `core/src/atsc3/atsc3_bicm.cpp`.

use crate::bch::Bch;
use crate::ldpc::{Ldpc, LdpcWork, ldpc_code};
use crate::tables::data::*;
use crate::util::{C32, c32, l1_crc32};
use std::sync::{Arc, Mutex, OnceLock};

/// Soft bits are limited to this (a few confidently wrong values must not dominate the min-sum decoder).
const LLR_LIMIT: f32 = 20.0;

/// The configuration of one PLP's FEC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BicmConfig {
    /// 16200 or 64800.
    pub n_inner: usize,
    /// Code rate rate15 / 15, 2..=13.
    pub rate15: usize,
    /// 2 = QPSK, 4, 6, 8 (2D NUC), 10, 12 (1D NUC, 64800 only).
    pub bits_per_cell: usize,
    /// 0 BCH, 1 CRC, 2 none.
    pub outer: u8,
}

const TYPES64: [&[u8; 12]; 6] = [
    b"AAAAAAAAAAAA",
    b"AAABAABBAAAA",
    b"AAAAABABBAAB",
    b"AAABBBBABBAB",
    b"AAABABABBBAA",
    b"AAAAABAAAAAA",
];
const TYPES16: [&[u8; 12]; 4] = [
    b"AAAABBABAAAA",
    b"AAAABBABABAB",
    b"AAAABBABAAAA",
    b"AAAABAAAABAA",
];

fn gray_inverse(g: u32) -> u32 {
    let mut v = g;
    let mut s = g >> 1;
    while s != 0 {
        v ^= s;
        s >>= 1;
    }
    v
}

/// Position vector of the non-uniform constellation (first quadrant re, im pairs, or one dimension).
pub fn nuc_vectors(eta: usize, rate15: usize) -> Option<&'static [f32]> {
    if !(2..=13).contains(&rate15) {
        return None;
    }
    let r = rate15 - 2;
    Some(match eta {
        4 => &D_N16[r * 8..r * 8 + 8],
        6 => &D_N64[r * 32..r * 32 + 32],
        8 => &D_N256[r * 128..r * 128 + 128],
        10 => &D_N1024[r * 16..r * 16 + 16],
        12 => &D_N4096[r * 32..r * 32 + 32],
        _ => return None,
    })
}

/// The points of a 2D constellation from its first quadrant: w, -conj(w), conj(w), -w.
pub fn quadrant_points(w: &[f32]) -> Vec<C32> {
    let b = w.len() / 2;
    let mut x = vec![c32(0.0, 0.0); 4 * b];
    for i in 0..b {
        let v = c32(w[2 * i], w[2 * i + 1]);
        x[i] = v;
        x[b + i] = -v.conj();
        x[2 * b + i] = v.conj();
        x[3 * b + i] = -v;
    }
    x
}

pub fn qpsk_points() -> Vec<C32> {
    let s = std::f32::consts::FRAC_1_SQRT_2;
    vec![c32(s, s), c32(-s, s), c32(s, -s), c32(-s, -s)]
}

fn build_points(eta: usize, rate15: usize) -> Vec<C32> {
    if eta == 2 {
        return qpsk_points();
    }
    let Some(v) = nuc_vectors(eta, rate15) else {
        return Vec::new();
    };
    if eta <= 8 {
        return quadrant_points(v);
    }
    // 1D: the real part from the odd label bits, the imaginary part from the even ones; sign first, then Gray
    let half = eta / 2;
    let p = 1usize << (half - 1);
    let dim = |bits: &[u32]| -> f32 {
        let mut g = 0u32;
        for &b in &bits[1..half] {
            g = (g << 1) | b;
        }
        let i = p - 1 - gray_inverse(g) as usize;
        if bits[0] != 0 { -v[i] } else { v[i] }
    };
    let m = 1usize << eta;
    (0..m)
        .map(|label| {
            let y: Vec<u32> = (0..eta)
                .map(|k| ((label >> (eta - 1 - k)) & 1) as u32)
                .collect();
            let re: Vec<u32> = (0..half).map(|i| y[2 * i + 1]).collect();
            let im: Vec<u32> = (0..half).map(|i| y[2 * i]).collect();
            c32(dim(&re), dim(&im))
        })
        .collect()
}

/// Block interleaver type (0 = A, 1 = B) of A/322 Tables 6.8 / 6.9.
pub fn block_interleaver_type(n: usize, eta: usize, rate15: usize) -> Option<u8> {
    if !(2..=13).contains(&rate15) || eta < 2 || eta % 2 == 1 {
        return None;
    }
    let mi = eta / 2 - 1;
    let row = if n == 64800 {
        TYPES64.get(mi)?
    } else {
        TYPES16.get(mi)?
    };
    Some(if row[rate15 - 2] == b'A' { 0 } else { 1 })
}

/// Block interleaver of A/322 6.2.3: output index j -> input index.
pub fn block_interleaver_map(n: usize, eta: usize, ty: u8) -> Vec<usize> {
    let mi = eta / 2 - 1;
    let mut m = vec![0usize; n];
    if ty == 0 {
        const NR1_64: [usize; 6] = [32400, 16200, 10800, 7920, 6480, 5400];
        const NR2_64: [usize; 6] = [0, 0, 0, 180, 0, 0];
        const NR1_16: [usize; 4] = [7920, 3960, 2520, 1800];
        const NR2_16: [usize; 4] = [180, 90, 180, 225];
        let (nr1, nr2) = if n == 64800 {
            (NR1_64[mi], NR2_64[mi])
        } else {
            (NR1_16[mi], NR2_16[mi])
        };
        for (j, v) in m.iter_mut().enumerate() {
            let (r, c) = (j / eta, j % eta);
            *v = if r < nr1 {
                c * nr1 + r
            } else {
                eta * nr1 + c * nr2 + (r - nr1)
            };
        }
    } else {
        const P1_64: [usize; 6] = [64800, 64800, 64800, 63360, 64800, 64800];
        const P1_16: [usize; 4] = [15840, 15840, 15120, 14400];
        let part1 = if n == 64800 { P1_64[mi] } else { P1_16[mi] };
        for (j, v) in m.iter_mut().enumerate() {
            *v = if j < part1 {
                let set = j / (eta * 360);
                let within = j % (eta * 360);
                set * eta * 360 + (within % eta) * 360 + within / eta
            } else {
                j
            };
        }
    }
    m
}

/// Group-wise bit interleaver permutation of A/322 Annex B.
pub fn group_permutation(n: usize, eta: usize, rate15: usize) -> Option<&'static [u16]> {
    let e = D_PERM_INDEX
        .iter()
        .find(|e| e.0 as usize == n && e.1 as usize == eta && e.2 as usize == rate15)?;
    D_PERM.get(e.3 as usize..e.3 as usize + n / 360)
}

/// The FEC of one PLP.
pub struct Bicm {
    cfg: BicmConfig,
    ldpc: Arc<Ldpc>,
    bch: Option<Arc<Bch>>,
    k_payload: usize,
    k_ldpc: usize,
    points: Vec<C32>,
    /// Position j of the interleaved FEC frame comes from bit perm[j] of the LDPC code word.
    perm: Vec<u32>,
    /// Levels of the two dimensions (1D constellations).
    lev_re: Vec<f32>,
    lev_im: Vec<f32>,
}

/// The BCH code (t = 12) of a frame size, built once.
pub fn bch_code(short: bool) -> Option<Arc<Bch>> {
    static S: OnceLock<Option<Arc<Bch>>> = OnceLock::new();
    static L: OnceLock<Option<Arc<Bch>>> = OnceLock::new();
    if short {
        S.get_or_init(|| Bch::new(true, 12).map(Arc::new)).clone()
    } else {
        L.get_or_init(|| Bch::new(false, 12).map(Arc::new)).clone()
    }
}

impl Bicm {
    pub fn new(c: BicmConfig) -> Option<Bicm> {
        let (n, eta) = (c.n_inner, c.bits_per_cell);
        if (n != 16200 && n != 64800) || !(2..=12).contains(&eta) || eta % 2 == 1 {
            return None;
        }
        if n == 16200 && eta > 8 {
            return None;
        }
        let ldpc = ldpc_code(n, c.rate15)?;
        let k_ldpc = ldpc.k;
        let mouter = match c.outer {
            0 => {
                if n == 64800 {
                    192
                } else {
                    168
                }
            }
            1 => 32,
            _ => 0,
        };
        let bch = if c.outer == 0 {
            Some(bch_code(n == 16200)?)
        } else {
            None
        };
        let points = build_points(eta, c.rate15);
        if points.is_empty() {
            return None;
        }
        let ty = block_interleaver_type(n, eta, c.rate15)?;
        let pi = group_permutation(n, eta, c.rate15)?;
        // parity interleaver of Type B codes: u(K + 360 t + s) = lambda(K + Q s + t)
        let mut m1: Vec<usize> = (0..n).collect();
        let q = ldpc.type_b_q();
        if q > 0 {
            for s in 0..360 {
                for t in 0..q {
                    m1[k_ldpc + 360 * t + s] = k_ldpc + q * s + t;
                }
            }
        }
        let m3 = block_interleaver_map(n, eta, ty);
        let mut perm = vec![0u32; n];
        for j in 0..n {
            let v = m3[j];
            let u = *pi.get(v / 360)? as usize * 360 + v % 360;
            perm[j] = *m1.get(u)? as u32;
        }
        let mut lev_re = Vec::new();
        let mut lev_im = Vec::new();
        if eta > 8 {
            let half = eta / 2;
            for hl in 0..1usize << half {
                let (mut lr, mut li) = (0usize, 0usize);
                for i in 0..half {
                    let b = (hl >> (half - 1 - i)) & 1;
                    lr |= b << (eta - 1 - (2 * i + 1));
                    li |= b << (eta - 1 - 2 * i);
                }
                lev_re.push(points[lr].re);
                lev_im.push(points[li].im);
            }
        }
        Some(Bicm {
            cfg: c,
            ldpc,
            bch,
            k_payload: k_ldpc - mouter,
            k_ldpc,
            points,
            perm,
            lev_re,
            lev_im,
        })
    }

    pub fn config(&self) -> &BicmConfig {
        &self.cfg
    }
    /// Baseband packet bits per FEC frame.
    pub fn k_payload(&self) -> usize {
        self.k_payload
    }
    pub fn cells(&self) -> usize {
        self.cfg.n_inner / self.cfg.bits_per_cell
    }
    pub fn constellation(&self) -> &[C32] {
        &self.points
    }

    /// `payload` (k_payload bits, one per byte) to cells.
    pub fn encode(&self, payload: &[u8]) -> Vec<C32> {
        if payload.len() != self.k_payload {
            return Vec::new();
        }
        let mut bits = payload.to_vec();
        match self.cfg.outer {
            0 => {
                bits.resize(self.k_ldpc, 0);
                if let Some(b) = &self.bch {
                    b.encode(&mut bits, self.k_payload);
                }
            }
            1 => {
                let crc = l1_crc32(&bits);
                for i in (0..32).rev() {
                    bits.push(((crc >> i) & 1) as u8);
                }
            }
            _ => {}
        }
        self.ldpc.encode(&mut bits);
        let eta = self.cfg.bits_per_cell;
        (0..self.cells())
            .map(|s| {
                let mut label = 0usize;
                for k in 0..eta {
                    label = (label << 1) | bits[self.perm[s * eta + k] as usize] as usize;
                }
                self.points[label]
            })
            .collect()
    }

    /// Soft bits of the code word (> 0: bit 0). `w`: per cell channel state (|h|^2 against its mean), or empty.
    pub fn llrs(&self, cells: &[C32], noise_var: f32, w: &[f32], llr: &mut Vec<f32>) {
        let eta = self.cfg.bits_per_cell;
        let nc = self.cells().min(cells.len());
        let nv = noise_var.max(1e-5);
        let inv = 1.0 / nv;
        llr.clear();
        llr.resize(self.cfg.n_inner, 0.0);
        let m = 1usize << eta;
        let mut d = vec![0f32; m.min(256)];
        for s in 0..nc {
            let mut c = cells[s];
            if !(c.re.is_finite() && c.im.is_finite()) {
                c = c32(0.0, 0.0);
            }
            let g = w.get(s).copied().unwrap_or(1.0) * inv;
            if eta <= 8 {
                for (di, p) in d.iter_mut().zip(&self.points) {
                    *di = (c - p).norm_sqr();
                }
                for k in 0..eta {
                    let blk = m >> (k + 1);
                    let (mut m0, mut m1) = (f32::MAX, f32::MAX);
                    let mut base = 0;
                    while base < m {
                        for i in 0..blk {
                            m0 = m0.min(d[base + i]);
                            m1 = m1.min(d[base + blk + i]);
                        }
                        base += 2 * blk;
                    }
                    llr[self.perm[s * eta + k] as usize] = (m1 - m0) * g;
                }
            } else {
                let half = eta / 2;
                for dim in 0..2 {
                    let z = if dim == 0 { c.re } else { c.im };
                    let lv = if dim == 0 { &self.lev_re } else { &self.lev_im };
                    let mut b0 = [f32::MAX; 6];
                    let mut b1 = [f32::MAX; 6];
                    for (hl, &l) in lv.iter().enumerate() {
                        let dd = (z - l) * (z - l);
                        for i in 0..half {
                            if (hl >> (half - 1 - i)) & 1 != 0 {
                                b1[i] = b1[i].min(dd);
                            } else {
                                b0[i] = b0[i].min(dd);
                            }
                        }
                    }
                    for i in 0..half {
                        let k = 2 * i + if dim == 0 { 1 } else { 0 };
                        llr[self.perm[s * eta + k] as usize] = (b1[i] - b0[i]) * g;
                    }
                }
            }
        }
        for v in llr.iter_mut() {
            *v = if v.is_finite() {
                v.clamp(-LLR_LIMIT, LLR_LIMIT)
            } else {
                0.0
            };
        }
    }

    /// The outer code on a decoded word: the payload bits, or None when BCH / CRC refuse it.
    fn finish(&self, hard: &[u8]) -> Option<Vec<u8>> {
        let mut bits = hard[..self.k_ldpc].to_vec();
        match self.cfg.outer {
            0 => {
                if self.bch.as_ref()?.decode(&mut bits) < 0 {
                    return None;
                }
            }
            1 => {
                let want = l1_crc32(&bits[..self.k_payload]);
                let got = bits[self.k_payload..]
                    .iter()
                    .fold(0u32, |a, &b| (a << 1) | b as u32);
                if want != got {
                    return None;
                }
            }
            _ => {}
        }
        bits.truncate(self.k_payload);
        Some(bits)
    }

    /// One FEC block of cells to its payload bits (None when LDPC does not converge or the outer code refuses).
    pub fn decode(&self, cells: &[C32], noise_var: f32, w: &[f32]) -> Option<Vec<u8>> {
        WORK.with(|wk| {
            let mut wk = wk.borrow_mut();
            let (llr, hard, lw) = &mut *wk;
            self.llrs(cells, noise_var, w, llr);
            self.ldpc.decode(llr, 50, 0.8, hard, lw)?;
            self.finish(hard)
        })
    }
}

thread_local! {
    static WORK: std::cell::RefCell<(Vec<f32>, Vec<u8>, LdpcWork)> =
        std::cell::RefCell::new((Vec::new(), Vec::new(), LdpcWork::default()));
}

/// The BICM of a configuration, built once (None when it does not exist).
pub fn bicm_for(c: BicmConfig) -> Option<Arc<Bicm>> {
    static CACHE: OnceLock<Mutex<Vec<(BicmConfig, Option<Arc<Bicm>>)>>> = OnceLock::new();
    let cache = CACHE.get_or_init(|| Mutex::new(Vec::new()));
    if let Ok(g) = cache.lock()
        && let Some(e) = g.iter().find(|e| e.0 == c)
    {
        return e.1.clone();
    }
    let b = Bicm::new(c).map(Arc::new);
    if let Ok(mut g) = cache.lock() {
        if g.len() > 64 {
            g.remove(0);
        }
        g.push((c, b.clone()));
    }
    b
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Noise;

    #[test]
    fn constellations_have_unit_power() {
        for eta in [4usize, 6, 8, 10, 12] {
            for r in 2..=13 {
                let p = build_points(eta, r);
                let pw: f32 = p.iter().map(|v| v.norm_sqr()).sum::<f32>() / p.len() as f32;
                assert!((pw - 1.0).abs() < 0.02, "eta {eta} rate {r}: {pw}");
            }
        }
    }

    #[test]
    fn every_modulation_round_trips() {
        let mut nz = Noise::new(9);
        let cases = [
            (64800, 8, 2, 0u8),
            (64800, 6, 4, 0),
            (16200, 10, 6, 0),
            (64800, 9, 8, 1),
            (64800, 11, 10, 2),
            (64800, 12, 12, 0),
            (16200, 3, 2, 0),
            (64800, 4, 4, 0),
        ];
        for (n, r, eta, outer) in cases {
            let b = Bicm::new(BicmConfig {
                n_inner: n,
                rate15: r,
                bits_per_cell: eta,
                outer,
            })
            .unwrap_or_else(|| panic!("{n} {r} {eta}"));
            let payload: Vec<u8> = (0..b.k_payload())
                .map(|_| (nz.next_u64() & 1) as u8)
                .collect();
            let mut cells = b.encode(&payload);
            assert_eq!(cells.len(), b.cells());
            let sigma = 0.02f32;
            for c in cells.iter_mut() {
                *c += c32(sigma * nz.gauss(), sigma * nz.gauss());
            }
            let out = b.decode(&cells, 2.0 * sigma * sigma, &[]);
            assert_eq!(out.as_deref(), Some(&payload[..]), "{n} {r} {eta}");
        }
    }
}
