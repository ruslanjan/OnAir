// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The DRM channel coding HamDRM uses (ETSI ES 201 980 clause 7 and Annex D), from core/src/drm/drm_fec.cpp, drm_defs.cpp and
//! drm_tables.cpp: CRCs, energy dispersal, the interleaver permutation, the QAM constellations and the multilevel code with the
//! punctured rate 1/6 mother code (soft Viterbi, multistage decoding).

use onair_core::Complex32;
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

/// CRC over bits (one per byte, most significant first), register `init`, result xor `xorout` (Annex D).
fn crc_bits(b: &[u8], width: u32, poly: u32, init: u32, xorout: u32) -> u32 {
    let top = 1u32 << (width - 1);
    let mask = if width == 32 {
        u32::MAX
    } else {
        (1u32 << width) - 1
    };
    let mut r = init;
    for &v in b {
        let fb = ((r & top) != 0) as u32 ^ (v as u32 & 1);
        r = (r << 1) & mask;
        if fb != 0 {
            r ^= poly;
        }
    }
    (r ^ xorout) & mask
}

/// G8 = x^8 + x^4 + x^3 + x^2 + 1 over bits.
pub fn crc8(bits: &[u8]) -> u32 {
    crc_bits(bits, 8, 0x1D, 0xFF, 0xFF)
}

/// CRC-16 (x^16 + x^12 + x^5 + 1, all ones at the start, inverted) over bytes.
pub fn crc16_bytes(bytes: &[u8]) -> u32 {
    let mut r: u32 = 0xFFFF;
    for &b in bytes {
        r ^= (b as u32) << 8;
        for _ in 0..8 {
            r = if r & 0x8000 != 0 {
                (r << 1) ^ 0x1021
            } else {
                r << 1
            } & 0xFFFF;
        }
    }
    r ^ 0xFFFF
}

/// Energy dispersal (clause 7.2.2): P(X) = X^9 + X^5 + 1, all ones at the start.
pub fn prbs(out: &mut [u8]) {
    let mut r: u32 = 0x1FF;
    for o in out {
        let b = ((r >> 8) ^ (r >> 4)) & 1;
        *o = b as u8;
        r = ((r << 1) | b) & 0x1FF;
    }
}

/// Interleaver permutation Pi(i), i < xin, multiplier t (clauses 7.3.3, 7.6), cached.
type PermCache = Mutex<HashMap<(usize, usize), Arc<Vec<usize>>>>;

pub fn interleave_perm(xin: usize, t: usize) -> Arc<Vec<usize>> {
    static CACHE: OnceLock<PermCache> = OnceLock::new();
    let cache = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    let mut c = match cache.lock() {
        Ok(c) => c,
        Err(p) => p.into_inner(),
    };
    c.entry((xin, t))
        .or_insert_with(|| {
            let mut pi = vec![0usize; xin.max(1)];
            let mut s = 1usize;
            while s < xin {
                s <<= 1;
            }
            let q = (s / 4).saturating_sub(1);
            for i in 1..xin {
                let mut v = (t * pi[i - 1] + q) % s;
                while v >= xin {
                    v = (t * v + q) % s;
                }
                pi[i] = v;
            }
            Arc::new(pi)
        })
        .clone()
}

/// a = 1/sqrt(2), 1/sqrt(10), 1/sqrt(42) for 1, 2, 3 levels (4-, 16-, 64-QAM).
pub fn qam_norm(levels: usize) -> f32 {
    match levels {
        1 => std::f32::consts::FRAC_1_SQRT_2,
        2 => 0.316_227_77,
        _ => 0.154_303_35,
    }
}

fn rail(levels: usize, idx: usize) -> i32 {
    ((1i32 << levels) - 1) - 2 * idx as i32
}

/// Cell bits (i0 i1 i2 q0 q1 q2 order, `2 * levels` of them) to a point of unit average power.
pub fn qam_map(levels: usize, b: &[u8]) -> Complex32 {
    let a = qam_norm(levels);
    let idx = |o: usize| {
        (0..levels)
            .map(|l| (b[o + l] as usize & 1) << l)
            .sum::<usize>()
    };
    Complex32::new(
        a * rail(levels, idx(0)) as f32,
        a * rail(levels, idx(levels)) as f32,
    )
}

pub fn qam_demap_hard(levels: usize, z: Complex32, bits: &mut [u8]) {
    let a = qam_norm(levels);
    let n = 1usize << levels;
    for (r, v) in [z.re / a, z.im / a].into_iter().enumerate() {
        let mut best = 0;
        let mut bd = f32::INFINITY;
        for idx in 0..n {
            let d = (v - rail(levels, idx) as f32).abs();
            if d < bd {
                bd = d;
                best = idx;
            }
        }
        for l in 0..levels {
            bits[r * levels + l] = ((best >> l) & 1) as u8;
        }
    }
}

// ---------------------------------------------------------------- code rates (Tables 29 to 32)

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rate {
    pub rx: usize,
    pub ry: usize,
}

const fn r(rx: usize, ry: usize) -> Rate {
    Rate { rx, ry }
}

/// The code rate of one level: `mode_e` (DRM robustness mode E tables) or modes A to D, `qam_bits` 2, 4 or 6, protection level.
pub fn msc_rate(mode_e: bool, qam_bits: usize, pl: usize, level: usize) -> Rate {
    const Q4E: [&[Rate]; 4] = [&[r(1, 4)], &[r(1, 3)], &[r(2, 5)], &[r(1, 2)]];
    const Q16: [&[Rate]; 2] = [&[r(1, 3), r(2, 3)], &[r(1, 2), r(3, 4)]];
    const Q16E: [&[Rate]; 4] = [
        &[r(1, 6), r(1, 2)],
        &[r(1, 4), r(4, 7)],
        &[r(1, 3), r(2, 3)],
        &[r(1, 2), r(3, 4)],
    ];
    const Q64: [&[Rate]; 4] = [
        &[r(1, 4), r(1, 2), r(3, 4)],
        &[r(1, 3), r(2, 3), r(4, 5)],
        &[r(1, 2), r(3, 4), r(7, 8)],
        &[r(2, 3), r(4, 5), r(8, 9)],
    ];
    let set: Option<&[Rate]> = match (mode_e, qam_bits) {
        (true, 2) => Q4E.get(pl).copied(),
        (true, 4) => Q16E.get(pl).copied(),
        (false, 4) => Q16.get(pl).copied(),
        (false, 6) => Q64.get(pl).copied(),
        _ => None,
    };
    set.and_then(|s| s.get(level).copied()).unwrap_or(r(1, 2))
}

// ---------------------------------------------------------------- puncturing (Tables 27, 28)

struct Punct {
    rx: usize,
    ry: usize,
    rows: [&'static str; 6],
}

const PUNCT: [Punct; 15] = [
    Punct {
        rx: 1,
        ry: 6,
        rows: ["1", "1", "1", "1", "1", "1"],
    },
    Punct {
        rx: 1,
        ry: 4,
        rows: ["1", "1", "1", "1", "0", "0"],
    },
    Punct {
        rx: 3,
        ry: 10,
        rows: ["111", "111", "111", "100", "000", "000"],
    },
    Punct {
        rx: 1,
        ry: 3,
        rows: ["1", "1", "1", "0", "0", "0"],
    },
    Punct {
        rx: 4,
        ry: 11,
        rows: ["1111", "1111", "1110", "0000", "0000", "0000"],
    },
    Punct {
        rx: 2,
        ry: 5,
        rows: ["11", "11", "10", "00", "00", "00"],
    },
    Punct {
        rx: 1,
        ry: 2,
        rows: ["1", "1", "0", "0", "0", "0"],
    },
    Punct {
        rx: 4,
        ry: 7,
        rows: ["1111", "1010", "0100", "0000", "0000", "0000"],
    },
    Punct {
        rx: 3,
        ry: 5,
        rows: ["111", "101", "000", "000", "000", "000"],
    },
    Punct {
        rx: 2,
        ry: 3,
        rows: ["11", "10", "00", "00", "00", "00"],
    },
    Punct {
        rx: 8,
        ry: 11,
        rows: [
            "11111111", "10010010", "00000000", "00000000", "00000000", "00000000",
        ],
    },
    Punct {
        rx: 3,
        ry: 4,
        rows: ["111", "100", "000", "000", "000", "000"],
    },
    Punct {
        rx: 4,
        ry: 5,
        rows: ["1111", "1000", "0000", "0000", "0000", "0000"],
    },
    Punct {
        rx: 7,
        ry: 8,
        rows: [
            "1111111", "1000000", "0000000", "0000000", "0000000", "0000000",
        ],
    },
    Punct {
        rx: 8,
        ry: 9,
        rows: [
            "11111111", "10000000", "00000000", "00000000", "00000000", "00000000",
        ],
    },
];

impl Punct {
    fn cols(&self) -> usize {
        self.rows[0].len()
    }
    fn on(&self, j: usize, c: usize) -> bool {
        self.rows[j].as_bytes()[c] == b'1'
    }
}

/// Table 28, index r_p: rows B0..B5 of the six tail bits.
const TAIL: [[&str; 4]; 12] = [
    ["111111", "111111", "000000", "000000"],
    ["111111", "111111", "100000", "000000"],
    ["111111", "111111", "100100", "000000"],
    ["111111", "111111", "110100", "000000"],
    ["111111", "111111", "110110", "000000"],
    ["111111", "111111", "111110", "000000"],
    ["111111", "111111", "111111", "000000"],
    ["111111", "111111", "111111", "100000"],
    ["111111", "111111", "111111", "100100"],
    ["111111", "111111", "111111", "110100"],
    ["111111", "111111", "111111", "110101"],
    ["111111", "111111", "111111", "111101"],
];

fn find_pattern(rate: Rate) -> &'static Punct {
    PUNCT
        .iter()
        .find(|p| p.rx == rate.rx && p.ry == rate.ry)
        .unwrap_or(&PUNCT[6])
}

// ---------------------------------------------------------------- convolutional code

/// Tap t of the register <-> bit (6 - t) of the octal polynomial.
const fn gen_mask(octal: u32) -> u32 {
    let mut m = 0;
    let mut t = 0;
    while t < 7 {
        if (octal >> (6 - t)) & 1 != 0 {
            m |= 1 << t;
        }
        t += 1;
    }
    m
}
const GEN: [u32; 3] = [gen_mask(0o133), gen_mask(0o171), gen_mask(0o145)];

fn parity(v: u32) -> u8 {
    (v.count_ones() & 1) as u8
}

/// Mother code (rate 1/6, K = 7, 133 171 145 133 171 145): `(n + 6) * 6` outputs.
pub fn conv_encode(input: &[u8], out: &mut Vec<u8>) {
    out.clear();
    let mut s = 0u32;
    for i in 0..input.len() + 6 {
        let u = input.get(i).map_or(0, |v| (v & 1) as u32);
        let w = u | (s << 1);
        for j in 0..6 {
            out.push(parity(w & GEN[j % 3]));
        }
        s = ((s << 1) | u) & 63;
    }
}

fn trellis() -> &'static [[u8; 2]; 64] {
    static T: OnceLock<[[u8; 2]; 64]> = OnceLock::new();
    T.get_or_init(|| {
        let mut br = [[0u8; 2]; 64];
        for (ns, e) in br.iter_mut().enumerate() {
            for (b, v) in e.iter_mut().enumerate() {
                let s = (ns >> 1) | (b << 5);
                let w = (ns & 1) as u32 | ((s as u32) << 1);
                *v = parity(w & GEN[0]) | (parity(w & GEN[1]) << 1) | (parity(w & GEN[2]) << 2);
            }
        }
        br
    })
}

/// Terminated soft Viterbi decoder: `soft` holds `(n + 6) * 6` values (positive favours 0, 0 erased); writes n bits.
pub fn viterbi_decode(soft: &[f32], n: usize, out: &mut [u8]) {
    let t = trellis();
    let steps = n + 6;
    if soft.len() < steps * 6 || out.len() < n {
        return;
    }
    let mut dec = vec![0u64; steps];
    let mut pm = [-1e30f32; 64];
    pm[0] = 0.0;
    let mut npm = [0f32; 64];
    for (i, d) in dec.iter_mut().enumerate() {
        let sf = &soft[i * 6..i * 6 + 6];
        let s = [sf[0] + sf[3], sf[1] + sf[4], sf[2] + sf[5]];
        let mut bm = [0f32; 8];
        for (o, m) in bm.iter_mut().enumerate() {
            *m = (0..3)
                .map(|q| if o >> q & 1 != 0 { -s[q] } else { s[q] })
                .sum();
        }
        let mut top = -1e30f32;
        for ns in 0..64 {
            let c0 = pm[ns >> 1] + bm[t[ns][0] as usize];
            let c1 = pm[(ns >> 1) | 32] + bm[t[ns][1] as usize];
            if c1 > c0 {
                npm[ns] = c1;
                *d |= 1 << ns;
            } else {
                npm[ns] = c0;
            }
            top = top.max(npm[ns]);
        }
        if !top.is_finite() {
            top = 0.0;
        }
        for ns in 0..64 {
            pm[ns] = npm[ns] - top;
            if !pm[ns].is_finite() {
                pm[ns] = -1e30;
            }
        }
    }
    let mut st = 0usize;
    for i in (0..steps).rev() {
        if i < n {
            out[i] = (st & 1) as u8;
        }
        let b = ((dec[i] >> st) & 1) as usize;
        st = (st >> 1) | (b << 5);
    }
}

// ---------------------------------------------------------------- multilevel coding

#[derive(Clone, Debug)]
pub struct MlcParams {
    pub levels: usize,
    /// Code rate of each level (one protection part: HamDRM has no part A).
    pub rate: [Rate; 3],
    /// Cells, tail included.
    pub n2: usize,
    /// FAC style: all tail bits punctured like the data (clause 7.3.2).
    pub fac: bool,
}

/// Multilevel code of one channel with part B only (what HamDRM uses of `drm::MlcCode`).
pub struct MlcCode {
    levels: usize,
    n: usize,
    m: [usize; 3],
    map: [Vec<usize>; 3],
    perm: [Option<Arc<Vec<usize>>>; 3],
    info: usize,
}

fn bit_intl_t(levels: usize, level: usize) -> usize {
    match (levels, level) {
        (3, 0) => 0,
        (3, 1) => 13,
        (3, _) => 21,
        (2, 0) => 13,
        _ => 21,
    }
}

impl MlcCode {
    pub fn new(p: &MlcParams) -> Self {
        let levels = p.levels.clamp(1, 3);
        let n = p.n2;
        let mut c = MlcCode {
            levels,
            n,
            m: [0; 3],
            map: [Vec::new(), Vec::new(), Vec::new()],
            perm: [None, None, None],
            info: 0,
        };
        for l in 0..levels {
            let rate = p.rate[l];
            let pb = find_pattern(rate);
            let m = if p.fac {
                (2 * n * rate.rx / rate.ry).saturating_sub(6)
            } else {
                rate.rx * ((2 * n).saturating_sub(12) / rate.ry)
            };
            let mut mp = Vec::with_capacity(2 * n);
            for i in 0..m {
                let col = i % pb.cols();
                for j in 0..6 {
                    if pb.on(j, col) {
                        mp.push(i * 6 + j);
                    }
                }
            }
            if p.fac {
                for i in m..m + 6 {
                    let col = i % pb.cols();
                    for j in 0..6 {
                        if pb.on(j, col) {
                            mp.push(i * 6 + j);
                        }
                    }
                }
            } else {
                let x = (2 * n).saturating_sub(12);
                let rp = (x - rate.ry * (x / rate.ry)).min(11);
                for t in 0..6 {
                    for j in 0..4 {
                        if TAIL[rp][j].as_bytes()[t] == b'1' {
                            mp.push((m + t) * 6 + j);
                        }
                    }
                }
            }
            // the pattern must give exactly two bits per cell; a mismatch (not for the layouts used here) is cut or padded
            mp.resize(2 * n, usize::MAX);
            c.m[l] = m;
            c.map[l] = mp;
            let t = bit_intl_t(levels, l);
            c.perm[l] = (t != 0).then(|| interleave_perm(2 * n, t));
            c.info += m;
        }
        c
    }

    pub fn info_bits(&self) -> usize {
        self.info
    }

    fn punctured(&self, l: usize, c: &[u8], y: &mut [u8]) {
        let n2 = 2 * self.n;
        let mut v = vec![0u8; n2];
        for (i, &m) in self.map[l].iter().enumerate() {
            v[i] = c.get(m).copied().unwrap_or(0);
        }
        for i in 0..n2 {
            y[i] = match &self.perm[l] {
                Some(p) => v[p[i]],
                None => v[i],
            };
        }
    }

    /// `u`: `info_bits()` bits (level 0 first); writes `n2` cells.
    pub fn encode(&self, u: &[u8], cells: &mut [Complex32]) {
        let n2 = 2 * self.n;
        let mut y = vec![vec![0u8; n2]; self.levels];
        let mut c = Vec::new();
        let mut off = 0;
        for l in 0..self.levels {
            let x: Vec<u8> = (0..self.m[l])
                .map(|i| u.get(off + i).copied().unwrap_or(0))
                .collect();
            off += self.m[l];
            conv_encode(&x, &mut c);
            self.punctured(l, &c, &mut y[l]);
        }
        let mut bits = [0u8; 6];
        for (i, cell) in cells.iter_mut().enumerate().take(self.n) {
            for l in 0..self.levels {
                bits[l] = y[l][2 * i];
                bits[self.levels + l] = y[l][2 * i + 1];
            }
            *cell = qam_map(self.levels, &bits);
        }
    }

    /// Soft multistage decode of equalised cells `z` with metric weights `w`; writes `info_bits()` bits to `u`.
    pub fn decode(&self, z: &[Complex32], w: &[f32], u: &mut [u8], iterations: usize) {
        let (n, lv) = (self.n, self.levels);
        if z.len() < n || w.len() < n || u.len() < self.info {
            return;
        }
        let n_pts = 1usize << lv;
        let a = qam_norm(lv);
        let a2 = a * a;
        let mut y_hard = vec![vec![0u8; 2 * n]; lv];
        let mut known = [false; 3];
        let mut llr = vec![0f32; 2 * n];
        let mut v = vec![0f32; 2 * n];
        let mut xs = vec![Vec::new(); lv];
        let mut c = Vec::new();
        for it in 0..iterations.max(1) {
            for l in 0..lv {
                let mut kmask = 0usize;
                for q in 0..lv {
                    if q != l && known[q] && (it > 0 || q < l) {
                        kmask |= 1 << q;
                    }
                }
                for i in 0..n {
                    let rails = [z[i].re / a, z[i].im / a];
                    for (r, &rv) in rails.iter().enumerate() {
                        let mut kv = 0usize;
                        for (q, yh) in y_hard.iter().enumerate() {
                            if kmask & (1 << q) != 0 {
                                kv |= (yh[2 * i + r] as usize) << q;
                            }
                        }
                        let (mut d0, mut d1) = (f32::INFINITY, f32::INFINITY);
                        for idx in 0..n_pts {
                            if (idx ^ kv) & kmask != 0 {
                                continue;
                            }
                            let e = rv - rail(lv, idx) as f32;
                            let dd = e * e;
                            if (idx >> l) & 1 != 0 {
                                d1 = d1.min(dd);
                            } else {
                                d0 = d0.min(dd);
                            }
                        }
                        let x = w[i] * a2 * (d1 - d0);
                        llr[2 * i + r] = if x.is_finite() { x } else { 0.0 };
                    }
                }
                for i in 0..2 * n {
                    let j = match &self.perm[l] {
                        Some(p) => p[i],
                        None => i,
                    };
                    v[j] = llr[i];
                }
                let m = self.m[l];
                let mut soft = vec![0f32; (m + 6) * 6];
                for (i, &pos) in self.map[l].iter().enumerate() {
                    if let Some(s) = soft.get_mut(pos) {
                        *s = v[i];
                    }
                }
                xs[l] = vec![0u8; m];
                viterbi_decode(&soft, m, &mut xs[l]);
                conv_encode(&xs[l], &mut c);
                let mut yh = vec![0u8; 2 * n];
                self.punctured(l, &c, &mut yh);
                y_hard[l] = yh;
                known[l] = true;
            }
        }
        let mut off = 0;
        for x in &xs {
            u[off..off + x.len()].copy_from_slice(x);
            off += x.len();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::Rng;

    #[test]
    fn prbs_start() {
        // Table 26: the first 16 bits
        let mut b = [0u8; 16];
        prbs(&mut b);
        assert_eq!(b, [0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 0]);
    }

    #[test]
    fn crc_values() {
        assert_eq!(crc16_bytes(b"123456789"), 0xD64E);
    }

    #[test]
    fn mlc_round_trip_with_noise() {
        let mut rng = Rng::new(3);
        for (levels, rates) in [
            (1, [r(1, 2); 3]),
            (2, [r(1, 2), r(3, 4), r(1, 2)]),
            (3, [r(1, 3), r(2, 3), r(4, 5)]),
        ] {
            let code = MlcCode::new(&MlcParams {
                levels,
                rate: rates,
                n2: 600,
                fac: false,
            });
            let u: Vec<u8> = (0..code.info_bits())
                .map(|_| (rng.next_u64() & 1) as u8)
                .collect();
            let mut cells = vec![Complex32::default(); 600];
            code.encode(&u, &mut cells);
            let sig = 0.12 / levels as f32;
            for c in cells.iter_mut() {
                *c += Complex32::new(rng.gauss() as f32 * sig, rng.gauss() as f32 * sig);
            }
            let mut d = vec![0u8; code.info_bits()];
            code.decode(&cells, &vec![1.0; 600], &mut d, 2);
            assert_eq!(u, d, "levels {levels}");
        }
    }
}
