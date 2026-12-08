// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DRM channel coding (ES 201 980 clause 7): energy dispersal, the bit and cell interleavers, the constellations and the multilevel coding with the
//! punctured rate 1/6 convolutional code (encoder for the generator, soft decoder with iterations over the levels for the receiver).
//! Bits are one per byte (0 or 1), most significant first.

use crate::tables::{PUNCT, TAIL_PUNCT};
use num_complex::Complex32;
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

/// Clause 7.2.2: the energy dispersal sequence, P(X) = X^9 + X^5 + 1, all ones at the start.
pub fn prbs(n: usize) -> Vec<u8> {
    let mut r: u32 = 0x1FF;
    (0..n)
        .map(|_| {
            let o = ((r >> 8) ^ (r >> 4)) & 1;
            r = ((r << 1) | o) & 0x1FF;
            o as u8
        })
        .collect()
}

/// XOR `u` with the energy dispersal sequence.
pub fn scramble(u: &mut [u8]) {
    let p = prbs(u.len());
    for (a, b) in u.iter_mut().zip(p) {
        *a ^= b;
    }
}

/// Clauses 7.3.3 and 7.6: the permutation Pi(i), i < xin, for the multiplier t (13 and 21 for bits, 5 for the MSC cells). Cached.
pub fn interleave_perm(xin: usize, t: u64) -> Arc<Vec<usize>> {
    type Cache = Mutex<HashMap<(usize, u64), Arc<Vec<usize>>>>;
    static CACHE: OnceLock<Cache> = OnceLock::new();
    let m = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    let mut g = m.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(p) = g.get(&(xin, t)) {
        return p.clone();
    }
    let mut pi = vec![0usize; xin.max(1)];
    let mut s = 1u64;
    while s < xin as u64 {
        s <<= 1;
    }
    let q = (s / 4).saturating_sub(1);
    for i in 1..xin {
        let mut v = (t * pi[i - 1] as u64 + q) % s;
        while v >= xin as u64 {
            v = (t * v + q) % s;
        }
        pi[i] = v as usize;
    }
    let p = Arc::new(pi);
    if g.len() > 256 {
        g.clear();
    }
    g.insert((xin, t), p.clone());
    p
}

/// Constellation scale: 1/sqrt 2, 1/sqrt 10, 1/sqrt 42 for 1, 2, 3 levels (4, 16, 64-QAM).
pub fn qam_norm(levels: usize) -> f32 {
    match levels {
        1 => std::f32::consts::FRAC_1_SQRT_2,
        2 => 0.316_227_77,
        _ => 0.154_303_35,
    }
}

/// Odd integer amplitude of one rail (clause 7.4).
pub fn rail_value(levels: usize, b: &[u8]) -> i32 {
    let mut idx = 0i32;
    for (l, &x) in b.iter().take(levels).enumerate() {
        idx += (x as i32 & 1) << l;
    }
    ((1 << levels) - 1) - 2 * idx
}

/// Map `2 * levels` bits (i0 i1 i2 q0 q1 q2) to a cell.
pub fn qam_map(levels: usize, b: &[u8]) -> Complex32 {
    let a = qam_norm(levels);
    Complex32::new(
        a * rail_value(levels, &b[..levels]) as f32,
        a * rail_value(levels, &b[levels..2 * levels]) as f32,
    )
}

// ---- convolutional mother code: rate 1/6, K = 7, octal 133 171 145 133 171 145

fn gen_mask(octal: u32) -> u32 {
    (0..7)
        .filter(|t| (octal >> (6 - t)) & 1 == 1)
        .fold(0, |m, t| m | (1 << t))
}

fn gens() -> [u32; 3] {
    [gen_mask(0o133), gen_mask(0o171), gen_mask(0o145)]
}

fn parity(v: u32) -> u32 {
    v.count_ones() & 1
}

/// Encode n bits to (n + 6) * 6 outputs (terminated).
pub fn conv_encode(input: &[u8], out: &mut Vec<u8>) {
    let g = gens();
    out.clear();
    let mut s = 0u32;
    for i in 0..input.len() + 6 {
        let u = if i < input.len() {
            (input[i] & 1) as u32
        } else {
            0
        };
        let w = u | (s << 1);
        for j in 0..6 {
            out.push(parity(w & g[j % 3]) as u8);
        }
        s = ((s << 1) | u) & 63;
    }
}

struct Trellis {
    br: [[u8; 2]; 64],
}

fn trellis() -> &'static Trellis {
    static T: OnceLock<Trellis> = OnceLock::new();
    T.get_or_init(|| {
        let g = gens();
        let mut br = [[0u8; 2]; 64];
        for (ns, row) in br.iter_mut().enumerate() {
            for (b, v) in row.iter_mut().enumerate() {
                let s = (ns as u32 >> 1) | ((b as u32) << 5);
                let u = ns as u32 & 1;
                let w = u | (s << 1);
                *v = (parity(w & g[0]) | (parity(w & g[1]) << 1) | (parity(w & g[2]) << 2)) as u8;
            }
        }
        Trellis { br }
    })
}

/// Terminated soft Viterbi decoder: soft[(n + 6) * 6] (positive favours 0, 0 = erased) -> n bits.
pub fn viterbi_decode(soft: &[f32], n: usize, out: &mut [u8], dec: &mut Vec<u64>) {
    let t = trellis();
    let steps = n + 6;
    dec.clear();
    dec.resize(steps, 0);
    let mut pm = [-1e30f32; 64];
    pm[0] = 0.0;
    let mut npm = [0f32; 64];
    for (i, d) in dec.iter_mut().enumerate() {
        let sf = &soft[i * 6..i * 6 + 6];
        let (s0, s1, s2) = (sf[0] + sf[3], sf[1] + sf[4], sf[2] + sf[5]);
        let mut bm = [0f32; 8];
        for (o, v) in bm.iter_mut().enumerate() {
            *v = (if o & 1 != 0 { -s0 } else { s0 })
                + (if o & 2 != 0 { -s1 } else { s1 })
                + (if o & 4 != 0 { -s2 } else { s2 });
        }
        let mut dd = 0u64;
        let mut top = -1e30f32;
        for ns in 0..64 {
            let c0 = pm[ns >> 1] + bm[t.br[ns][0] as usize];
            let c1 = pm[(ns >> 1) | 32] + bm[t.br[ns][1] as usize];
            npm[ns] = if c1 > c0 {
                dd |= 1 << ns;
                c1
            } else {
                c0
            };
            top = top.max(npm[ns]);
        }
        *d = dd;
        if !top.is_finite() {
            top = 0.0;
        }
        for ns in 0..64 {
            pm[ns] = if npm[ns].is_finite() {
                npm[ns] - top
            } else {
                -1e30
            };
        }
    }
    let mut st = 0u32;
    for i in (0..steps).rev() {
        if i < n {
            out[i] = (st & 1) as u8;
        }
        let b = ((dec[i] >> st) & 1) as u32;
        st = (st >> 1) | (b << 5);
    }
}

// ---- multilevel coding

/// Information bits of a part and level (clause 7.3.1.1): M_p,1 = 2 N1 R_p, M_p,2 = RX_p floor((2 N2 - 12) / RY_p).
pub fn mlc_bits_a(n1: usize, rx: i32, ry: i32) -> usize {
    if n1 > 0 {
        (2 * n1 as i64 * rx as i64 / ry as i64) as usize
    } else {
        0
    }
}
pub fn mlc_bits_b(n2: usize, rx: i32, ry: i32) -> usize {
    let v = (2 * n2 as i64 - 12).max(0) / ry as i64;
    (rx as i64 * v) as usize
}

/// Parameters of one multilevel coded channel (FAC, SDC or MSC multiplex frame).
#[derive(Clone, Copy, Debug)]
pub struct MlcParams {
    pub levels: usize,
    pub rx_a: [i32; 3],
    pub ry_a: [i32; 3],
    pub rx_b: [i32; 3],
    pub ry_b: [i32; 3],
    /// Cells in part A.
    pub n1: usize,
    /// Cells in part B (tail included).
    pub n2: usize,
    /// FAC: one part, the tail is punctured with the data pattern.
    pub fac: bool,
}

impl Default for MlcParams {
    fn default() -> Self {
        MlcParams {
            levels: 1,
            rx_a: [1; 3],
            ry_a: [2; 3],
            rx_b: [1; 3],
            ry_b: [2; 3],
            n1: 0,
            n2: 0,
            fac: false,
        }
    }
}

fn find_pattern(rx: i32, ry: i32) -> Option<&'static (i32, i32, usize, [[u8; 8]; 6])> {
    PUNCT.iter().find(|p| p.0 == rx && p.1 == ry)
}

fn bit_intl_t(levels: usize, level: usize) -> u64 {
    match (levels, level) {
        (3, 0) => 0,
        (3, 1) => 13,
        (3, _) => 21,
        (2, 0) => 13,
        (2, _) => 21,
        _ => 21,
    }
}

/// A multilevel code.
pub struct MlcCode {
    p: MlcParams,
    m1: [usize; 3],
    m2: [usize; 3],
    map: [Vec<u32>; 3],
    perm_a: [Option<Arc<Vec<usize>>>; 3],
    perm_b: [Option<Arc<Vec<usize>>>; 3],
    l1: usize,
    l2: usize,
}

impl MlcCode {
    /// `None` when a rate has no puncturing pattern or the sizes do not fit.
    pub fn new(p: MlcParams) -> Option<MlcCode> {
        let n = p.n1 + p.n2;
        if p.levels == 0 || p.levels > 3 || p.n2 < 7 || n > 1 << 20 {
            return None;
        }
        let mut c = MlcCode {
            p,
            m1: [0; 3],
            m2: [0; 3],
            map: Default::default(),
            perm_a: Default::default(),
            perm_b: Default::default(),
            l1: 0,
            l2: 0,
        };
        for l in 0..p.levels {
            let pb = find_pattern(p.rx_b[l], p.ry_b[l])?;
            let pa = if p.n1 > 0 {
                Some(find_pattern(p.rx_a[l], p.ry_a[l])?)
            } else {
                None
            };
            if p.fac {
                c.m1[l] = 0;
                c.m2[l] = (2 * p.n2 * p.rx_b[l] as usize / p.ry_b[l] as usize).checked_sub(6)?;
            } else {
                c.m1[l] = mlc_bits_a(p.n1, p.rx_a[l], p.ry_a[l]);
                c.m2[l] = mlc_bits_b(p.n2, p.rx_b[l], p.ry_b[l]);
            }
            let m = c.m1[l] + c.m2[l];
            let mp = &mut c.map[l];
            if let Some(pa) = pa {
                for i in 0..c.m1[l] {
                    let col = i % pa.2;
                    for j in 0..6 {
                        if pa.3[j][col] != 0 {
                            mp.push((i * 6 + j) as u32);
                        }
                    }
                }
            }
            for i in c.m1[l]..m {
                let col = (i - c.m1[l]) % pb.2;
                for j in 0..6 {
                    if pb.3[j][col] != 0 {
                        mp.push((i * 6 + j) as u32);
                    }
                }
            }
            if p.fac {
                for i in m..m + 6 {
                    let col = (i - c.m1[l]) % pb.2;
                    for j in 0..6 {
                        if pb.3[j][col] != 0 {
                            mp.push((i * 6 + j) as u32);
                        }
                    }
                }
            } else {
                let x = 2 * p.n2 as i32 - 12;
                let r = (x - p.ry_b[l] * (x / p.ry_b[l])) as usize;
                for t in 0..6 {
                    for j in 0..6 {
                        if TAIL_PUNCT[r.min(11)][j][t] != 0 {
                            mp.push(((m + t) * 6 + j) as u32);
                        }
                    }
                }
            }
            if mp.len() != 2 * n {
                return None;
            }
            let t = bit_intl_t(p.levels, l);
            c.perm_a[l] = (t != 0 && p.n1 > 0).then(|| interleave_perm(2 * p.n1, t));
            c.perm_b[l] = (t != 0).then(|| interleave_perm(2 * p.n2, t));
            c.l1 += c.m1[l];
            c.l2 += c.m2[l];
        }
        Some(c)
    }

    pub fn params(&self) -> &MlcParams {
        &self.p
    }
    pub fn cells(&self) -> usize {
        self.p.n1 + self.p.n2
    }
    /// L1 + L2: input bits of the encoder.
    pub fn info_bits(&self) -> usize {
        self.l1 + self.l2
    }

    /// Interleave (transmitted order) the punctured bits `v` of level l.
    fn interleave(&self, l: usize, v: &[u8], y: &mut [u8]) {
        let n1 = 2 * self.p.n1;
        for i in 0..n1 {
            y[i] = match &self.perm_a[l] {
                Some(pa) => v[pa[i]],
                None => v[i],
            };
        }
        for i in 0..2 * self.p.n2 {
            y[n1 + i] = match &self.perm_b[l] {
                Some(pb) => v[n1 + pb[i]],
                None => v[n1 + i],
            };
        }
    }

    /// Encode u (`info_bits()` bits, scrambled already) to `cells()` cells of unit average power.
    pub fn encode(&self, u: &[u8], cells: &mut Vec<Complex32>) {
        let n = self.cells();
        let lv = self.p.levels;
        let mut y = vec![vec![0u8; 2 * n]; lv];
        let (mut a, mut b) = (0usize, self.l1);
        let mut x = Vec::new();
        let mut c = Vec::new();
        let mut v = vec![0u8; 2 * n];
        for l in 0..lv {
            x.clear();
            x.extend((a..a + self.m1[l]).map(|i| u.get(i).copied().unwrap_or(0)));
            a += self.m1[l];
            x.extend((b..b + self.m2[l]).map(|i| u.get(i).copied().unwrap_or(0)));
            b += self.m2[l];
            conv_encode(&x, &mut c);
            for (i, vi) in v.iter_mut().enumerate() {
                *vi = c[self.map[l][i] as usize];
            }
            self.interleave(l, &v, &mut y[l]);
        }
        cells.clear();
        let mut bits = [0u8; 6];
        for i in 0..n {
            for l in 0..lv {
                bits[l] = y[l][2 * i];
                bits[lv + l] = y[l][2 * i + 1];
            }
            cells.push(qam_map(lv, &bits));
        }
    }

    /// Soft decode. z: equalised cells (unit average power), w: weight of each cell (|H|^2 / noise). Returns the `info_bits()` decoded bits
    /// (still scrambled). Later iterations use the decisions of all the other levels.
    pub fn decode(&self, z: &[Complex32], w: &[f32], iterations: usize) -> Vec<u8> {
        let n = self.cells();
        let lv = self.p.levels;
        let npts = 1usize << lv;
        let a = qam_norm(lv);
        let a2 = a * a;
        let mut y_hard = vec![vec![0u8; 2 * n]; lv];
        let mut known = [false; 3];
        let mut llr = vec![0f32; 2 * n];
        let mut v = vec![0f32; 2 * n];
        let mut xs: Vec<Vec<u8>> = vec![Vec::new(); lv];
        let mut soft = Vec::new();
        let mut c = Vec::new();
        let mut hv = vec![0u8; 2 * n];
        let mut dec = Vec::new();
        let n1 = 2 * self.p.n1;
        for it in 0..iterations.max(1) {
            for l in 0..lv {
                let mut kmask = 0u32;
                for q in 0..lv {
                    if q != l && known[q] && (it > 0 || q < l) {
                        kmask |= 1 << q;
                    }
                }
                for i in 0..n {
                    let zi = z.get(i).copied().unwrap_or_default();
                    let wi = w.get(i).copied().unwrap_or(0.0);
                    let zi = if zi.re.is_finite() && zi.im.is_finite() {
                        zi
                    } else {
                        Complex32::default()
                    };
                    let wi = if wi.is_finite() {
                        wi.clamp(0.0, 1e6)
                    } else {
                        0.0
                    };
                    let rail = [zi.re / a, zi.im / a];
                    for (r, &rv) in rail.iter().enumerate() {
                        let mut kv = 0u32;
                        for q in 0..lv {
                            if kmask & (1 << q) != 0 {
                                kv |= (y_hard[q][2 * i + r] as u32) << q;
                            }
                        }
                        let (mut d0, mut d1) = (1e30f32, 1e30f32);
                        for idx in 0..npts {
                            if ((idx as u32 ^ kv) & kmask) != 0 {
                                continue;
                            }
                            let e = rv - ((npts - 1) as f32 - 2.0 * idx as f32);
                            let dd = e * e;
                            if (idx >> l) & 1 == 1 {
                                d1 = d1.min(dd);
                            } else {
                                d0 = d0.min(dd);
                            }
                        }
                        llr[2 * i + r] = wi * a2 * (d1 - d0);
                    }
                }
                // deinterleave and depuncture
                for i in 0..n1 {
                    let j = self.perm_a[l].as_ref().map(|p| p[i]).unwrap_or(i);
                    v[j] = llr[i];
                }
                for i in 0..2 * self.p.n2 {
                    let j = self.perm_b[l].as_ref().map(|p| p[i]).unwrap_or(i);
                    v[n1 + j] = llr[n1 + i];
                }
                let m = self.m1[l] + self.m2[l];
                soft.clear();
                soft.resize((m + 6) * 6, 0.0);
                for i in 0..2 * n {
                    soft[self.map[l][i] as usize] = v[i];
                }
                xs[l].clear();
                xs[l].resize(m, 0);
                viterbi_decode(&soft, m, &mut xs[l], &mut dec);
                // re-encode: the hard decisions of this level in the transmitted order
                conv_encode(&xs[l], &mut c);
                for (i, h) in hv.iter_mut().enumerate() {
                    *h = c[self.map[l][i] as usize];
                }
                self.interleave(l, &hv, &mut y_hard[l]);
                known[l] = true;
            }
        }
        let mut u = vec![0u8; self.info_bits()];
        let (mut pa, mut pb) = (0usize, self.l1);
        for l in 0..lv {
            u[pa..pa + self.m1[l]].copy_from_slice(&xs[l][..self.m1[l]]);
            pa += self.m1[l];
            u[pb..pb + self.m2[l]].copy_from_slice(&xs[l][self.m1[l]..]);
            pb += self.m2[l];
        }
        u
    }
}
