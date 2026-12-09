// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
    pub(super) fn interleave(&self, l: usize, v: &[u8], y: &mut [u8]) {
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
