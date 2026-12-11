// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

    pub(super) fn punctured(&self, l: usize, c: &[u8], y: &mut [u8]) {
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
