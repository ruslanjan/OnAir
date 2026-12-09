// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl LdpcTab {
    pub(super) fn gen_bit(&self, i: usize, j: usize) -> u8 {
        (self.generator[i * self.kb + j / 8] >> (7 - j % 8)) & 1
    }

    /// Message bits (k) -> codeword (n bits, message first).
    pub fn encode(&self, msg: &[u8]) -> Vec<u8> {
        let m = self.n - self.k;
        let mut cw = vec![0u8; self.n];
        for j in 0..self.k {
            cw[j] = msg[j] & 1;
        }
        for i in 0..m {
            let mut s = 0;
            for j in 0..self.k {
                s ^= self.gen_bit(i, j) & cw[j];
            }
            cw[self.k + i] = s;
        }
        cw
    }

    /// Sum-product decoding. Returns the number of unsatisfied checks after at most `iters` iterations; cw = the hard decisions.
    pub fn bp(&self, llr: &[f32], iters: usize, cw: &mut [u8]) -> usize {
        let (n, m, w) = (self.n, self.n - self.k, self.w);
        let mut tov = vec![0f32; n * 3];
        let mut toc = vec![0f32; m * w];
        let mut zn = vec![0f32; n];
        let mut ncheck = m;
        for it in 0..=iters {
            for i in 0..n {
                zn[i] = -llr[i] + tov[i * 3] + tov[i * 3 + 1] + tov[i * 3 + 2];
                cw[i] = u8::from(zn[i] < 0.0);
            }
            ncheck = 0;
            for j in 0..m {
                let mut sy = 0;
                for i in 0..self.nrw[j] as usize {
                    sy ^= cw[self.nm[j * w + i] as usize - 1];
                }
                ncheck += sy as usize;
            }
            if ncheck == 0 || it == iters {
                break;
            }
            for j in 0..m {
                for i in 0..self.nrw[j] as usize {
                    let b = self.nm[j * w + i] as usize - 1;
                    let mut v: f32 = zn[b];
                    for k in 0..3 {
                        if self.mn[b * 3 + k] as usize == j + 1 {
                            v -= tov[b * 3 + k];
                        }
                    }
                    toc[j * w + i] = (0.5 * v.clamp(-30.0, 30.0)).tanh();
                }
            }
            for b in 0..n {
                for k in 0..3 {
                    let j = self.mn[b * 3 + k] as usize - 1;
                    let mut prod = 1f32;
                    for i in 0..self.nrw[j] as usize {
                        if self.nm[j * w + i] as usize - 1 != b {
                            prod *= toc[j * w + i];
                        }
                    }
                    tov[b * 3 + k] = 2.0 * prod.clamp(-0.999_999, 0.999_999).atanh();
                }
            }
        }
        ncheck
    }

    /// Ordered-statistics decoding of order 0 .. 2: the 24 nearest candidates are checked with `check` (the CRC), nearest first.
    pub fn osd(
        &self,
        llr: &[f32],
        order: usize,
        cw: &mut [u8],
        check: &dyn Fn(&[u8]) -> bool,
    ) -> bool {
        const WW: usize = 4;
        type Row = [u64; WW];
        let (n, k, m) = (self.n, self.k, self.n - self.k);
        let getb = |r: &Row, i: usize| (r[i / 64] >> (i % 64)) & 1 != 0;
        let mut g: Vec<Row> = vec![[0; WW]; k];
        for j in 0..k {
            g[j][j / 64] ^= 1 << (j % 64);
            for i in 0..m {
                if self.gen_bit(i, j) != 0 {
                    g[j][(k + i) / 64] ^= 1 << ((k + i) % 64);
                }
            }
        }
        let mut idx: Vec<usize> = (0..n).collect();
        idx.sort_by(|&a, &b| {
            llr[b]
                .abs()
                .partial_cmp(&llr[a].abs())
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let mut piv = vec![0usize; k];
        let mut used = vec![false; k];
        let mut found = 0;
        for &c in &idx {
            if found >= k {
                break;
            }
            let Some(r) = (0..k).find(|&i| !used[i] && getb(&g[i], c)) else {
                continue;
            };
            used[r] = true;
            piv[r] = c;
            found += 1;
            let pr = g[r];
            for i in 0..k {
                if i != r && getb(&g[i], c) {
                    for q in 0..WW {
                        g[i][q] ^= pr[q];
                    }
                }
            }
        }
        if found < k {
            return false;
        }
        let mut hard: Row = [0; WW];
        for i in 0..n {
            if llr[i] > 0.0 {
                hard[i / 64] ^= 1 << (i % 64);
            }
        }
        let mut base: Row = [0; WW];
        for r in 0..k {
            if getb(&hard, piv[r]) {
                for q in 0..WW {
                    base[q] ^= g[r][q];
                }
            }
        }
        let dist = |c: &Row| -> f32 {
            let mut d = 0.0;
            for q in 0..WW {
                let mut x = c[q] ^ hard[q];
                while x != 0 {
                    let i = q * 64 + x.trailing_zeros() as usize;
                    x &= x - 1;
                    if i < n {
                        d += llr[i].abs();
                    }
                }
            }
            d
        };
        let mut best: Vec<(f32, Option<usize>, Option<usize>)> = Vec::with_capacity(25);
        let mut consider = |d: f32, a: Option<usize>, b: Option<usize>| {
            if best.len() < 24 {
                best.push((d, a, b));
                if best.len() == 24 {
                    best.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
                }
            } else if d < best[23].0 {
                best[23] = (d, a, b);
                let mut i = 23;
                while i > 0 && best[i].0 < best[i - 1].0 {
                    best.swap(i, i - 1);
                    i -= 1;
                }
            }
        };
        consider(dist(&base), None, None);
        if order >= 1 {
            for a in 0..k {
                let mut c = base;
                for q in 0..WW {
                    c[q] ^= g[a][q];
                }
                consider(dist(&c), Some(a), None);
                if order >= 2 {
                    for b in a + 1..k {
                        let mut c2 = c;
                        for q in 0..WW {
                            c2[q] ^= g[b][q];
                        }
                        consider(dist(&c2), Some(a), Some(b));
                    }
                }
            }
        }
        best.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
        for (_, a, b) in best {
            let mut c = base;
            for r in [a, b].into_iter().flatten() {
                for q in 0..WW {
                    c[q] ^= g[r][q];
                }
            }
            for i in 0..n {
                cw[i] = u8::from(getb(&c, i));
            }
            if check(cw) {
                return true;
            }
        }
        false
    }
}

/// CRC-24 of WSJT-X (get_crc24.f90): the remainder over `len` bits (0 = good when the CRC is included).
pub fn crc24(mc: &[u8], len: usize) -> u32 {
    const P: [u8; 25] = [
        1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 1, 0, 1, 1, 0, 1, 1,
    ];
    if len < 25 || mc.len() < len {
        return u32::MAX;
    }
    let mut r = [0u8; 25];
    r.copy_from_slice(&mc[..25]);
    for i in 0..=len - 25 {
        r[24] = mc[i + 24];
        let f = r[0];
        for k in 0..25 {
            r[k] = (r[k] + f * P[k]) & 1;
        }
        let first = r[0];
        for k in 0..24 {
            r[k] = r[k + 1];
        }
        r[24] = first;
    }
    r[..24].iter().fold(0u32, |v, &b| (v << 1) | u32::from(b))
}

/// The 13-bit CRC of MSK144 (boost augmented_crc<13, 0x15D7>) of the 77 message bits followed by zeros up to 96 bits.
pub fn crc13(bits77: &[u8]) -> u32 {
    let mut reg = 0u32;
    for i in 0..96 {
        let bit = if i < 77 { u32::from(bits77[i] & 1) } else { 0 };
        let top = (reg >> 12) & 1;
        reg = ((reg << 1) | bit) & 0x1FFF;
        if top != 0 {
            reg ^= 0x15D7;
        }
    }
    reg
}
