// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! CRC-14 and the (174,91) LDPC code of FT8 / FT4 / FT2 (belief propagation and ordered-statistics decoding), and the
//! other LDPC codes of WSJT-X: (240,101) of FST4, (240,74) of FST4W, (128,90) of MSK144, with CRC-24 and CRC-13.
//! Port of core/src/hfdig/hfdig_ftx_tables.cpp and the LDPC part of hfdig_wsjt.cpp (after WSJT-X, K1JT et al., GPL-3).
//! Convention everywhere: llr > 0 means the bit is 1.

use crate::tables::*;

pub const N: usize = 174;
pub const K: usize = 91;
pub const M: usize = 83;

/// CRC-14 (polynomial 0x2757) of the 77 message bits, as WSJT-X (augmented, over 82 bits).
pub fn crc14(bits77: &[u8]) -> u16 {
    let mut r: u32 = 0;
    for i in 0..96 {
        let inp = if i < 77 { u32::from(bits77[i] & 1) } else { 0 };
        let top = (r >> 13) & 1;
        r = ((r << 1) | inp) & 0x3FFF;
        if top != 0 {
            r ^= 0x2757;
        }
    }
    r as u16
}

fn gen174(r: usize, j: usize) -> u8 {
    (LDPC174_GEN[r * 12 + j / 8] >> (7 - j % 8)) & 1
}

/// 77 message bits -> the 174-bit codeword: message, CRC-14, 83 parity bits.
pub fn encode174(bits77: &[u8]) -> [u8; N] {
    let mut cw = [0u8; N];
    for i in 0..77 {
        cw[i] = bits77[i] & 1;
    }
    let c = crc14(bits77);
    for i in 0..14 {
        cw[77 + i] = ((c >> (13 - i)) & 1) as u8;
    }
    for r in 0..M {
        let mut s = 0;
        for j in 0..K {
            s ^= gen174(r, j) & cw[j];
        }
        cw[K + r] = s;
    }
    cw
}

pub fn check_crc14(cw: &[u8]) -> bool {
    let mut got: u16 = 0;
    for i in 0..14 {
        got = (got << 1) | u16::from(cw[77 + i]);
    }
    crc14(cw) == got
}

struct Edges {
    deg: [u8; M],
    n: [[u8; 7]; M],
    j: [[u8; 7]; M],
}

fn edges() -> &'static Edges {
    use std::sync::OnceLock;
    static E: OnceLock<Edges> = OnceLock::new();
    E.get_or_init(|| {
        let mut e = Edges {
            deg: [0; M],
            n: [[0; 7]; M],
            j: [[0; 7]; M],
        };
        for m in 0..M {
            e.deg[m] = LDPC174_NRW[m];
            for k in 0..LDPC174_NRW[m] as usize {
                let n = LDPC174_NM[m * 7 + k] as usize - 1;
                e.n[m][k] = n as u8;
                for j in 0..3 {
                    if LDPC174_MN[n * 3 + j] as usize == m + 1 {
                        e.j[m][k] = j as u8;
                    }
                }
            }
        }
        e
    })
}

/// Belief propagation (sum-product) of the (174,91) code. Returns the number of parity checks still wrong (0 = a codeword).
pub fn bp174(llr: &[f32], iters: usize, cw: &mut [u8; N]) -> usize {
    let e = edges();
    let mut tov = [[0f32; 3]; N];
    let mut z = [0f32; N];
    let mut cur = [0u8; N];
    let mut best = M + 1;
    for it in 0..=iters {
        for n in 0..N {
            z[n] = llr[n] + tov[n][0] + tov[n][1] + tov[n][2];
            cur[n] = u8::from(z[n] > 0.0);
        }
        let mut err = 0;
        for m in 0..M {
            let mut sx = 0;
            for k in 0..e.deg[m] as usize {
                sx ^= cur[e.n[m][k] as usize];
            }
            err += sx as usize;
        }
        if err < best {
            best = err;
            *cw = cur;
        }
        if err == 0 || it == iters {
            break;
        }
        if it == 10 && err >= 33 {
            break; // a pure noise candidate stays near 40 unsatisfied checks
        }
        for m in 0..M {
            let d = e.deg[m] as usize;
            let mut t = [0f32; 7];
            let mut pre = [1f32; 8];
            let mut suf = [1f32; 8];
            for k in 0..d {
                let n = e.n[m][k] as usize;
                let s = z[n] - tov[n][e.j[m][k] as usize];
                t[k] = (-0.5 * s.clamp(-15.0, 15.0)).tanh();
            }
            for k in 0..d {
                pre[k + 1] = pre[k] * t[k];
            }
            for k in (0..d).rev() {
                suf[k] = suf[k + 1] * t[k];
            }
            for k in 0..d {
                let p = (pre[k] * suf[k + 1]).clamp(-0.999_999, 0.999_999);
                tov[e.n[m][k] as usize][e.j[m][k] as usize] = -2.0 * p.atanh();
            }
        }
    }
    best
}

#[derive(Clone, Copy)]
struct W3([u64; 3]);
impl W3 {
    fn bit(&self, c: usize) -> bool {
        (self.0[c / 64] >> (c % 64)) & 1 != 0
    }
    fn xor(&mut self, o: &W3) {
        for w in 0..3 {
            self.0[w] ^= o.0[w];
        }
    }
}

/// Result of [`osd174`]: the nearest codeword's distance and how much farther the next one is (fractions of the total |llr|).
#[derive(Default, Debug, Clone, Copy)]
pub struct OsdStats {
    pub hard_errors: u32,
    pub dist: f64,
    pub margin: f64,
}

fn gen_rows174() -> &'static [W3; K] {
    use std::sync::OnceLock;
    static G: OnceLock<[W3; K]> = OnceLock::new();
    G.get_or_init(|| {
        let mut g = [W3([0; 3]); K];
        for j in 0..K {
            g[j].0[j / 64] |= 1 << (j % 64);
            for r in 0..M {
                if gen174(r, j) != 0 {
                    g[j].0[(K + r) / 64] |= 1 << ((K + r) % 64);
                }
            }
        }
        g
    })
}

/// Ordered-statistics decoding of the (174,91) code: order 1, plus order 2 on the `n_pair` least reliable basis bits. The nearest
/// codeword wins and only then is its CRC checked. True when it passes the CRC.
pub fn osd174(llr: &[f32], n_pair: usize, cw: &mut [u8; N], st: Option<&mut OsdStats>) -> bool {
    let mut ord: Vec<usize> = (0..N).collect();
    ord.sort_by(|&a, &b| {
        llr[b]
            .abs()
            .partial_cmp(&llr[a].abs())
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let mut g = *gen_rows174();
    let mut piv = [0usize; K];
    let mut np = 0;
    for &c in &ord {
        if np >= K {
            break;
        }
        let Some(row) = (np..K).find(|&r| g[r].bit(c)) else {
            continue;
        };
        g.swap(row, np);
        let p = g[np];
        for r in 0..K {
            if r != np && g[r].bit(c) {
                g[r].xor(&p);
            }
        }
        piv[np] = c;
        np += 1;
    }
    if np < K {
        return false;
    }
    let mut hard = W3([0; 3]);
    for i in 0..N {
        if llr[i] > 0.0 {
            hard.0[i / 64] |= 1 << (i % 64);
        }
    }
    let mut c0 = W3([0; 3]);
    for p in 0..K {
        if hard.bit(piv[p]) {
            c0.xor(&g[p]);
        }
    }
    let dist = |c: &W3| -> f64 {
        let mut d = 0.0;
        for w in 0..3 {
            let mut x = c.0[w] ^ hard.0[w];
            while x != 0 {
                let b = x.trailing_zeros() as usize;
                d += f64::from(llr[w * 64 + b].abs());
                x &= x - 1;
            }
        }
        d
    };
    let mut best = c0;
    let mut d_best = dist(&c0);
    let mut d2 = 1e30;
    let mut consider = |c: W3, best: &mut W3| {
        let d = dist(&c);
        if d < d_best {
            d2 = d_best;
            d_best = d;
            *best = c;
        } else if d < d2 {
            d2 = d;
        }
    };
    for p in 0..K {
        let mut c = c0;
        c.xor(&g[p]);
        consider(c, &mut best);
    }
    let n_pair = n_pair.min(K);
    for a in K - n_pair..K {
        for b in a + 1..K {
            let mut c = c0;
            c.xor(&g[a]);
            c.xor(&g[b]);
            consider(c, &mut best);
        }
    }
    for i in 0..N {
        cw[i] = u8::from(best.bit(i));
    }
    if let Some(st) = st {
        let he: u32 = (0..3).map(|w| (best.0[w] ^ hard.0[w]).count_ones()).sum();
        let tot: f64 = llr[..N].iter().map(|v| f64::from(v.abs())).sum();
        st.hard_errors = he;
        st.dist = d_best / tot.max(1e-30);
        st.margin = (d2 - d_best) / tot.max(1e-30);
    }
    check_crc14(&cw[..])
}

// ---------------------------------------------------------------- the other LDPC codes

/// An LDPC code of WSJT-X: n bits, k message bits, check width w, kb bytes per generator row.
pub struct LdpcTab {
    pub n: usize,
    pub k: usize,
    pub w: usize,
    pub kb: usize,
    pub mn: &'static [u8],
    pub nm: &'static [u8],
    pub nrw: &'static [u8],
    pub generator: &'static [u8],
}

pub static LDPC240_101: LdpcTab = LdpcTab {
    n: 240,
    k: 101,
    w: 6,
    kb: 13,
    mn: &LDPC240_101_MN,
    nm: &LDPC240_101_NM,
    nrw: &LDPC240_101_NRW,
    generator: &LDPC240_101_GEN,
};
pub static LDPC240_74: LdpcTab = LdpcTab {
    n: 240,
    k: 74,
    w: 5,
    kb: 10,
    mn: &LDPC240_74_MN,
    nm: &LDPC240_74_NM,
    nrw: &LDPC240_74_NRW,
    generator: &LDPC240_74_GEN,
};
pub static LDPC128_90: LdpcTab = LdpcTab {
    n: 128,
    k: 90,
    w: 11,
    kb: 12,
    mn: &LDPC128_90_MN,
    nm: &LDPC128_90_NM,
    nrw: &LDPC128_90_NRW,
    generator: &LDPC128_90_GEN,
};

impl LdpcTab {
    fn gen_bit(&self, i: usize, j: usize) -> u8 {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ldpc174_encode_decode() {
        let b = crate::msg77::pack77("CQ K1ABC FN42").unwrap();
        let cw = encode174(&b);
        assert!(check_crc14(&cw));
        let llr: Vec<f32> = cw
            .iter()
            .enumerate()
            .map(|(i, &v)| {
                if i % 17 == 3 {
                    -1.0
                } else if v != 0 {
                    2.0
                } else {
                    -2.0
                }
            })
            .collect();
        // fix the flipped sign for the bits that are 0 (only the 1s were flipped)
        let llr: Vec<f32> = llr
            .iter()
            .zip(cw.iter())
            .enumerate()
            .map(|(i, (&l, &v))| if i % 17 == 3 && v == 0 { 1.0 } else { l })
            .collect();
        let mut out = [0u8; N];
        assert_eq!(bp174(&llr, 40, &mut out), 0);
        assert_eq!(out, cw);
        let mut out2 = [0u8; N];
        assert!(osd174(&llr, 10, &mut out2, None));
        assert_eq!(out2, cw);
    }

    #[test]
    fn other_codes_encode_decode() {
        for t in [&LDPC240_101, &LDPC240_74, &LDPC128_90] {
            let msg: Vec<u8> = (0..t.k).map(|i| ((i * 7 + 3) % 5 == 0) as u8).collect();
            let cw = t.encode(&msg);
            let llr: Vec<f32> = cw
                .iter()
                .enumerate()
                .map(|(i, &v)| {
                    let s = if v != 0 { 3.0 } else { -3.0 };
                    if i % 23 == 5 { -s * 0.3 } else { s }
                })
                .collect();
            let mut out = vec![0u8; t.n];
            assert_eq!(t.bp(&llr, 50, &mut out), 0);
            assert_eq!(out, cw);
            let mut o2 = vec![0u8; t.n];
            let want = cw.clone();
            assert!(t.osd(&llr, 1, &mut o2, &|c: &[u8]| c == want.as_slice()));
        }
    }
}
