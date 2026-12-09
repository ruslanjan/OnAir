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

mod tab;

pub use tab::*;

#[cfg(test)]
mod tests;
