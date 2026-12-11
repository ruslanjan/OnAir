// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The polar code of the NR downlink control channels (38.212 5.3.1 code construction and encoding, 5.4.1 rate
//! matching) and a CRC-aided successive-cancellation list decoder.

use crate::fec::Bits;

/// 38.212 Table 5.3.1.1-1: the input interleaver pattern, K_IL_max = 164.
const PI_IL_MAX: [usize; 164] = [
    0, 2, 4, 7, 9, 14, 19, 20, 24, 25, 26, 28, 31, 34, 42, 45, 49, 50, 51, 53, 54, 56, 58, 59, 61,
    62, 65, 66, 67, 69, 70, 71, 72, 76, 77, 81, 82, 83, 87, 88, 89, 91, 93, 95, 98, 101, 104, 106,
    108, 110, 111, 113, 115, 118, 119, 120, 122, 123, 126, 127, 129, 132, 134, 138, 139, 140, 1, 3,
    5, 8, 10, 15, 21, 27, 29, 32, 35, 43, 46, 52, 55, 57, 60, 63, 68, 73, 78, 84, 90, 92, 94, 96,
    99, 102, 105, 107, 109, 112, 114, 116, 121, 124, 128, 130, 133, 135, 141, 6, 11, 16, 22, 30,
    33, 36, 44, 47, 64, 74, 79, 85, 97, 100, 103, 117, 125, 131, 136, 142, 12, 17, 23, 37, 48, 75,
    80, 86, 137, 143, 13, 18, 38, 144, 39, 145, 40, 146, 41, 147, 148, 149, 150, 151, 152, 153,
    154, 155, 156, 157, 158, 159, 160, 161, 162, 163,
];

/// 38.212 Table 5.4.1.1-1: the sub-block interleaver pattern.
const SUBBLOCK_P: [usize; 32] = [
    0, 1, 2, 4, 3, 5, 6, 7, 8, 16, 9, 17, 10, 18, 11, 19, 12, 20, 13, 21, 14, 22, 15, 23, 24, 25,
    26, 28, 27, 29, 30, 31,
];

/// 38.212 Table 5.3.1.2-1: the polar sequence Q, ascending reliability, restricted to N = 512 (downlink n_max = 9).
const Q512: [u16; 512] = [
    0, 1, 2, 4, 8, 16, 32, 3, 5, 64, 9, 6, 17, 10, 18, 128, 12, 33, 65, 20, 256, 34, 24, 36, 7,
    129, 66, 11, 40, 68, 130, 19, 13, 48, 14, 72, 257, 21, 132, 35, 258, 26, 80, 37, 25, 22, 136,
    260, 264, 38, 96, 67, 41, 144, 28, 69, 42, 49, 74, 272, 160, 288, 192, 70, 44, 131, 81, 50, 73,
    15, 320, 133, 52, 23, 134, 384, 76, 137, 82, 56, 27, 97, 39, 259, 84, 138, 145, 261, 29, 43,
    98, 88, 140, 30, 146, 71, 262, 265, 161, 45, 100, 51, 148, 46, 75, 266, 273, 104, 162, 53, 193,
    152, 77, 164, 268, 274, 54, 83, 57, 112, 135, 78, 289, 194, 85, 276, 58, 168, 139, 99, 86, 60,
    280, 89, 290, 196, 141, 101, 147, 176, 142, 321, 31, 200, 90, 292, 322, 263, 149, 102, 105,
    304, 296, 163, 92, 47, 267, 385, 324, 208, 386, 150, 153, 165, 106, 55, 328, 113, 154, 79, 269,
    108, 224, 166, 195, 270, 275, 291, 59, 169, 114, 277, 156, 87, 197, 116, 170, 61, 281, 278,
    177, 293, 388, 91, 198, 172, 120, 201, 336, 62, 282, 143, 103, 178, 294, 93, 202, 323, 392,
    297, 107, 180, 151, 209, 284, 94, 204, 298, 400, 352, 325, 155, 210, 305, 300, 109, 184, 115,
    167, 225, 326, 306, 157, 329, 110, 117, 212, 171, 330, 226, 387, 308, 216, 416, 271, 279, 158,
    337, 118, 332, 389, 173, 121, 199, 179, 228, 338, 312, 390, 174, 393, 283, 122, 448, 353, 203,
    63, 340, 394, 181, 295, 285, 232, 124, 205, 182, 286, 299, 354, 211, 401, 185, 396, 344, 240,
    206, 95, 327, 402, 356, 307, 301, 417, 213, 186, 404, 227, 418, 302, 360, 111, 331, 214, 309,
    188, 449, 217, 408, 229, 159, 420, 310, 333, 119, 339, 218, 368, 230, 391, 313, 450, 334, 233,
    175, 123, 341, 220, 314, 424, 395, 355, 287, 183, 234, 125, 342, 316, 241, 345, 452, 397, 403,
    207, 432, 357, 187, 236, 126, 242, 398, 346, 456, 358, 405, 303, 244, 189, 361, 215, 348, 419,
    406, 464, 362, 409, 219, 311, 421, 410, 231, 248, 369, 190, 364, 335, 480, 315, 221, 370, 422,
    425, 451, 235, 412, 343, 372, 317, 222, 426, 453, 237, 433, 347, 243, 454, 318, 376, 428, 238,
    359, 457, 399, 434, 349, 245, 458, 363, 127, 191, 407, 436, 465, 246, 350, 460, 249, 411, 365,
    440, 374, 423, 466, 250, 371, 481, 413, 366, 468, 429, 252, 373, 482, 427, 414, 223, 472, 455,
    377, 435, 319, 484, 430, 488, 239, 378, 459, 437, 380, 461, 496, 351, 467, 438, 251, 462, 442,
    441, 469, 247, 367, 253, 375, 444, 470, 483, 415, 485, 473, 474, 254, 379, 431, 489, 486, 476,
    439, 490, 463, 381, 497, 492, 443, 382, 498, 445, 471, 500, 446, 475, 487, 504, 255, 477, 491,
    478, 383, 493, 499, 502, 494, 501, 447, 505, 506, 479, 508, 495, 503, 507, 509, 510, 511,
];

pub struct PolarCode {
    pub k: usize,
    pub e: usize,
    pub n_size: usize,
    pub n: usize,
    /// N entries: true = frozen.
    pub frozen: Vec<bool>,
    /// The K information positions, ascending.
    pub info: Vec<usize>,
    /// Sub-block interleaver: y(n) = d(J(n)).
    pub j: Vec<usize>,
    /// Input interleaver: c'(k) = c(pil(k)).
    pub pil: Vec<usize>,
}

fn ceil_log2(v: f64) -> usize {
    let mut n = 0;
    while ((1u64 << n) as f64) < v {
        n += 1;
    }
    n
}

impl PolarCode {
    pub fn new(k: usize, e: usize, n_max: usize, iil: bool) -> PolarCode {
        let le = ceil_log2(e as f64);
        let mut n1 = le;
        if le >= 1
            && (e as f64) <= 9.0 / 8.0 * (1u64 << (le - 1)) as f64
            && (k as f64) / (e as f64) < 9.0 / 16.0
        {
            n1 = le - 1;
        }
        let n2 = ceil_log2(k as f64 * 8.0);
        let n = n1.min(n2).min(n_max).max(5);
        let nn = 1usize << n;
        let j: Vec<usize> = (0..nn)
            .map(|i| SUBBLOCK_P[32 * i / nn] * (nn / 32) + i % (nn / 32))
            .collect();
        let mut ftmp = vec![false; nn];
        if e < nn {
            if (k as f64) / (e as f64) <= 7.0 / 16.0 {
                for &x in &j[..nn - e] {
                    ftmp[x] = true;
                }
                let t = if e >= 3 * nn / 4 {
                    (3.0 * nn as f64 / 4.0 - e as f64 / 2.0).ceil()
                } else {
                    (9.0 * nn as f64 / 16.0 - e as f64 / 4.0).ceil()
                };
                for f in ftmp.iter_mut().take((t.max(0.0) as usize).min(nn)) {
                    *f = true;
                }
            } else {
                for &x in &j[e..nn] {
                    ftmp[x] = true;
                }
            }
        }
        let mut frozen = vec![true; nn];
        let mut need = k;
        for &q in Q512.iter().rev() {
            if need == 0 {
                break;
            }
            let q = q as usize;
            if q >= nn || ftmp[q] {
                continue;
            }
            frozen[q] = false;
            need -= 1;
        }
        let info: Vec<usize> = (0..nn).filter(|&i| !frozen[i]).collect();
        let pil: Vec<usize> = if iil {
            PI_IL_MAX
                .iter()
                .filter(|&&m| m + k >= 164)
                .take(k)
                .map(|&m| m + k - 164)
                .collect()
        } else {
            (0..k).collect()
        };
        PolarCode {
            k,
            e,
            n_size: nn,
            n,
            frozen,
            info,
            j,
            pil,
        }
    }

    /// K bits (CRC included) to the N coded bits d.
    pub fn encode(&self, c: &[u8]) -> Bits {
        let mut u = vec![0u8; self.n_size];
        for kk in 0..self.k.min(self.info.len()) {
            u[self.info[kk]] = c[self.pil[kk]];
        }
        let nn = self.n_size;
        let mut h = 1;
        while h < nn {
            for i in (0..nn).step_by(2 * h) {
                for jj in i..i + h {
                    u[jj] ^= u[jj + h];
                }
            }
            h <<= 1;
        }
        u
    }

    fn puncturing(&self) -> bool {
        (self.k as f64) / (self.e as f64) <= 7.0 / 16.0
    }

    /// N to E bits (repetition, puncturing or shortening).
    pub fn rate_match(&self, d: &[u8]) -> Bits {
        let (nn, e) = (self.n_size, self.e);
        let y: Vec<u8> = (0..nn).map(|i| d[self.j[i]]).collect();
        if e >= nn {
            (0..e).map(|k| y[k % nn]).collect()
        } else if self.puncturing() {
            (0..e).map(|k| y[k + nn - e]).collect()
        } else {
            y[..e].to_vec()
        }
    }

    /// E LLRs to N LLRs (positive = 0).
    pub fn rate_recover(&self, e: &[f32]) -> Vec<f32> {
        let (nn, el) = (self.n_size, self.e);
        let mut y = vec![0f32; nn];
        if el >= nn {
            for k in 0..el {
                y[k % nn] += e[k];
            }
        } else if self.puncturing() {
            y[nn - el..].copy_from_slice(&e[..el]);
        } else {
            y[..el].copy_from_slice(&e[..el]);
            for v in &mut y[el..] {
                *v = 1e4;
            }
        }
        let mut d = vec![0f32; nn];
        for i in 0..nn {
            d[self.j[i]] = y[i];
        }
        d
    }

    /// CRC-aided successive-cancellation list decoding with list size `l`: the candidates in path-metric order, the
    /// first whose `check` passes (K bits, de-interleaved).
    pub fn decode(&self, llr: &[f32], l: usize, check: &dyn Fn(&[u8]) -> bool) -> Option<Bits> {
        let (nn, n) = (self.n_size, self.n);
        if llr.len() < nn || l == 0 {
            return None;
        }
        let off = |s: usize| (1usize << s) - 1;
        let mut paths = vec![Path {
            a: vec![0f32; 2 * nn],
            bl: vec![0u8; 2 * nn],
            u: Vec::with_capacity(nn),
            pm: 0.0,
        }];
        paths[0].a[nn - 1..2 * nn - 1].copy_from_slice(&llr[..nn]);
        let mut v = Vec::with_capacity(nn);
        let mut w = Vec::with_capacity(nn);
        for i in 0..nn {
            let top = if i == 0 {
                n
            } else {
                i.trailing_zeros() as usize + 1
            };
            for p in paths.iter_mut() {
                for s in (1..=top).rev() {
                    let h = 1 << (s - 1);
                    let (lo, hi) = p.a.split_at_mut(off(s));
                    let a = &hi[..2 * h];
                    let b = &mut lo[off(s - 1)..off(s - 1) + h];
                    if (i >> (s - 1)) & 1 == 0 {
                        for jj in 0..h {
                            b[jj] = f_min(a[jj], a[jj + h]);
                        }
                    } else {
                        let uu = &p.bl[off(s - 1)..off(s - 1) + h];
                        for jj in 0..h {
                            b[jj] = if uu[jj] != 0 {
                                a[jj + h] - a[jj]
                            } else {
                                a[jj + h] + a[jj]
                            };
                        }
                    }
                }
            }
            let mut commit = |p: &mut Path, bit: u8| {
                p.u.push(bit);
                v.clear();
                v.push(bit);
                for s in 1..=n {
                    let h = 1 << (s - 1);
                    let o = off(s - 1);
                    if (i >> (s - 1)) & 1 == 0 {
                        p.bl[o..o + v.len()].copy_from_slice(&v);
                        break;
                    }
                    w.clear();
                    w.resize(2 * h, 0);
                    for jj in 0..h {
                        w[jj] = p.bl[o + jj] ^ v[jj];
                        w[jj + h] = v[jj];
                    }
                    std::mem::swap(&mut v, &mut w);
                }
            };
            if self.frozen[i] {
                for p in paths.iter_mut() {
                    let x = p.a[0];
                    if x < 0.0 {
                        p.pm -= x;
                    }
                    commit(p, 0);
                }
                continue;
            }
            let mut c: Vec<(f32, usize, u8)> = Vec::with_capacity(paths.len() * 2);
            for (k, p) in paths.iter().enumerate() {
                let x = if p.a[0].is_finite() { p.a[0] } else { 0.0 };
                c.push((p.pm + if x < 0.0 { -x } else { 0.0 }, k, 0));
                c.push((p.pm + if x > 0.0 { x } else { 0.0 }, k, 1));
            }
            c.sort_by(|x, y| x.0.total_cmp(&y.0));
            c.truncate(l);
            let mut next = Vec::with_capacity(c.len());
            for &(pm, k, bit) in &c {
                let mut p = paths[k].clone();
                p.pm = pm;
                commit(&mut p, bit);
                next.push(p);
            }
            paths = next;
        }
        paths.sort_by(|x, y| x.pm.total_cmp(&y.pm));
        for p in &paths {
            let mut cc = vec![0u8; self.k];
            for kk in 0..self.k {
                cc[self.pil[kk]] = p.u[self.info[kk]];
            }
            if check(&cc) {
                return Some(cc);
            }
        }
        None
    }
}

#[derive(Clone)]
struct Path {
    a: Vec<f32>,
    bl: Vec<u8>,
    u: Vec<u8>,
    pm: f32,
}

#[inline]
fn f_min(a: f32, b: f32) -> f32 {
    let m = a.abs().min(b.abs());
    if (a < 0.0) != (b < 0.0) { -m } else { m }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fec::{CRC24C, append_crc, check_crc};

    #[test]
    fn pbch_code_round_trip() {
        let pc = PolarCode::new(56, 864, 9, true);
        assert_eq!(pc.n_size, 512);
        assert_eq!(pc.info.len(), 56);
        let mut rng = crate::util::Rng::new(3);
        let mut c: Bits = (0..32).map(|_| (rng.next_u32() & 1) as u8).collect();
        append_crc(&mut c, CRC24C, 24, 0);
        let e = pc.rate_match(&pc.encode(&c));
        // noisy BPSK at about 0 dB Es/N0
        let llr: Vec<f32> = e
            .iter()
            .map(|&b| (if b != 0 { -1.0 } else { 1.0 }) + 0.9 * rng.gauss() as f32)
            .collect();
        let d = pc.rate_recover(&llr);
        let chk = |b: &[u8]| check_crc(b, CRC24C, 24, 0);
        assert_eq!(pc.decode(&d, 8, &chk), Some(c));
    }
}
