// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Shared 3G-ALE pieces: 8-PSK, Walsh chips, the interleaver of C.5.1.2, the convolutional codes and their Viterbi
//! decoder, the CRCs of C.4.12, the square-root raised cosine filter, the modulator and the receive front.

use onair_core::Complex32;
use std::f64::consts::PI;

pub type Cf = Complex32;
pub const FS: f64 = 24_000.0;
pub const BAUD: f64 = 2400.0;
pub const CARRIER: f64 = 1800.0;
pub const SPS: usize = 10;

pub fn psk8(n: u8) -> Cf {
    let a = (n & 7) as f64 * PI / 4.0;
    Cf::new(a.cos() as f32, a.sin() as f32)
}

#[inline]
pub fn par(v: u32) -> u32 {
    v.count_ones() & 1
}

/// Tables C-VIII (16-ary) and C-XVIII (4-ary, j < 4): chip j of row n, 0 or 4.
#[inline]
pub fn walsh_chip(n: u32, j: u32) -> u8 {
    if par(n & j) != 0 { 4 } else { 0 }
}

/// C.5.1.2: for each fetch position, the stuffed bit index.
pub fn ilv_order(
    r: i32,
    c: i32,
    irs: i32,
    ics: i32,
    dirs: i32,
    dics: i32,
    irf: i32,
    icf: i32,
    dirf: i32,
    dicf: i32,
) -> Vec<i32> {
    let md = |a: i32, m: i32| a.rem_euclid(m);
    let n = (r * c) as usize;
    let mut m = vec![-1i32; n];
    let (mut rs, mut cs) = (0, 0);
    let mut s = 0;
    while s < r * c {
        m[(rs * c + cs) as usize] = s;
        s += 1;
        cs = md(
            if s % r == 0 {
                cs + ics + dics
            } else {
                cs + ics
            },
            c,
        );
        rs = md(
            if s % c == 0 {
                rs + irs + dirs
            } else {
                rs + irs
            },
            r,
        );
    }
    let mut out = Vec::with_capacity(n);
    let (mut rf, mut cf) = (0, 0);
    let mut f = 0;
    while f < r * c {
        out.push(m[(rf * c + cf) as usize]);
        f += 1;
        cf = md(
            if f % r == 0 {
                cf + icf + dicf
            } else {
                cf + icf
            },
            c,
        );
        rf = md(
            if f % c == 0 {
                rf + irf + dirf
            } else {
                rf + irf
            },
            r,
        );
    }
    out
}

/// A convolutional code: the register holds the oldest bit in bit 0 and the newest input in bit K-1.
pub struct Code {
    pub k: u32,
    pub n: usize,
    pub g: [u32; 4],
}

/// BW0 and BW3 (figure C-14): K = 7, rate 1/2.
pub const CODE7: Code = Code {
    k: 7,
    n: 2,
    g: [0x5B, 0x79, 0, 0],
};
/// BW1 (figure C-8): K = 9, rate 1/3.
pub const CODE9: Code = Code {
    k: 9,
    n: 3,
    g: [0x1C9, 0x1B3, 0x16F, 0],
};
/// BW2 (figure C-11): K = 8, rate 1/4.
pub const CODE8: Code = Code {
    k: 8,
    n: 4,
    g: [0x9D, 0xBD, 0xCB, 0xEF],
};

pub fn conv_encode(c: &Code, inp: &[u8], tail_biting: bool) -> Vec<u8> {
    let mut r = 0u32;
    let k1 = (c.k - 1) as usize;
    if tail_biting && inp.len() >= k1 {
        for &u in &inp[inp.len() - k1..] {
            r = (r >> 1) | (((u & 1) as u32) << (c.k - 1));
        }
    }
    let mut out = Vec::with_capacity(inp.len() * c.n);
    for &u in inp {
        r = (r >> 1) | (((u & 1) as u32) << (c.k - 1));
        for j in 0..c.n {
            out.push(par(r & c.g[j]) as u8);
        }
    }
    out
}

/// Soft input: n values per step, positive favours 0, 0 erased. Terminated: from and to state 0. Tail-biting: three
/// rounds, the middle one kept.
pub fn viterbi(c: &Code, soft: &[f32], tail_biting: bool) -> Vec<u8> {
    let k = c.k as usize;
    let n = c.n;
    let s_n = 1usize << (k - 1);
    let nn = soft.len() / n;
    if nn == 0 {
        return Vec::new();
    }
    let steps = if tail_biting { 3 * nn } else { nn };
    let mut ob = vec![0u8; 2 * s_n];
    for ps in 0..s_n {
        for u in 0..2 {
            let r = ps as u32 | ((u as u32) << (k - 1));
            let mut m = 0u8;
            for j in 0..n {
                m |= (par(r & c.g[j]) as u8) << j;
            }
            ob[(ps << 1) | u] = m;
        }
    }
    let mut m = vec![if tail_biting { 0.0f32 } else { -1e30 }; s_n];
    if !tail_biting {
        m[0] = 0.0;
    }
    let mut nm = vec![0.0f32; s_n];
    let mut dec = vec![0u8; steps * s_n];
    let mut bm = [0.0f32; 16];
    for t in 0..steps {
        let s = &soft[(t % nn) * n..(t % nn) * n + n];
        for (o, b) in bm.iter_mut().enumerate().take(1 << n) {
            let mut v = 0.0;
            for j in 0..n {
                let x = if s[j].is_finite() { s[j] } else { 0.0 };
                v += if (o >> j) & 1 == 1 { -x } else { x };
            }
            *b = v;
        }
        let mut best = -1e30f32;
        for ns in 0..s_n {
            let u = ns >> (k - 2);
            let p0 = (ns << 1) & (s_n - 1);
            let p1 = p0 | 1;
            let a = m[p0] + bm[ob[(p0 << 1) | u] as usize];
            let b = m[p1] + bm[ob[(p1 << 1) | u] as usize];
            if b > a {
                nm[ns] = b;
                dec[t * s_n + ns] = 1;
            } else {
                nm[ns] = a;
                dec[t * s_n + ns] = 0;
            }
            best = best.max(nm[ns]);
        }
        for i in 0..s_n {
            m[i] = nm[i] - best;
        }
    }
    let mut ns = 0usize;
    if tail_biting {
        for i in 1..s_n {
            if m[i] > m[ns] {
                ns = i;
            }
        }
    }
    let mut bits = vec![0u8; steps];
    for t in (0..steps).rev() {
        bits[t] = (ns >> (k - 2)) as u8;
        ns = ((ns << 1) & (s_n - 1)) | dec[t * s_n + ns] as usize;
    }
    if tail_biting {
        bits[nn..2 * nn].to_vec()
    } else {
        bits
    }
}

/// C.4.12 CRC over bits (first bit first), K = 4 .. 32 with the polynomial's terms below x^K as a mask.
pub fn crc_bits(bits: &[u8], poly: u32, k: u32) -> u32 {
    let top = 1u32 << (k - 1);
    let mask = if k >= 32 { u32::MAX } else { (1u32 << k) - 1 };
    let mut r = 0u32;
    for &b in bits {
        let fb = (b as u32 & 1) ^ u32::from(r & top != 0);
        r = (r << 1) & mask;
        if fb != 0 {
            r ^= poly;
        }
    }
    r & mask
}
pub const CRC12: u32 = 0xBCF;
pub const CRC16: u32 = 0x897B;
pub const CRC32: u32 = 0x04C1_1DB7;

pub fn put_bits(b: &mut Vec<u8>, v: u64, n: u32) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}
pub fn get_bits(b: &[u8], at: usize, n: usize) -> u64 {
    b[at..at + n].iter().fold(0u64, |v, &x| (v << 1) | x as u64)
}
pub fn bits_of(v: u64, n: u32) -> Vec<u8> {
    let mut b = Vec::new();
    put_bits(&mut b, v, n);
    b
}

/// Square-root raised cosine, roll-off 0.35, 121 taps, unit energy.
pub fn rrc() -> Vec<f32> {
    let half = 60i32;
    let b = 0.35;
    let mut h = Vec::with_capacity(121);
    let mut e = 0.0;
    for i in -half..=half {
        let t = i as f64 / SPS as f64;
        let v = if i == 0 {
            1.0 - b + 4.0 * b / PI
        } else if ((4.0 * b * t).abs() - 1.0).abs() < 1e-9 {
            b / 2f64.sqrt()
                * ((1.0 + 2.0 / PI) * (PI / (4.0 * b)).sin()
                    + (1.0 - 2.0 / PI) * (PI / (4.0 * b)).cos())
        } else {
            ((PI * t * (1.0 - b)).sin() + 4.0 * b * t * (PI * t * (1.0 + b)).cos())
                / (PI * t * (1.0 - 16.0 * b * b * t * t))
        };
        h.push(v);
        e += v * v;
    }
    h.iter().map(|v| (v / e.sqrt()) as f32).collect()
}

/// C.5.1.8: 8-PSK on 1800 Hz at 2400 Bd, 24 kHz complex.
pub fn modulate(sy: &[u8], lead_sec: f64, tail_sec: f64) -> Vec<Cf> {
    let pts: Vec<Cf> = sy.iter().map(|&v| psk8(v)).collect();
    modulate_points(&pts, lead_sec, tail_sec)
}

/// Any constellation points at 2400 Bd, root raised cosine, on 1800 Hz, 24 kHz complex.
pub fn modulate_points(sy: &[Cf], lead_sec: f64, tail_sec: f64) -> Vec<Cf> {
    let h = rrc();
    let lead = (lead_sec * FS) as usize;
    let tail = (tail_sec * FS) as usize;
    let mut out = vec![Cf::default(); lead + sy.len() * SPS + h.len() + tail];
    for (s, &v) in sy.iter().enumerate() {
        for (k, &hk) in h.iter().enumerate() {
            out[lead + s * SPS + k] += v * hk;
        }
    }
    let w = 2.0 * PI * CARRIER / FS;
    let mut ph = 0.0f64;
    for v in out.iter_mut() {
        *v *= Cf::new(ph.cos() as f32, ph.sin() as f32) * 3.16;
        ph += w;
        if ph > PI {
            ph -= 2.0 * PI;
        }
    }
    out
}

/// The receive front: the 1800 Hz sub-carrier to 0 Hz and the matched filter, at 24 kHz.
pub struct Front {
    h: Vec<f32>,
    hist: Vec<Cf>,
    hpos: usize,
    nco: f64,
}

impl Default for Front {
    fn default() -> Self {
        Self::new()
    }
}

impl Front {
    pub fn new() -> Self {
        let h = rrc();
        Front {
            hist: vec![Cf::default(); h.len()],
            h,
            hpos: 0,
            nco: 0.0,
        }
    }
    pub fn process(&mut self, x: &[Cf], out: &mut Vec<Cf>) {
        let w = -2.0 * PI * CARRIER / FS;
        let l = self.h.len();
        for &v in x {
            let v = if v.re.is_finite() && v.im.is_finite() && v.norm_sqr() < 1e12 {
                v
            } else {
                Cf::default()
            };
            self.hist[self.hpos] = v * Cf::new(self.nco.cos() as f32, self.nco.sin() as f32);
            self.nco += w;
            if self.nco < -PI {
                self.nco += 2.0 * PI;
            }
            let mut acc = Cf::default();
            let mut j = self.hpos;
            for k in 0..l {
                acc += self.hist[j] * self.h[k];
                j = if j == 0 { l - 1 } else { j - 1 };
            }
            self.hpos = (self.hpos + 1) % l;
            out.push(acc);
        }
    }
}

/// Bytes as quoted text when nearly all are printable, else hex (at most 64 bytes).
pub fn bytes_text(d: &[u8]) -> String {
    let printable = d
        .iter()
        .filter(|&&c| (32..127).contains(&c) || c == b'\n' || c == b'\r' || c == b'\t')
        .count();
    if !d.is_empty() && printable * 10 >= d.len() * 9 {
        let s: String = d
            .iter()
            .map(|&c| match c {
                32..=126 => c as char,
                b'\n' => '\n',
                _ => ' ',
            })
            .collect();
        return format!("\"{s}\"");
    }
    let mut s: Vec<String> = d.iter().take(64).map(|b| format!("{b:02X}")).collect();
    if d.len() > 64 {
        s.push("...".into());
    }
    s.join(" ")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_roundtrip() {
        let mut rng = onair_mode_hfutil::common::Rng::new(2);
        for (c, tb) in [
            (&CODE7, true),
            (&CODE9, true),
            (&CODE8, false),
            (&CODE7, false),
        ] {
            let mut d: Vec<u8> = (0..60).map(|_| (rng.next_u64() & 1) as u8).collect();
            if !tb {
                d.extend([0u8; 8]);
            }
            let e = conv_encode(c, &d, tb);
            let mut soft: Vec<f32> = e.iter().map(|&b| if b != 0 { -1.0 } else { 1.0 }).collect();
            soft[5] = -soft[5];
            soft[33] = -soft[33];
            assert_eq!(viterbi(c, &soft, tb), d, "K {}", c.k);
        }
    }
}
