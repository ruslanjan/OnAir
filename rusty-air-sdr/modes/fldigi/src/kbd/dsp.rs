// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Parts of the keyboard modems (core/src/hfdig/hfdig_kbd_dsp.h and hfdig_kbd_int.h): the 8000 <-> 11025 Hz rate converter,
//! the sliding DFT bank, the convolutional encoder and soft Viterbi decoder, the block interleaver, the fast Hadamard
//! transform, Gray code and the soft bits of a noncoherent M-FSK symbol. After fldigi (GPL, w1hkj/fldigi:
//! src/filters/viterbi.cxx, src/mfsk/interleave.cxx, src/filters/sfft.cxx), written again in the C++ and here.

use std::f64::consts::PI;

/// Fast Hadamard transform in fldigi's order.
pub fn fht(d: &mut [f32]) {
    let len = d.len();
    let mut step = 1;
    while step < len {
        let mut p = 0;
        while p < len {
            for q in p..p + step {
                let (a, b) = (d[q], d[q + step]);
                d[q] = b + a;
                d[q + step] = b - a;
            }
            p += 2 * step;
        }
        step *= 2;
    }
}

/// Inverse of [`fht`] (up to scale), on integers.
pub fn ifht(d: &mut [i32]) {
    let len = d.len();
    let mut step = len / 2;
    while step > 0 {
        let mut p = 0;
        while p < len {
            for q in p..p + step {
                let (a, b) = (d[q], d[q + step]);
                d[q] = a - b;
                d[q + step] = a + b;
            }
            p += 2 * step;
        }
        step /= 2;
    }
}

pub fn gray_code(b: u32) -> u32 {
    b ^ (b >> 1)
}

pub fn binary_code(mut g: u32) -> u32 {
    let mut s = 16;
    while s > 0 {
        g ^= g >> s;
        s >>= 1;
    }
    g
}

pub fn decay_avg(avg: f64, input: f64, weight: f64) -> f64 {
    avg - avg / weight + input / weight
}

/// Windowed sinc interpolation (Blackman, 48 taps), cutoff 3.8 kHz, for 8000 <-> 11025.
pub struct RateConv {
    step: f64,
    u: f64,
    base: i64,
    tab: Vec<f32>,
    buf: Vec<f32>,
}

const RT: usize = 24;
const RPH: usize = 512;

impl RateConv {
    pub fn new(in_rate: f64, out_rate: f64) -> Self {
        let fcn = 3800.0 / in_rate;
        let mut tab = vec![0.0f32; RPH * 2 * RT];
        for p in 0..RPH {
            let frac = p as f64 / RPH as f64;
            let mut v = [0.0f64; 2 * RT];
            let mut sum = 0.0;
            for (k, vk) in v.iter_mut().enumerate() {
                let d = frac + (RT as f64 - 1.0 - k as f64);
                let w = 0.42
                    + 0.5 * (PI * d / RT as f64).cos()
                    + 0.08 * (2.0 * PI * d / RT as f64).cos();
                let a = 2.0 * PI * fcn * d;
                *vk = (if a.abs() < 1e-9 { 1.0 } else { a.sin() / a }) * w;
                sum += *vk;
            }
            for k in 0..2 * RT {
                tab[p * 2 * RT + k] = (v[k] / sum) as f32;
            }
        }
        RateConv {
            step: in_rate / out_rate,
            u: 0.0,
            base: 0,
            tab,
            buf: Vec::new(),
        }
    }
    pub fn process(&mut self, x: &[f32], out: &mut Vec<f32>) {
        self.buf.extend_from_slice(x);
        let rt = RT as i64;
        loop {
            let fl = self.u.floor() as i64;
            if fl + rt >= self.base + self.buf.len() as i64 {
                break;
            }
            if fl - rt + 1 < self.base {
                self.u += self.step;
                continue;
            }
            let ph = (((self.u - fl as f64) * RPH as f64) as usize).min(RPH - 1);
            let h0 = (fl - rt + 1 - self.base) as usize;
            let h = &self.buf[h0..h0 + 2 * RT];
            let t = &self.tab[ph * 2 * RT..(ph + 1) * 2 * RT];
            let acc: f32 = h.iter().zip(t).map(|(a, b)| a * b).sum();
            out.push(acc);
            self.u += self.step;
        }
        let keep_from = self.u.floor() as i64 - rt;
        if keep_from > self.base + 4096 {
            let d = (keep_from - self.base) as usize;
            self.buf.drain(..d);
            self.base = keep_from;
        }
    }
}

/// Sliding DFT over the last N samples at arbitrary frequencies, updated every sample.
#[derive(Default)]
pub struct Bank {
    n: usize,
    pos: usize,
    count: usize,
    xr: Vec<f64>,
    xi: Vec<f64>,
    pr: Vec<f64>,
    pi: Vec<f64>,
    rr: Vec<f64>,
    ri: Vec<f64>,
    cr: Vec<f64>,
    ci: Vec<f64>,
    ring: Vec<f64>,
}

impl Bank {
    pub fn init(&mut self, n: usize, fs: f64, freq: &[f64]) {
        let m = freq.len();
        self.n = n.max(1);
        self.xr = vec![0.0; m];
        self.xi = vec![0.0; m];
        self.pr = vec![1.0; m];
        self.pi = vec![0.0; m];
        self.rr = Vec::with_capacity(m);
        self.ri = Vec::with_capacity(m);
        self.cr = Vec::with_capacity(m);
        self.ci = Vec::with_capacity(m);
        for &f in freq {
            let w = 2.0 * PI * f / fs;
            self.rr.push(w.cos());
            self.ri.push(-w.sin());
            self.cr.push((w * self.n as f64).cos());
            self.ci.push((w * self.n as f64).sin());
        }
        self.ring = vec![0.0; self.n];
        self.pos = 0;
        self.count = 0;
    }
    pub fn bins(&self) -> usize {
        self.xr.len()
    }
    pub fn feed(&mut self, x: f64) {
        let x = if x.is_finite() { x } else { 0.0 };
        let xo = self.ring[self.pos];
        self.ring[self.pos] = x;
        self.pos += 1;
        if self.pos >= self.n {
            self.pos = 0;
        }
        for j in 0..self.xr.len() {
            let ar = x - xo * self.cr[j];
            let ai = -xo * self.ci[j];
            self.xr[j] += ar * self.pr[j] - ai * self.pi[j];
            self.xi[j] += ar * self.pi[j] + ai * self.pr[j];
            let nr = self.pr[j] * self.rr[j] - self.pi[j] * self.ri[j];
            self.pi[j] = self.pr[j] * self.ri[j] + self.pi[j] * self.rr[j];
            self.pr[j] = nr;
        }
        self.count += 1;
        if self.count >= self.n {
            self.count = 0;
            for j in 0..self.xr.len() {
                let a = 1.0 / self.pr[j].hypot(self.pi[j]).max(1e-300);
                self.pr[j] *= a;
                self.pi[j] *= a;
            }
            // a sliding sum drifts: when the input was poisoned or the values ran away, start again
            if self
                .xr
                .iter()
                .chain(&self.xi)
                .any(|v| !v.is_finite() || v.abs() > 1e12)
            {
                self.clear();
            }
        }
    }
    pub fn mag(&self, j: usize) -> f64 {
        self.xr[j].hypot(self.xi[j])
    }
    pub fn energy(&self, j: usize) -> f64 {
        self.xr[j] * self.xr[j] + self.xi[j] * self.xi[j]
    }
    pub fn clear(&mut self) {
        self.xr.iter_mut().for_each(|v| *v = 0.0);
        self.xi.iter_mut().for_each(|v| *v = 0.0);
        self.ring.iter_mut().for_each(|v| *v = 0.0);
    }
}

fn parity(v: u32) -> u32 {
    v.count_ones() & 1
}

pub struct ConvEnc {
    sh: u32,
    mask: u32,
    p1: u32,
    p2: u32,
}

impl ConvEnc {
    pub fn new(k: u32, p1: u32, p2: u32) -> Self {
        ConvEnc {
            sh: 0,
            mask: (1 << k) - 1,
            p1,
            p2,
        }
    }
    /// Two bits: bit 0 from the first polynomial, bit 1 from the second.
    pub fn encode(&mut self, bit: u32) -> u32 {
        self.sh = (self.sh << 1) | (bit & 1);
        let s = self.sh & self.mask;
        parity(self.p1 & s) | (parity(self.p2 & s) << 1)
    }
    pub fn reset(&mut self) {
        self.sh = 0;
    }
}

/// Soft decision Viterbi decoder (symbols 0 .. 255, 128 unknown), one bit per pair of symbols after the traceback.
pub struct Viterbi {
    nst: usize,
    trace: usize,
    ptr: usize,
    outp: Vec<u8>,
    met: Vec<i32>,
    seq: Vec<usize>,
    hist: Vec<u16>,
}

const VPATH: usize = 256;

impl Viterbi {
    pub fn new(k: u32, p1: u32, p2: u32, traceback: usize) -> Self {
        let nst = 1usize << (k - 1);
        let outp = (0..(1u32 << k))
            .map(|i| (parity(p1 & i) | (parity(p2 & i) << 1)) as u8)
            .collect();
        Viterbi {
            nst,
            trace: traceback.min(VPATH - 2),
            ptr: 0,
            outp,
            met: vec![0; VPATH * nst],
            seq: vec![0; VPATH],
            hist: vec![0; VPATH * nst],
        }
    }
    pub fn reset(&mut self) {
        self.met.iter_mut().for_each(|v| *v = 0);
        self.hist.iter_mut().for_each(|v| *v = 0);
        self.ptr = 0;
    }
    /// The decoded bit and the metric difference.
    pub fn decode(&mut self, sym: [u8; 2]) -> (u32, i32) {
        let nst = self.nst;
        let cur = self.ptr;
        let prev = (cur + VPATH - 1) % VPATH;
        let (s0, s1) = (128 - sym[0] as i32, 128 - sym[1] as i32);
        let (t0, t1) = (sym[0] as i32 - 128, sym[1] as i32 - 128);
        let mt = [s1 + s0, s1 + t0, t1 + s0, t1 + t0];
        for n in 0..nst {
            let (a, b) = (n, n + nst);
            let (pa, pb) = (a >> 1, b >> 1);
            let m0 = self.met[prev * nst + pa] + mt[self.outp[a] as usize];
            let m1 = self.met[prev * nst + pb] + mt[self.outp[b] as usize];
            if m0 > m1 {
                self.met[cur * nst + n] = m0;
                self.hist[cur * nst + n] = pa as u16;
            } else {
                self.met[cur * nst + n] = m1;
                self.hist[cur * nst + n] = pb as u16;
            }
        }
        self.ptr = (self.ptr + 1) % VPATH;
        let mut p = (self.ptr + VPATH - 1) % VPATH;
        let mut best = i32::MIN;
        let mut bs = 0;
        for i in 0..nst {
            if self.met[p * nst + i] > best {
                best = self.met[p * nst + i];
                bs = i;
            }
        }
        self.seq[p] = bs;
        for _ in 0..self.trace {
            let pv = (p + VPATH - 1) % VPATH;
            self.seq[pv] = self.hist[p * nst + self.seq[p]] as usize;
            p = pv;
        }
        let m0v = self.met[p * nst + self.seq[p]];
        let bit = (self.seq[p] & 1) as u32;
        p = (p + 1) % VPATH;
        let metric = self.met[p * nst + self.seq[p]].wrapping_sub(m0v);
        let mc0 = self.met[cur * nst];
        if mc0 > i32::MAX / 4 {
            self.met.iter_mut().for_each(|v| *v -= i32::MAX / 8);
        } else if mc0 < i32::MIN / 4 {
            self.met.iter_mut().for_each(|v| *v += i32::MAX / 8);
        }
        (bit, metric)
    }
}

/// fldigi's diagonal interleaver (mfsk/interleave.cxx).
pub struct Interleaver {
    size: usize,
    depth: usize,
    fwd: bool,
    tab: Vec<u8>,
}

impl Interleaver {
    pub fn new(size: usize, depth: usize, forward: bool) -> Self {
        Interleaver {
            size,
            depth,
            fwd: forward,
            tab: vec![if forward { 0 } else { 128 }; size * size * depth],
        }
    }
    pub fn symbols(&mut self, p: &mut [u8]) {
        let s = self.size;
        for k in 0..self.depth {
            let t = &mut self.tab[s * s * k..s * s * (k + 1)];
            for i in 0..s {
                t.copy_within(i * s + 1..i * s + s, i * s);
            }
            for i in 0..s {
                t[i * s + s - 1] = p[i];
            }
            for (i, pi) in p.iter_mut().enumerate().take(s) {
                *pi = if self.fwd {
                    t[i * s + s - i - 1]
                } else {
                    t[i * s + i]
                };
            }
        }
    }
    pub fn bits(&mut self, pb: &mut u32) {
        let mut s = [0u8; 16];
        for (i, si) in s.iter_mut().enumerate().take(self.size) {
            *si = ((*pb >> (self.size - i - 1)) & 1) as u8;
        }
        let n = self.size;
        self.symbols(&mut s[..n]);
        let mut v = 0;
        for &si in &s[..n] {
            v = (v << 1) | si as u32;
        }
        *pb = v;
    }
}

/// ln I0(x), Abramowitz and Stegun 9.8.1 / 9.8.2.
pub fn ln_bessel_i0(x: f64) -> f64 {
    let x = x.abs();
    if x < 3.75 {
        let t = (x / 3.75) * (x / 3.75);
        return (1.0
            + t * (3.5156229
                + t * (3.0899424
                    + t * (1.2067492 + t * (0.2659732 + t * (0.0360768 + t * 0.0045813))))))
            .ln();
    }
    let t = 3.75 / x;
    let p = 0.39894228
        + t * (0.01328592
            + t * (0.00225319
                + t * (-0.00157565
                    + t * (0.00916281
                        + t * (-0.02057706
                            + t * (0.02635537 + t * (-0.01647633 + t * 0.00392377)))))));
    x - 0.5 * x.ln() + p.max(1e-300).ln()
}

/// Soft bits of one noncoherent M-FSK symbol: m[i] the magnitude of tone i, label[i] its bits (MSB first), amp the signal's
/// tone magnitude, sig2 the noise power per tone. Each bit gets its log likelihood ratio (Rician against Rayleigh) times
/// `gain`, around 128 (255 a sure 1).
pub fn fsk_soft_bits(
    m: &[f64],
    label: &[u32],
    nbits: usize,
    amp: f64,
    sig2: f64,
    gain: f64,
    out: &mut [u8],
) {
    let n = m.len().min(64).min(label.len());
    let a = 2.0 * amp / sig2.max(1e-30);
    let mut l = [0.0f64; 64];
    for i in 0..n {
        l[i] = ln_bessel_i0(a * m[i]);
    }
    for k in 0..nbits {
        let sh = nbits - 1 - k;
        let (mut m1, mut m0) = (-1e300f64, -1e300f64);
        for i in 0..n {
            if (label[i] >> sh) & 1 != 0 {
                m1 = m1.max(l[i]);
            } else {
                m0 = m0.max(l[i]);
            }
        }
        let (mut s1, mut s0) = (0.0, 0.0);
        for i in 0..n {
            if (label[i] >> sh) & 1 != 0 {
                s1 += (l[i] - m1).exp();
            } else {
                s0 += (l[i] - m0).exp();
            }
        }
        let llr = (m1 + s1.max(1e-300).ln()) - (m0 + s0.max(1e-300).ln());
        let v = 128.0 + gain * llr;
        out[k] = if v.is_finite() {
            v.clamp(0.0, 255.0) as u8
        } else {
            128
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn viterbi_round_trip() {
        let mut enc = ConvEnc::new(7, 0x6d, 0x4f);
        let mut dec = Viterbi::new(7, 0x6d, 0x4f, 45);
        let bits: Vec<u32> = (0..400)
            .map(|i| ((i * 7 + i / 3) % 5 == 0) as u32)
            .collect();
        let mut got = Vec::new();
        for &b in &bits {
            let s = enc.encode(b);
            let sym = [
                if s & 1 != 0 { 255 } else { 0 },
                if s & 2 != 0 { 255 } else { 0 },
            ];
            got.push(dec.decode(sym).0);
        }
        // decoded with the traceback delay
        let lag = (40..60).find(|&l| got[l..] == bits[..bits.len() - l]);
        assert!(lag.is_some(), "{got:?}");
    }

    #[test]
    fn interleave_round_trip() {
        let mut a = Interleaver::new(4, 10, true);
        let mut b = Interleaver::new(4, 10, false);
        let mut out = Vec::new();
        for i in 0..200u32 {
            let mut v = i & 15;
            a.bits(&mut v);
            b.bits(&mut v);
            out.push(v);
        }
        let lag = (0..200)
            .find(|&l| (0..100).all(|i| out[i + l] == (i as u32 & 15)))
            .unwrap();
        assert!(lag > 0);
    }
}
