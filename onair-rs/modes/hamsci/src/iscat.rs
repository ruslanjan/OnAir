// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ISCAT-A / ISCAT-B (WSJT): 42 tones, a 24-symbol frame = 4 Costas tones (0 1 3 2), 2 length tones (L and L + 5 mod
//! 42, L = message length + 1) and 18 data tones that run through "@" + message and wrap. ISCAT-A: 512 samples at
//! 11025 Hz per symbol, spacing 21.53 Hz, first tone 47 x spacing (1012 Hz); ISCAT-B: half the symbol, double the
//! spacing, first tone 13 x spacing (560 Hz). Parameters from WSJT (K1JT) as documented in MSHV (LZ2HV), GPL-3.0.
//! Port of core/src/hamsci/hamsci_iscat.cpp: a tone energy grid, Costas sync search, length, then the energy of every
//! character position folded over all frames.

use crate::util::{Cd, PI, fft, next_pow2};

const SET: &[u8; 42] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ /.?@-";
const COSTAS: [usize; 4] = [0, 1, 3, 2];

struct Par {
    nsps: f64,
    df: f64,
    f0: f64,
}

fn par(v: usize, fs: f64) -> Par {
    let n11025 = if v == 0 { 512.0 } else { 256.0 };
    let df = 11025.0 / n11025;
    Par {
        nsps: fs * n11025 / 11025.0,
        df,
        f0: if v == 0 { 47.0 } else { 13.0 } * df,
    }
}

fn char_index(c: char) -> usize {
    let c = c.to_ascii_uppercase();
    SET.iter().position(|&s| s as char == c).unwrap_or(36)
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct IscatResult {
    pub text: String,
    /// 0 ISCAT-A, 1 ISCAT-B.
    pub variant: usize,
    pub freq_offset_hz: f64,
    pub snr_db: f64,
    pub sync: f64,
    pub frames: usize,
    pub start_sec: f64,
    pub weak_chars: usize,
}

pub fn generate(
    msg: &str,
    variant: usize,
    fs: f64,
    seconds: f64,
    offset_hz: f64,
    amp: f64,
    start_sec: f64,
) -> Vec<f32> {
    let p = par(variant, fs);
    let mut imsg = vec![40usize];
    imsg.extend(msg.chars().map(char_index));
    let l = imsg.len();
    let n = (seconds * fs).max(0.0) as usize;
    let mut y = vec![0f32; n];
    let nsym = ((seconds - start_sec) * fs / p.nsps).floor().max(0.0) as usize;
    let first = (start_sec * fs).max(0.0) as usize;
    let mut k = 0;
    let mut ph = 0.0;
    for s in 0..nsym {
        let j = s % 24;
        let tone = if j < 4 {
            COSTAS[j]
        } else if j == 4 {
            l % 42
        } else if j == 5 {
            (l + 5) % 42
        } else {
            let t = imsg[k % l];
            k += 1;
            t
        };
        let a = first + (s as f64 * p.nsps).round() as usize;
        let b = n.min(first + ((s + 1) as f64 * p.nsps).round() as usize);
        let w = 2.0 * PI * (p.f0 + tone as f64 * p.df + offset_hz) / fs;
        for v in y.iter_mut().take(b).skip(a) {
            ph += w;
            *v = (amp * ph.sin()) as f32;
        }
    }
    y
}

pub fn decode(x: &[f32], fs: f64, variant: usize, tol_hz: f64) -> Option<IscatResult> {
    let n = x.len();
    let p = par(variant, fs);
    let hop = p.nsps / 4.0;
    let wlen = p.nsps.round() as usize;
    if wlen < 8 || n < (48.0 * p.nsps) as usize + wlen {
        return None;
    }
    let nn = next_pow2(wlen) * 4;
    let bin_hz = fs / nn as f64;
    let fine = p.df / 4.0;
    let smax = (2.0 * tol_hz / fine).ceil() as usize;
    let g = smax + 4 * 41 + 1;
    let grid_lo = p.f0 - tol_hz;
    let nh = ((n - wlen) as f64 / hop) as usize;
    let mut e = vec![0f32; nh * g];
    let mut a = vec![Cd::new(0.0, 0.0); nn];
    let win = crate::util::hann(wlen);
    let bin: Vec<i64> = (0..g)
        .map(|k| ((grid_lo + k as f64 * fine) / bin_hz).round() as i64)
        .collect();
    for h in 0..nh {
        let st = (h as f64 * hop).floor() as usize;
        for i in 0..nn {
            a[i] = if i < wlen {
                Cd::new(f64::from(x[st + i]) * win[i], 0.0)
            } else {
                Cd::new(0.0, 0.0)
            };
        }
        fft(&mut a);
        for k in 0..g {
            let b = bin[k];
            e[h * g + k] = if b > 0 && (b as usize) < nn / 2 {
                a[b as usize].norm_sqr() as f32
            } else {
                0.0
            };
        }
    }
    let (mut best_score, mut best_r) = (0.0, 0.0);
    let (mut best_ph, mut best_s, mut best_fo, mut best_nf) = (0, 0, 0, 0usize);
    for ph in 0..4 {
        if nh < ph {
            continue;
        }
        let nsym = (nh - ph) / 4;
        if nsym < 48 {
            continue;
        }
        let mut mean = vec![0f32; nsym * (smax + 1)];
        for s in 0..nsym {
            let row = &e[(4 * s + ph) * g..];
            for sh in 0..=smax {
                let m: f64 = (0..42).map(|k| f64::from(row[sh + 4 * k])).sum();
                mean[s * (smax + 1) + sh] = (m / 42.0) as f32;
            }
        }
        let fl = 0.05 * crate::util::median_f32(&mean) + 1e-30;
        for v in mean.iter_mut() {
            *v += fl;
        }
        for sh in 0..=smax {
            for fo in 0..24 {
                let mut lg = 0.0;
                let mut nf = 0;
                let mut s0 = fo;
                while s0 + 24 <= nsym {
                    for (i, &c) in COSTAS.iter().enumerate() {
                        let s = s0 + i;
                        lg += (f64::from(e[(4 * s + ph) * g + sh + 4 * c])
                            / f64::from(mean[s * (smax + 1) + sh]))
                        .ln_1p();
                    }
                    s0 += 24;
                    nf += 1;
                }
                if nf < 2 {
                    continue;
                }
                let r = (lg / (4.0 * nf as f64)).exp_m1();
                let score = (r - 1.0) * (nf as f64).sqrt();
                if score > best_score {
                    best_score = score;
                    best_r = r;
                    best_ph = ph;
                    best_s = sh;
                    best_fo = fo;
                    best_nf = nf;
                }
            }
        }
    }
    if best_nf < 2 || best_r < 2.2 {
        return None;
    }
    let nsym = (nh - best_ph) / 4;
    let row = |s: usize| &e[(4 * s + best_ph) * g + best_s..];
    let sym_mean = |s: usize| -> f64 {
        let r = row(s);
        (0..42).map(|k| f64::from(r[4 * k])).sum::<f64>() / 42.0 + 1e-30
    };
    let (mut best_ls, mut l) = (0.0, 0usize);
    for cand in 2..=41 {
        let mut sc = 0.0;
        let mut s0 = best_fo;
        while s0 + 24 <= nsym {
            sc += f64::from(row(s0 + 4)[4 * (cand % 42)]) / sym_mean(s0 + 4);
            sc += f64::from(row(s0 + 5)[4 * ((cand + 5) % 42)]) / sym_mean(s0 + 5);
            s0 += 24;
        }
        if sc > best_ls {
            best_ls = sc;
            l = cand;
        }
    }
    if l < 2 || best_ls < 3.0 * best_nf as f64 {
        return None;
    }
    let mut fold = vec![0f64; l * 42];
    let mut m = 0;
    let mut s0 = best_fo;
    while s0 + 24 <= nsym {
        for i in 0..18 {
            let s = s0 + 6 + i;
            let pos = (18 * m + i) % l;
            let r = row(s);
            let mn = sym_mean(s);
            for k in 0..42 {
                fold[pos * 42 + k] += f64::from(r[4 * k]) / mn;
            }
        }
        s0 += 24;
        m += 1;
    }
    let mut rot = 0;
    let mut best_at = -1.0;
    for r0 in 0..l {
        let v = fold[r0 * 42 + 40];
        if v > best_at {
            best_at = v;
            rot = r0;
        }
    }
    let conf_of = |f: &[f64]| -> (usize, f64) {
        let (mut bk, mut mx, mut sum) = (0, 0.0, 0.0);
        for (k, &v) in f.iter().enumerate() {
            sum += v;
            if v > mx {
                mx = v;
                bk = k;
            }
        }
        (bk, mx / ((sum - mx) / 41.0).max(1e-9))
    };
    let mut text = String::new();
    let mut weak = 0;
    for q in 1..l {
        let f = &fold[((rot + q) % l) * 42..((rot + q) % l) * 42 + 42];
        let (bk, conf) = conf_of(f);
        if conf < 3.0 {
            text.push('?');
            weak += 1;
        } else {
            text.push(SET[bk] as char);
        }
    }
    {
        let f = &fold[rot * 42..rot * 42 + 42];
        let sum: f64 = f.iter().sum();
        let conf = f[40] / ((sum - f[40]) / 41.0).max(1e-9);
        if conf < 3.0 {
            return None;
        }
    }
    if weak * 5 > (l - 1) * 2 {
        return None;
    }
    Some(IscatResult {
        text,
        variant,
        freq_offset_hz: grid_lo + best_s as f64 * fine - p.f0,
        snr_db: 10.0 * (best_r - 1.0).max(1e-6).log10(),
        sync: best_r,
        frames: best_nf,
        start_sec: (best_ph as f64 * hop + best_fo as f64 * p.nsps) / fs,
        weak_chars: weak,
    })
}

/// Streaming: tries the last 24 s every 4 s; reports a message when it differs from the last one.
pub struct IscatDecoder {
    fs: f64,
    /// 0 A, 1 B, 2 both.
    pub variant: usize,
    buf: Vec<f32>,
    total: u64,
    next_try: u64,
    last: String,
    out: Vec<IscatResult>,
}

impl IscatDecoder {
    pub fn new(fs: f64) -> Self {
        IscatDecoder {
            fs,
            variant: 2,
            buf: Vec::new(),
            total: 0,
            next_try: 0,
            last: String::new(),
            out: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        let v = self.variant;
        *self = IscatDecoder::new(self.fs);
        self.variant = v;
    }
    pub fn take(&mut self) -> Vec<IscatResult> {
        std::mem::take(&mut self.out)
    }
    pub fn feed(&mut self, x: &[f32]) {
        let fs = self.fs;
        self.buf.extend_from_slice(x);
        self.total += x.len() as u64;
        let max_n = (24.0 * fs) as usize;
        if self.buf.len() > max_n {
            let d = self.buf.len() - max_n;
            self.buf.drain(..d);
        }
        if self.total < self.next_try || self.buf.len() < (6.0 * fs) as usize {
            return;
        }
        self.next_try = self.total + (4.0 * fs) as u64;
        let mut best: Option<IscatResult> = None;
        for v in 0..2 {
            if self.variant != 2 && self.variant != v {
                continue;
            }
            if let Some(r) = decode(&self.buf, fs, v, 100.0)
                && best.as_ref().map(|b| r.sync > b.sync).unwrap_or(true)
            {
                best = Some(r);
            }
        }
        if let Some(mut b) = best
            && b.text != self.last
        {
            b.start_sec += (self.total - self.buf.len() as u64) as f64 / fs;
            self.last = b.text.clone();
            self.out.push(b);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::testutil::*;
    const FS: f64 = 12000.0;

    #[test]
    fn round_trip_and_noise() {
        for v in 0..2 {
            for off in [-80.0, 0.0, 60.0] {
                let x = generate("CQ DX K1JT FN20", v, FS, 12.0, off, 0.5, 0.0);
                let r = decode(&x, FS, v, 100.0).expect("decode");
                assert_eq!(r.text, "CQ DX K1JT FN20");
                assert!(
                    (r.freq_offset_hz - off).abs() <= 11.0,
                    "{v} {off} {}",
                    r.freq_offset_hz
                );
            }
            let mut ok = 0;
            for seed in 0..3 {
                let mut x = generate("CQ DX K1JT FN20", v, FS, 12.0, 0.0, 0.5, 0.0);
                add_noise_snr(&mut x, FS, -3.0, 2500.0, seed + 1, 0.125);
                if decode(&x, FS, v, 100.0)
                    .map(|r| r.text == "CQ DX K1JT FN20")
                    .unwrap_or(false)
                {
                    ok += 1;
                }
            }
            assert!(ok >= 2, "variant {v} at -3 dB: {ok} of 3");
        }
        for seed in 0..4 {
            let x = noise_only((12.0 * FS) as usize, 0.1, seed + 50);
            assert!(decode(&x, FS, 0, 100.0).is_none() && decode(&x, FS, 1, 100.0).is_none());
        }
    }

    #[test]
    fn streaming() {
        let x = generate("TEST 123", 1, FS, 14.0, 20.0, 0.5, 2.0);
        let mut d = IscatDecoder::new(FS);
        for c in x.chunks(37 * 11) {
            d.feed(c);
        }
        let r = d.take();
        assert!(!r.is_empty(), "no result");
        let last = r.last().unwrap();
        assert_eq!((last.text.as_str(), last.variant), ("TEST 123", 1));
    }
}
