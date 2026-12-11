// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! FSK441 meteor scatter: tones 882 / 1323 / 1764 / 2205 Hz (multiples 2 .. 5 of 441 Hz), 441 baud, three tones per
//! character (the 48-entry character set of WSJT / MSHV as a three digit base 4 number; the first digit is never 3,
//! which lets the receiver find the triple boundary). The receiver finds bursts above the noise, the tuning error,
//! the dit timing and the triple phase. Port of core/src/hamsci/hamsci_fsk441.cpp. Tables read from MSHV (LZ2HV,
//! GPL-3.0) and WSJT (K1JT, GPL-3.0).

use crate::util::{Cd, PI, fft, next_pow2};

const BAUD: f64 = 441.0;

/// Index = ASCII code, value = the 6 bit code (MSHV lookup_FSK441_TXRX).
const TX: [u8; 92] = [
    13, 15, 17, 46, 47, 45, 44, 12, 11, 14, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 16, 48, 18, 19, 20, 21,
    22, 23, 24, 25, 26, 27, 15, 47, 30, 14, 16, 42, 46, 35, 36, 37, 21, 0, 11, 41, 10, 13, 43, 1,
    2, 3, 4, 5, 6, 7, 8, 9, 49, 56, 52, 55, 54, 12, 63, 17, 18, 19, 20, 44, 22, 23, 24, 25, 26, 27,
    28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 45, 63,
];
const RX: &[u8; 48] = b" 123456789.,?/# $ABCD FGHIJKLMNOPQRSTUVWXY 0EZ*!";

fn tx_code(c: char) -> usize {
    let j = c.to_ascii_uppercase() as usize;
    let j = if j > 91 { 32 } else { j };
    usize::from(TX[j])
}

/// One decoded burst.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Burst {
    pub start_sec: f64,
    pub dur_sec: f64,
    /// Tuning error found (tones at 882 ... 2205 Hz plus this).
    pub freq_offset_hz: f64,
    /// Tone contrast, dB (not a calibrated SNR).
    pub snr_db: f64,
    pub text: String,
}

pub fn generate(msg: &str, fs: f64, repeats: usize, offset_hz: f64, amp: f64) -> Vec<f32> {
    let mut tones = Vec::new();
    let m = format!("{msg}  ");
    for _ in 0..repeats.max(1) {
        for c in m.chars() {
            let v = tx_code(c);
            tones.extend_from_slice(&[v / 16, (v / 4) % 4, v % 4]);
        }
    }
    let dit = fs / BAUD;
    let n = (tones.len() as f64 * dit).ceil() as usize;
    let mut ph = 0.0;
    (0..n)
        .map(|i| {
            let d = ((i as f64 / dit) as usize).min(tones.len() - 1);
            ph += 2.0 * PI * ((tones[d] + 2) as f64 * BAUD + offset_hz) / fs;
            (amp * ph.sin()) as f32
        })
        .collect()
}

type Tones4 = [f32; 4];

fn dit_energies(x: &[f32], fs: f64, df: f64, t0: f64, out: &mut Vec<Tones4>) {
    let dit = fs / BAUD;
    out.clear();
    let n = x.len() as f64;
    let mut s = t0;
    while s + dit <= n {
        let a = s.floor() as usize;
        let b = ((s + dit).floor() as usize).min(x.len());
        let mut t = [0f32; 4];
        for (k, tk) in t.iter_mut().enumerate() {
            let w = 2.0 * PI * ((k as f64 + 2.0) * BAUD + df) / fs;
            let r = Cd::new(w.cos(), -w.sin());
            let mut z = Cd::new(0.0, 0.0);
            let mut p = Cd::new((w * a as f64).cos(), -(w * a as f64).sin());
            for &v in &x[a..b] {
                z += p * f64::from(v);
                p *= r;
            }
            *tk = z.norm_sqr() as f32;
        }
        out.push(t);
        s += dit;
    }
}

fn metric(d: &[Tones4]) -> f64 {
    d.iter()
        .map(|t| f64::from(t[0].max(t[1]).max(t[2].max(t[3]))))
        .sum()
}

/// Decodes one block of a burst (or a continuous signal) of at most a few seconds.
pub fn decode_block(x: &[f32], fs: f64, tol_hz: f64) -> Option<Burst> {
    let n = x.len();
    let dit = fs / BAUD;
    if n < (12.0 * dit) as usize {
        return None;
    }
    let search_n = n.min((1.2 * fs) as usize);
    let mut a0 = 0;
    if n > search_n {
        let step = ((0.05 * fs) as usize).max(1);
        let mut best = -1.0;
        let mut s = 0;
        while s + search_n <= n {
            let e: f64 = x[s..s + search_n]
                .iter()
                .step_by(4)
                .map(|&v| f64::from(v) * f64::from(v))
                .sum();
            if e > best {
                best = e;
                a0 = s;
            }
            s += step;
        }
    }
    let seg = &x[a0..a0 + search_n];
    let mut d = Vec::new();
    let (mut best_m, mut best_df, mut best_t) = (-1.0, 0.0, 0.0);
    let mut df = -tol_hz;
    while df <= tol_hz + 1e-9 {
        for ph in 0..4 {
            dit_energies(seg, fs, df, ph as f64 * dit / 4.0, &mut d);
            let m = metric(&d);
            if m > best_m {
                best_m = m;
                best_df = df;
                best_t = ph as f64 * dit / 4.0;
            }
        }
        df += 20.0;
    }
    let (df0, t00) = (best_df, best_t);
    let mut df = df0 - 15.0;
    while df <= df0 + 15.01 {
        for ph in -3..=4 {
            let mut t0 = t00 + ph as f64 * dit / 16.0;
            if t0 < 0.0 {
                t0 += dit;
            }
            if t0 >= dit {
                t0 -= dit;
            }
            dit_energies(seg, fs, df, t0, &mut d);
            let m = metric(&d);
            if m > best_m {
                best_m = m;
                best_df = df;
                best_t = t0;
            }
        }
        df += 5.0;
    }
    let t_start = (best_t - a0 as f64).rem_euclid(dit);
    dit_energies(x, fs, best_df, t_start, &mut d);
    {
        // cut the quiet dits around a short burst
        let tot: Vec<f64> = d
            .iter()
            .map(|t| t.iter().map(|&v| f64::from(v)).sum())
            .collect();
        let peak = tot.iter().cloned().fold(0.0, f64::max);
        let med = crate::util::median(&tot);
        if peak > 20.0 * med {
            let mut a = 0;
            let mut b = d.len();
            while a < b && tot[a] < 0.3 * peak {
                a += 1;
            }
            while b > a && tot[b - 1] < 0.3 * peak {
                b -= 1;
            }
            d = d[a..b].to_vec();
        }
    }
    let nd = d.len();
    if nd < 12 {
        return None;
    }
    let mut tone = vec![0usize; nd];
    let (mut sum_max, mut sum_rest) = (0.0f64, 0.0f64);
    let mut n4 = [0i32; 3];
    for i in 0..nd {
        let mut k = 0;
        let mut mx = d[i][0];
        let mut sum = mx;
        for j in 1..4 {
            sum += d[i][j];
            if d[i][j] > mx {
                mx = d[i][j];
                k = j;
            }
        }
        tone[i] = k;
        sum_max += f64::from(mx);
        sum_rest += f64::from(sum - mx) / 3.0;
        if k == 3 {
            n4[i % 3] += 1;
        }
    }
    let n4min = *n4.iter().min().unwrap_or(&0);
    let n4mean = f64::from(n4[0] + n4[1] + n4[2]) / 3.0;
    let contrast = 10.0 * (sum_max / sum_rest.max(1e-12)).max(1e-12).log10();
    if n4mean < 2.0 || f64::from(n4min) > 0.4 * n4mean || contrast < 4.5 || !contrast.is_finite() {
        return None;
    }
    let js = n4.iter().position(|&v| v == n4min).unwrap_or(0);
    let mut text = String::new();
    let (mut bad, mut chars) = (0, 0);
    let mut i = js;
    while i + 2 < nd {
        let nc = 16 * tone[i] + 4 * tone[i + 1] + tone[i + 2];
        chars += 1;
        if nc <= 47 {
            text.push(RX[nc] as char);
        } else {
            text.push(' ');
            bad += 1;
        }
        i += 3;
    }
    if chars < 4 || bad * 4 > chars {
        return None;
    }
    let mut t = String::new();
    for c in text.chars() {
        if c == ' ' && (t.is_empty() || t.ends_with(' ')) {
            continue;
        }
        t.push(c);
    }
    let t = t.trim_end().to_string();
    if t.len() < 2 {
        return None;
    }
    Some(Burst {
        start_sec: 0.0,
        dur_sec: n as f64 / fs,
        freq_offset_hz: best_df,
        snr_db: contrast,
        text: t,
    })
}

#[derive(Default, Clone)]
struct Run {
    on: bool,
    start: usize,
    scan: usize,
    below: usize,
}

/// Streaming: finds the bursts above the noise and decodes them.
pub struct Fsk441Decoder {
    fs: f64,
    buf: Vec<f32>,
    base: u64,
    noise: Vec<f32>,
    run: Run,
    thr_db: f64,
    level: f64,
    out: Vec<Burst>,
    win: Vec<f64>,
    a: Vec<Cd>,
}

impl Fsk441Decoder {
    pub fn new(fs: f64) -> Self {
        Fsk441Decoder {
            fs,
            buf: Vec::new(),
            base: 0,
            noise: Vec::new(),
            run: Run::default(),
            thr_db: 6.0,
            level: -120.0,
            out: Vec::new(),
            win: Vec::new(),
            a: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        *self = Fsk441Decoder::new(self.fs);
    }
    pub fn take(&mut self) -> Vec<Burst> {
        std::mem::take(&mut self.out)
    }
    /// Level of the last frame over the noise, dB.
    pub fn level_db(&self) -> f64 {
        self.level
    }
    pub fn feed(&mut self, x: &[f32]) {
        self.buf.extend_from_slice(x);
        self.process();
    }

    fn process(&mut self) {
        let fs = self.fs;
        let fr = 64usize.max((fs * 0.02133) as usize);
        let nfft = next_pow2(fr);
        if self.win.len() != fr {
            self.win = (0..fr)
                .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / fr as f64).cos())
                .collect();
        }
        self.a.resize(nfft, Cd::new(0.0, 0.0));
        let lo = (700.0 * nfft as f64 / fs).floor() as usize;
        let hi = (2500.0 * nfft as f64 / fs).ceil() as usize;
        let pad = (0.03 * fs) as usize;
        let thr = 10f64.powf(self.thr_db / 10.0);
        while self.run.scan + fr <= self.buf.len() {
            let s0 = self.run.scan;
            for i in 0..nfft {
                self.a[i] = if i < fr {
                    Cd::new(f64::from(self.buf[s0 + i]) * self.win[i], 0.0)
                } else {
                    Cd::new(0.0, 0.0)
                };
            }
            fft(&mut self.a);
            let mut p = 0.0;
            for k in lo..=hi.min(nfft / 2 - 1) {
                p += self.a[k].norm_sqr();
            }
            let p = p.max(1e-20);
            let warm = self.noise.len() < 24;
            let med = if warm {
                0.0
            } else {
                f64::from(crate::util::median_f32(&self.noise))
            };
            let hot = !warm && p > med * thr;
            if !hot {
                self.noise.push(p as f32);
                if self.noise.len() > 600 {
                    self.noise.drain(..100);
                }
            }
            if !warm {
                self.level = 10.0 * (p / med.max(1e-20)).max(1e-20).log10();
            }
            if hot {
                if !self.run.on {
                    self.run.on = true;
                    self.run.start = s0;
                }
                self.run.below = 0;
            } else if self.run.on {
                self.run.below += 1;
            }
            let now = s0 + fr;
            if self.run.on && (self.run.below >= 4 || now - self.run.start > (2.0 * fs) as usize) {
                let end_s = if self.run.below >= 4 {
                    now - self.run.below * fr
                } else {
                    now
                };
                let a = self.run.start.saturating_sub(pad);
                let e = self.buf.len().min(end_s + pad);
                if e > a
                    && let Some(mut b) = decode_block(&self.buf[a..e], fs, 300.0)
                {
                    b.start_sec = (self.base + a as u64) as f64 / fs;
                    self.out.push(b);
                }
                if self.run.below >= 4 {
                    self.run.on = false;
                } else {
                    self.run.start = now;
                }
            }
            self.run.scan += fr;
        }
        let keep = if self.run.on {
            self.run.start
        } else {
            self.run.scan
        };
        let keep = keep.saturating_sub(pad).min(self.run.scan);
        if keep > (4.0 * fs) as usize {
            self.buf.drain(..keep);
            self.base += keep as u64;
            self.run.scan -= keep;
            if self.run.on {
                self.run.start -= keep;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::testutil::*;
    const FS: f64 = 12000.0;

    #[test]
    fn round_trip_offsets() {
        for off in [-200.0, -40.0, 0.0, 70.0, 250.0] {
            let x = generate("W9XYZ K1JT 26", FS, 2, off, 0.5);
            let b = decode_block(&x, FS, 300.0).expect("decode");
            assert!(
                b.text.contains("W9XYZ") && b.text.contains("K1JT"),
                "{off}: {}",
                b.text
            );
            assert!(
                (b.freq_offset_hz - off).abs() <= 20.0,
                "{off}: {}",
                b.freq_offset_hz
            );
        }
    }

    #[test]
    fn noise_sweep() {
        // SNR in 2500 Hz, mean power of a sine of amplitude 0.5 = 0.125
        for (snr, need) in [(10.0, 5), (4.0, 4)] {
            let mut ok = 0;
            for seed in 0..5 {
                let mut x = generate("W9XYZ K1JT 26", FS, 3, 0.0, 0.5);
                add_noise_snr(&mut x, FS, snr, 2500.0, seed + 1, 0.125);
                let n = x.len().min((2.0 * FS) as usize);
                if decode_block(&x[..n], FS, 300.0)
                    .map(|b| b.text.contains("W9XYZ"))
                    .unwrap_or(false)
                {
                    ok += 1;
                }
            }
            assert!(ok >= need, "{snr} dB: {ok} of 5");
        }
    }

    #[test]
    fn ping_in_noise_and_noise_alone() {
        let mut stream = noise_only((12.0 * FS) as usize, 0.12, 5);
        let b = generate("W9XYZ K1JT 26", FS, 1, 30.0, 0.5);
        let at = (5.0 * FS) as usize;
        for (i, v) in b.iter().take((0.15 * FS) as usize).enumerate() {
            stream[at + i] += v;
        }
        let mut d = Fsk441Decoder::new(FS);
        for c in stream.chunks(1000) {
            d.feed(c);
        }
        let r = d.take();
        assert_eq!(r.len(), 1, "{r:?}");
        assert!(r[0].text.contains("W9XYZ"), "{}", r[0].text);
        assert!((r[0].start_sec - 5.0).abs() < 0.3);
        let mut d = Fsk441Decoder::new(FS);
        d.feed(&noise_only((40.0 * FS) as usize, 0.12, 9));
        assert!(d.take().is_empty());
        let cw: Vec<f32> = (0..(2.0 * FS) as usize)
            .map(|i| (0.5 * (2.0 * PI * 1300.0 * i as f64 / FS).sin()) as f32)
            .collect();
        assert!(decode_block(&cw, FS, 300.0).is_none());
    }
}
