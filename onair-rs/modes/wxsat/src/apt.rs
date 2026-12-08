// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NOAA APT (port of core/src/wxsat/wxsat_apt.cpp and the APT parts of wxsat_rx.cpp / wxsat_gen.cpp):
//! FM discriminator, the 2400 Hz AM subcarrier down to 4160 words a second, sync A found by correlation,
//! 2080 words a line, the noise-adaptive line filter (on by default), the picture line by line.

use crate::util::{FirDec, Picture, Rng, finite};
use onair_core::{
    Complex32, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("noaa_apt");
pub const RATE: f64 = 128_000.0;
const LINE: usize = 2080;
const SYNC: usize = 39;
const SEARCH: usize = LINE + SYNC;
const DEV: f64 = 17_000.0;
const MAX_LINES: usize = 1500;

const SYNC_PAT: [u8; SYNC] = [
    0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1,
    0, 0, 0, 0, 0, 0, 0,
];

/// APT below the FM discriminator: real audio in, 2080-word lines out.
pub struct AptDecoder {
    dphase: f64,
    phase: f64,
    take: f64,
    ratio: f64,
    ring: Vec<Complex32>,
    rpos: usize,
    box_sum: Complex32,
    env: Vec<f32>,
    sync_t: [f32; SYNC],
    last_env: f32,
    pub lock: bool,
    misses: u32,
    line_idx: usize,
    consumed: i64,
    expect: i64,
    pub lines: u64,
    low: f32,
    high: f32,
    pub level: f32,
    pub noise_filter: bool,
    noise_var: f64,
    noise_rob: f64,
}

impl AptDecoder {
    pub fn new(rate: f64) -> Self {
        let mean = SYNC_PAT.iter().map(|&v| v as f64).sum::<f64>() / SYNC as f64;
        let mut sync_t = [0f32; SYNC];
        for (t, &p) in sync_t.iter_mut().zip(&SYNC_PAT) {
            *t = (p as f64 - mean) as f32;
        }
        let box_n = ((rate / 2400.0).round() as usize).max(1);
        AptDecoder {
            dphase: 2.0 * PI * 2400.0 / rate,
            phase: 0.0,
            take: 0.0,
            ratio: rate / 4160.0,
            ring: vec![Complex32::new(0.0, 0.0); box_n],
            rpos: 0,
            box_sum: Complex32::new(0.0, 0.0),
            env: Vec::new(),
            sync_t,
            last_env: 0.0,
            lock: false,
            misses: 0,
            line_idx: 0,
            consumed: 0,
            expect: 0,
            lines: 0,
            low: 0.0,
            high: 1.0,
            level: 0.0,
            noise_filter: true,
            noise_var: -1.0,
            noise_rob: -1.0,
        }
    }

    fn corr(&self, at: usize) -> f32 {
        let s = &self.env[at..at + SYNC];
        let mean = s.iter().map(|&v| v as f64).sum::<f64>() / SYNC as f64;
        let (mut dot, mut e, mut t2) = (0.0, 0.0, 0.0);
        for (i, &v) in s.iter().enumerate() {
            let v = v as f64 - mean;
            dot += v * self.sync_t[i] as f64;
            e += v * v;
            t2 += (self.sync_t[i] as f64).powi(2);
        }
        if e > 0.0 {
            (dot / (e * t2).sqrt()) as f32
        } else {
            0.0
        }
    }

    fn emit(&mut self, at: usize, out: &mut Vec<(usize, Vec<u8>)>) {
        let (mut hi, mut lo, mut nh, mut nl) = (0f32, 0f32, 0, 0);
        for i in 0..SYNC {
            let v = self.env[at + i];
            if self.sync_t[i] > 0.0 {
                hi += v;
                nh += 1;
            } else {
                lo += v;
                nl += 1;
            }
        }
        hi /= nh.max(1) as f32;
        lo /= nl.max(1) as f32;
        let a = if self.lines < 4 { 0.5 } else { 0.1 };
        self.low += a * (lo - self.low);
        self.high += a * (hi - self.high);
        let range = (self.high - self.low).max(1e-6);
        let mut line: Vec<f32> = self.env[at..at + LINE].to_vec();
        if self.noise_filter {
            let sp: Vec<f32> = line[SYNC + 8..86 - 8].to_vec();
            let k = sp.len() as f64;
            let s1: f64 = sp.iter().map(|&v| v as f64).sum();
            let s2: f64 = sp.iter().map(|&v| (v as f64) * (v as f64)).sum();
            let var = ((s2 - s1 * s1 / k) / (k - 1.0)).max(0.0);
            self.noise_var = if self.noise_var < 0.0 {
                var
            } else {
                self.noise_var + 0.1 * (var - self.noise_var)
            };
            let med = median(&sp);
            let dv: Vec<f32> = sp.iter().map(|&v| (v - med).abs()).collect();
            let r = 1.4826 * median(&dv) as f64;
            self.noise_rob = if self.noise_rob < 0.0 {
                r * r
            } else {
                self.noise_rob + 0.1 * (r * r - self.noise_rob)
            };
            const R: i32 = 3;
            for seg0 in [86usize, 1126] {
                let lim = (4.0 * self.noise_rob.max(0.0).sqrt()) as f32;
                let mut c = [0f32; 909];
                for i in 0..909i32 {
                    let mut w5 = [0f32; 5];
                    for d in -2..=2 {
                        w5[(d + 2) as usize] = line[seg0 + (i + d).clamp(0, 908) as usize];
                    }
                    w5.sort_by(f32::total_cmp);
                    let v = line[seg0 + i as usize];
                    c[i as usize] = if (v - w5[2]).abs() > lim { w5[2] } else { v };
                }
                line[seg0..seg0 + 909].copy_from_slice(&c);
                let mut f = [0f32; 909];
                for i in 0..909i32 {
                    let (mut a1, mut a2) = (0.0f64, 0.0f64);
                    for d in -R..=R {
                        let v = line[seg0 + (i + d).clamp(0, 908) as usize] as f64;
                        a1 += v;
                        a2 += v * v;
                    }
                    let n = (2 * R + 1) as f64;
                    let mu = a1 / n;
                    let lv = (a2 / n - mu * mu).max(0.0);
                    let g = if lv > 1e-12 {
                        (lv - self.noise_var).max(0.0) / lv
                    } else {
                        0.0
                    };
                    f[i as usize] = (mu + g * (line[seg0 + i as usize] as f64 - mu)) as f32;
                }
                line[seg0..seg0 + 909].copy_from_slice(&f);
            }
        }
        let px: Vec<u8> = line
            .iter()
            .map(|&v| {
                let p = ((v - self.low) / range * 255.0).round();
                if p.is_finite() {
                    p.clamp(0.0, 255.0) as u8
                } else {
                    0
                }
            })
            .collect();
        self.lines += 1;
        out.push((self.line_idx, px));
        self.line_idx += 1;
    }

    fn process(&mut self, out: &mut Vec<(usize, Vec<u8>)>) {
        loop {
            if self.lock {
                let base = self.expect - self.consumed;
                if base < 0 {
                    self.expect = self.consumed;
                    continue;
                }
                let base = base as usize;
                if base + LINE + 16 + SYNC > self.env.len() {
                    return;
                }
                let (mut best, mut bv) = (base, -2f32);
                for d in -6i64..=6 {
                    let at = base as i64 + d;
                    if at < 0 {
                        continue;
                    }
                    let c = self.corr(at as usize);
                    if c > bv {
                        bv = c;
                        best = at as usize;
                    }
                }
                if bv < 0.35 {
                    self.misses += 1;
                    if self.misses > 12 {
                        self.lock = false;
                        continue;
                    }
                    best = base;
                } else {
                    self.misses = 0;
                }
                self.emit(best, out);
                self.expect = self.consumed + (best + LINE) as i64;
                let cut = (best + LINE).saturating_sub(8);
                self.env.drain(..cut);
                self.consumed += cut as i64;
            } else {
                if self.env.len() < SEARCH * 2 + SYNC {
                    return;
                }
                let (mut best_at, mut bv) = (None, 0.45f32);
                for at in 0..SEARCH {
                    let c = self.corr(at);
                    if c > bv {
                        bv = c;
                        best_at = Some(at);
                    }
                }
                match best_at {
                    None => {
                        self.env.drain(..LINE);
                        self.consumed += LINE as i64;
                    }
                    Some(at) => {
                        self.lock = true;
                        self.misses = 0;
                        self.expect = self.consumed + at as i64;
                    }
                }
            }
        }
    }

    /// Audio samples (1.0 = full deviation); finished lines into `out`.
    pub fn push(&mut self, x: &[f32], out: &mut Vec<(usize, Vec<u8>)>) {
        for &xi in x {
            let xi = if xi.is_finite() {
                xi.clamp(-10.0, 10.0)
            } else {
                0.0
            };
            let (s, c) = self.phase.sin_cos();
            let m = Complex32::new(xi * c as f32, -xi * s as f32);
            self.phase += self.dphase;
            if self.phase > 2.0 * PI {
                self.phase -= 2.0 * PI;
            }
            self.box_sum += m - self.ring[self.rpos];
            self.ring[self.rpos] = m;
            self.rpos = (self.rpos + 1) % self.ring.len();
            let v = self.box_sum.norm() * 2.0 / self.ring.len() as f32;
            self.level += 0.002 * (v - self.level);
            self.take += 1.0;
            if self.take >= self.ratio {
                self.take -= self.ratio;
                let f = self.take as f32;
                self.env
                    .push(self.last_env + (1.0 - f) * (v - self.last_env));
                if self.env.len() >= SEARCH * 3 {
                    self.process(out);
                }
            }
            self.last_env = v;
        }
    }
}

fn median(v: &[f32]) -> f32 {
    let mut s = v.to_vec();
    s.sort_by(f32::total_cmp);
    s.get(s.len() / 2).copied().unwrap_or(0.0)
}

pub struct AptReceiver {
    rate: f64,
    fir: FirDec,
    audio_rate: f64,
    prev: Complex32,
    rot: Complex32,
    step: Complex32,
    mean: f32,
    cfo: f64,
    buf: Vec<f32>,
    dec: AptDecoder,
    pic: Picture,
    lines_tmp: Vec<(usize, Vec<u8>)>,
    n_in: u64,
    next_pub: u64,
    offset: f64,
}

impl AptReceiver {
    pub fn new(rate: f64) -> Self {
        let ratio = ((rate / 40_000.0).floor() as usize).max(1);
        let audio_rate = rate / ratio as f64;
        AptReceiver {
            rate,
            fir: FirDec::new(ratio, 18_000.0 / rate),
            audio_rate,
            prev: Complex32::new(1.0, 0.0),
            rot: Complex32::new(1.0, 0.0),
            step: Complex32::new(1.0, 0.0),
            mean: 0.0,
            cfo: 0.0,
            buf: Vec::with_capacity(4096),
            dec: AptDecoder::new(audio_rate),
            pic: Picture::new("apt", "APT", LINE, 1, MAX_LINES),
            lines_tmp: Vec::new(),
            n_in: 0,
            next_pub: 0,
            offset: 0.0,
        }
    }

    pub fn picture(&self) -> &Picture {
        &self.pic
    }

    fn publish(&mut self, out: &mut RxOutput) {
        if !self.pic.dirty {
            return;
        }
        self.pic.dirty = false;
        let mut full = self.pic.channel_image(0, "full line");
        full.key = "apt".into();
        full.title = "APT (full line)".into();
        out.images.push(full);
        out.images
            .push(self.pic.crop_image(86, 909, "channel A", "a"));
        out.images
            .push(self.pic.crop_image(1126, 909, "channel B", "b"));
    }

    pub fn flush(&mut self, out: &mut RxOutput) {
        let b = std::mem::take(&mut self.buf);
        self.feed_audio(&b);
        self.publish(out);
    }

    fn feed_audio(&mut self, b: &[f32]) {
        self.lines_tmp.clear();
        let mut tmp = std::mem::take(&mut self.lines_tmp);
        self.dec.push(b, &mut tmp);
        for (idx, px) in tmp.drain(..) {
            self.pic.set_line(idx, &px);
        }
        self.lines_tmp = tmp;
    }
}

impl Receiver for AptReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let k = (2.0 * PI * DEV / self.audio_rate) as f32;
        for &x in iq {
            let xin = finite(x) * self.rot;
            self.rot *= self.step;
            if let Some(y) = self.fir.push(xin) {
                let d = (y * self.prev.conj()).arg();
                self.prev = y;
                if d.is_finite() {
                    self.mean += 0.001 * (d - self.mean);
                }
                self.cfo = self.mean as f64 * self.audio_rate / (2.0 * PI);
                self.buf.push(d / k);
                if self.buf.len() >= 4096 {
                    let b = std::mem::take(&mut self.buf);
                    self.feed_audio(&b);
                    self.buf = b;
                    self.buf.clear();
                }
            }
        }
        let m = self.rot.norm();
        self.rot = if m > 0.0 && m.is_finite() {
            self.rot / m
        } else {
            Complex32::new(1.0, 0.0)
        };
        self.n_in += iq.len() as u64;
        if self.n_in >= self.next_pub {
            self.next_pub = self.n_in + (2.0 * self.rate) as u64;
            self.publish(out);
        }
    }
    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.dec.lock,
            level_db: 20.0 * self.dec.level.max(1e-6).log10(),
            snr_db: None,
            text: format!(
                "{}, {} lines, carrier {:+.0} Hz",
                if self.dec.lock {
                    "sync A locked"
                } else {
                    "searching for sync A"
                },
                self.pic.height(),
                self.cfo
            ),
            decodes: self.dec.lines,
        }
    }
    fn reset(&mut self) {
        let nf = self.dec.noise_filter;
        let off = self.offset;
        *self = AptReceiver::new(self.rate);
        self.dec.noise_filter = nf;
        self.set_tuning(0.0, off);
    }
    fn params(&self) -> Vec<Param> {
        vec![Param::bool(
            "noise_filter",
            "Noise-adaptive line filter",
            self.dec.noise_filter,
        )]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "noise_filter" => {
                self.dec.noise_filter = parse_bool(value)?;
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
    fn set_tuning(&mut self, _center: f64, offset: f64) {
        let _ = offset;
        // the engine hands the channel at 0 Hz; the offset is kept for a reset only
        self.offset = offset;
        let w = 0.0f64;
        self.step = Complex32::new(w.cos() as f32, w.sin() as f32);
    }
}

pub fn parse_bool(v: &str) -> Result<bool> {
    match v {
        "true" => Ok(true),
        "false" => Ok(false),
        _ => Err(Error::Format(format!("\"{v}\": not true or false"))),
    }
}

/// The test picture's 10-bit pixel (shared by the wxsat links).
pub fn test_pixel(c: usize, x: usize, y: usize) -> u16 {
    let fx = x as f64 / 512.0;
    let fy = (y % 64) as f64 / 64.0;
    let v = match c % 3 {
        0 => 150.0 + 500.0 * (fx % 1.0) + 100.0 * (fy * std::f64::consts::TAU).sin(),
        1 => 200.0 + 500.0 * fy + 100.0 * (fx * 25.13).cos(),
        _ => 512.0 + 350.0 * ((x % 256) as f64 / 40.0 + (y % 64) as f64 / 10.0).cos(),
    };
    v.round().clamp(0.0, 1023.0) as u16
}

/// The word of the APT line format (0 .. 1).
pub fn apt_word(line: usize, word: usize) -> f64 {
    if word < 39 {
        return if SYNC_PAT[word] != 0 { 0.95 } else { 0.05 };
    }
    if word < 86 {
        return 0.5;
    }
    if word < 995 {
        return test_pixel(0, word - 86, line) as f64 / 1023.0;
    }
    if word < 1040 {
        return 0.5;
    }
    if word < 1079 {
        return if (word - 1040) % 5 >= 2 { 0.95 } else { 0.05 };
    }
    if word < 1126 {
        return 0.5;
    }
    if word < 2035 {
        return test_pixel(1, word - 1126, line) as f64 / 1023.0;
    }
    0.5
}

pub struct AptGen {
    rate: f64,
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub drift_hz_s: f64,
    pub clock_ppm: f64,
    pub lines: usize,
    amp: f64,
    sigma: f32,
    audio_phase: f64,
    audio_t: f64,
    fm_phase: f64,
    freq: f64,
    rng: Rng,
}

impl AptGen {
    pub fn new(rate: f64, snr_db: f64, seed: u64) -> Self {
        let mut g = AptGen {
            rate,
            snr_db,
            cfo_hz: 0.0,
            drift_hz_s: 0.0,
            clock_ppm: 0.0,
            lines: 400,
            amp: 0.4,
            sigma: 0.0,
            audio_phase: 0.0,
            audio_t: 0.0,
            fm_phase: 0.0,
            freq: 0.0,
            rng: Rng::new(seed),
        };
        g.set_snr(snr_db);
        g
    }
    /// Carrier to noise in 40 kHz; >= 99 none.
    pub fn set_snr(&mut self, snr_db: f64) {
        self.snr_db = snr_db;
        self.sigma = if snr_db < 99.0 {
            (self.amp / (2.0 * 10f64.powf(snr_db / 10.0)).sqrt() * (self.rate / 40_000.0).sqrt())
                as f32
        } else {
            0.0
        };
    }
    pub fn fill(&mut self, out: &mut [Complex32]) {
        let w_step = 2.0 * PI * 2400.0 / self.rate;
        for o in out.iter_mut() {
            let words = self.audio_t * 4160.0;
            let w = words as usize;
            let line = (w / LINE) % self.lines.max(1);
            let env = 0.1 + 0.85 * apt_word(line, w % LINE);
            let m = env * self.audio_phase.sin();
            self.audio_phase += w_step;
            if self.audio_phase > 2.0 * PI {
                self.audio_phase -= 2.0 * PI;
            }
            self.audio_t += (1.0 + self.clock_ppm * 1e-6) / self.rate;
            self.fm_phase +=
                2.0 * PI * DEV * m / self.rate + 2.0 * PI * (self.cfo_hz + self.freq) / self.rate;
            self.freq += self.drift_hz_s / self.rate;
            self.fm_phase = self.fm_phase.rem_euclid(2.0 * PI);
            let mut v = Complex32::new(
                (self.amp * self.fm_phase.cos()) as f32,
                (self.amp * self.fm_phase.sin()) as f32,
            );
            if self.sigma > 0.0 {
                v += self.rng.cgauss(self.sigma);
            }
            *o = v;
        }
    }
}

impl Generator for AptGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn expected(x: usize, y: usize, ch: usize) -> f64 {
        let v = test_pixel(ch, x, y) as f64 / 1023.0;
        let env = 0.1 + 0.85 * v;
        ((env - 0.1425) / 0.765 * 255.0).clamp(0.0, 255.0)
    }

    fn run(g: &mut AptGen, rx: &mut AptReceiver, secs: f64, block: usize) {
        let n = (secs * RATE) as usize;
        let mut buf = vec![Complex32::new(0.0, 0.0); block];
        let mut out = RxOutput::default();
        let mut done = 0;
        while done < n {
            let k = block.min(n - done);
            g.fill(&mut buf[..k]);
            rx.process(&buf[..k], &mut out);
            done += k;
        }
        rx.flush(&mut out);
    }

    /// Mean absolute error of channel A after the best gain and offset (the levels come from sync A,
    /// whose 1040 Hz square wave the envelope smooths), on the lines received from the third on.
    fn error(rx: &AptReceiver) -> (usize, f64) {
        let p = rx.picture();
        let (mut e, mut n) = (0.0, 0usize);
        let mut lines = 0;
        for l in p.lines.iter().skip(2).flatten() {
            lines += 1;
            let mut best = f64::MAX;
            for y in 0..64 {
                let xs: Vec<f64> = (0..909).map(|x| expected(x, y, 0)).collect();
                let ys: Vec<f64> = (0..909).map(|x| l[86 + x] as f64).collect();
                let (mx, my) = (
                    xs.iter().sum::<f64>() / 909.0,
                    ys.iter().sum::<f64>() / 909.0,
                );
                let sxy: f64 = xs.iter().zip(&ys).map(|(a, b)| (a - mx) * (b - my)).sum();
                let sxx: f64 = xs.iter().map(|a| (a - mx) * (a - mx)).sum();
                let k = sxy / sxx.max(1e-9);
                let r: f64 = xs
                    .iter()
                    .zip(&ys)
                    .map(|(a, b)| (b - my - k * (a - mx)).abs())
                    .sum();
                best = best.min(r);
            }
            e += best;
            n += 909;
        }
        (lines, e / n.max(1) as f64)
    }

    #[test]
    fn clean_and_noisy_pictures() {
        // 25 dB C/N in 40 kHz; then 12 dB with an offset and a clock error
        let mut g = AptGen::new(RATE, 25.0, 1);
        let mut rx = AptReceiver::new(RATE);
        run(&mut g, &mut rx, 9.0, 4096);
        let (lines, err) = error(&rx);
        assert!(lines >= 12, "{lines} lines");
        assert!(err < 3.0, "error {err}");

        let mut g = AptGen::new(RATE, 12.0, 2);
        g.cfo_hz = 1500.0;
        g.clock_ppm = 50.0;
        let mut rx = AptReceiver::new(RATE);
        run(&mut g, &mut rx, 9.0, 4096);
        let (lines, err) = error(&rx);
        assert!(lines >= 12, "{lines} lines");
        assert!(err < 10.0, "error {err}");
    }

    #[test]
    fn block_sizes_give_the_same_picture() {
        let mut first: Option<Vec<Option<Vec<u8>>>> = None;
        for block in [1usize, 37, 4096] {
            let mut g = AptGen::new(RATE, 20.0, 4);
            let mut rx = AptReceiver::new(RATE);
            run(&mut g, &mut rx, 4.0, block);
            let l = rx.picture().lines.clone();
            assert!(l.len() >= 4);
            match &first {
                None => first = Some(l),
                Some(f) => assert_eq!(f, &l),
            }
        }
    }
}
