// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

    pub(super) fn publish(&mut self, out: &mut RxOutput) {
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

    pub(super) fn feed_audio(&mut self, b: &[f32]) {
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
