// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for AstroRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &v in iq {
            if !v.re.is_finite() || !v.im.is_finite() {
                continue;
            }
            self.power += v.norm_sqr() as f64;
            self.n_power += 1;
            self.buf.push(v);
            if self.buf.len() >= self.n {
                self.frame(out);
                self.buf.clear();
            }
        }
        self.since_out += iq.len() as u64;
        if self.since_out as f64 >= self.rate {
            self.since_out = 0;
            if self.n_power > 0 {
                self.power_db = 10.0 * (self.power / self.n_power as f64).max(1e-20).log10();
            }
            self.power = 0.0;
            self.n_power = 0;
            self.report(out);
        }
    }

    fn status(&self) -> RxStatus {
        let snr = self
            .latest
            .as_ref()
            .and_then(|l| l.result.peak.map(|_| l.result.snr as f32));
        RxStatus {
            locked: snr.is_some_and(|s| s >= 5.0),
            level_db: self.power_db as f32,
            snr_db: snr.map(|s| 10.0 * s.max(1e-3).log10()),
            text: format!(
                "integrating {:.2} Msps, {} bins ({:.0} Hz), {:.0} of {:.0} s ({:.0}%), {} done, {:.1} dBFS",
                self.rate / 1e6,
                self.n,
                self.rate / self.n as f64,
                self.done_s(),
                self.integration_s,
                100.0 * (self.done_s() / self.integration_s).min(1.0),
                self.completed,
                self.power_db
            ),
            decodes: self.completed,
        }
    }

    fn reset(&mut self) {
        self.setup();
    }

    fn params(&self) -> Vec<Param> {
        let names: Vec<&str> = LINES.iter().map(|l| l.0).collect();
        vec![
            Param::choice("fft", "Bins", &self.n.to_string(), &FFT_SIZES),
            Param::float(
                "integration_s",
                "Integration, s",
                self.integration_s,
                0.01,
                3600.0,
            ),
            Param::choice("line", "Rest frequency", LINES[self.line].0, &names),
            Param::int("smooth", "Smoothing, bins", self.smooth_bins as i64, 1, 101),
            Param::int(
                "baseline",
                "Baseline polynomial degree (-1 none)",
                self.degree as i64,
                -1,
                9,
            ),
            Param::float(
                "window_lo",
                "Line window from, km/s",
                self.win_lo,
                -1000.0,
                1000.0,
            ),
            Param::float(
                "window_hi",
                "Line window to, km/s",
                self.win_hi,
                -1000.0,
                1000.0,
            ),
            Param::bool(
                "store_reference",
                "Store the last integration as the off (reference) spectrum",
                false,
            ),
            Param::bool(
                "use_reference",
                "Use the reference: (on - off) / off",
                self.use_reference,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        let f = || value.trim().parse::<f64>().unwrap_or(0.0);
        match key {
            "fft" => self.set_fft_size(f() as usize),
            "integration_s" => self.set_integration(f()),
            "line" => self.line = LINES.iter().position(|l| l.0 == value).unwrap_or(0),
            "smooth" => self.smooth_bins = f().clamp(1.0, 101.0) as usize,
            "baseline" => self.degree = f().clamp(-1.0, 9.0) as i32,
            "window_lo" => self.win_lo = f().clamp(-1000.0, 1000.0),
            "window_hi" => self.win_hi = f().clamp(-1000.0, 1000.0),
            "store_reference" if value == "true" => {
                if self.last.is_empty() {
                    return Err(Error::Unsupported("no integration finished yet".into()));
                }
                self.reference = self.last.clone();
            }
            "use_reference" => self.use_reference = value == "true",
            _ => {}
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        if f.is_finite() && f > 0.0 {
            self.centre = f;
        }
    }
}

// ---------------------------------------------------------------------------------------------- generator
/// Radial velocity of the test line (radio convention: negative = approaching, the line above the rest frequency).
pub const SYNTH_LINE_KMS: f64 = -42.0;
/// Line peak relative to the noise in the same bin.
pub const SYNTH_LINE_DB: f64 = -20.0;
pub const SYNTH_FWHM_KMS: f64 = 20.0;
pub(super) const SLOPE: f64 = 0.30;
pub(super) const CURVE: f64 = -0.10;
pub(super) const L: usize = 65536;

/// Test signal for a radio tuned to the hydrogen line: Gaussian noise (rms 0.2) whose spectrum has a sloped, slightly
/// curved baseline, plus a weak Gaussian line at SYNTH_LINE_KMS (none when line_db is None: off source).
pub struct AstroGen {
    pub(super) gain: Vec<f64>,
    pub(super) blk: Vec<Cd>,
    pub(super) pos: usize,
    pub(super) rng: Rng,
}

impl AstroGen {
    pub fn new(fs: f64, line_db: Option<f64>, seed: u64) -> AstroGen {
        let fs = if fs.is_finite() && fs >= 10_000.0 {
            fs
        } else {
            RATE
        };
        let fl = dsp::freq_for_velocity(SYNTH_LINE_KMS, HI_HZ) - HI_HZ;
        let sf = SYNTH_FWHM_KMS / C_KMS * HI_HZ / 2.3548;
        let a = line_db.map(|d| 10f64.powf(d / 10.0)).unwrap_or(0.0);
        let gain = (0..L)
            .map(|k| {
                let kk = if k < L / 2 {
                    k as f64
                } else {
                    k as f64 - L as f64
                };
                let f = kk * fs / L as f64;
                let x = f / (fs / 2.0);
                let base = 1.0 + SLOPE * x + CURVE * x * x;
                let line = a * (-0.5 * (f - fl) * (f - fl) / (sf * sf)).exp();
                (base * (1.0 + line)).sqrt()
            })
            .collect();
        AstroGen {
            gain,
            blk: vec![Cd::default(); L],
            pos: L,
            rng: Rng::new(seed),
        }
    }
    pub(super) fn next(&mut self) {
        let sig = 0.2 / 2f64.sqrt();
        for v in self.blk.iter_mut() {
            *v = Cd::new(sig * self.rng.gauss(), sig * self.rng.gauss());
        }
        fft64(&mut self.blk);
        for (v, g) in self.blk.iter_mut().zip(&self.gain) {
            *v *= g / L as f64;
        }
        ifft64(&mut self.blk);
        self.pos = 0;
    }
}

impl Generator for AstroGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            if self.pos >= L {
                self.next();
            }
            let v = self.blk[self.pos];
            *o = Complex32::new(v.re as f32, v.im as f32);
            self.pos += 1;
        }
    }
}
