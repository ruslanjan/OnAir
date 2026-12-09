// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Radio astronomy: the 21 cm hydrogen line and the OH lines. Long integration of the power spectrum, an on - off
//! reference, a baseline fit outside the line window, the radial velocity of the line, a drift-scan waterfall and
//! CSV. Port of core/src/astro/astro_rx.cpp, astro_dsp.cpp and astro_gen.cpp.

pub mod dsp;

#[cfg(test)]
mod tests;

use crate::util::{Cd, Fft32, Rng, fft64, grid_image, ifft64, line_plot};
use dsp::{C_KMS, HI_HZ, LINES, Params};
use onair_core::{
    Complex32, Decode, Error, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("radio_astronomy");
/// +-1.25 MHz around H I = +-260 km/s.
pub const RATE: f64 = 2_500_000.0;
const FFT_SIZES: [&str; 5] = ["1024", "2048", "4096", "8192", "16384"];
const WATERFALL_ROWS: usize = 120;
const WATERFALL_COLS: usize = 512;

/// One finished integration, processed.
#[derive(Clone, Debug)]
pub struct Integration {
    pub index: u64,
    pub result: dsp::Result,
    pub spectrum: Vec<f64>,
}

pub struct AstroRx {
    rate: f64,
    centre: Hz,
    n: usize,
    integration_s: f64,
    line: usize,
    smooth_bins: usize,
    degree: i32,
    win_lo: f64,
    win_hi: f64,
    use_reference: bool,
    reference: Vec<f64>,
    fft: Fft32,
    win: Vec<f32>,
    wsum2: f64,
    buf: Vec<Complex32>,
    tmp: Vec<Complex32>,
    acc: Vec<f64>,
    frames: u64,
    completed: u64,
    last: Vec<f64>,
    latest: Option<Integration>,
    waterfall: VecDeque<Vec<f32>>,
    power: f64,
    n_power: u64,
    power_db: f64,
    since_out: u64,
}

impl AstroRx {
    pub fn new(rate: f64) -> AstroRx {
        let rate = if rate.is_finite() && rate >= 10_000.0 {
            rate
        } else {
            RATE
        };
        let mut r = AstroRx {
            rate,
            centre: HI_HZ,
            n: 4096,
            integration_s: 10.0,
            line: 0,
            smooth_bins: 5,
            degree: 3,
            win_lo: -150.0,
            win_hi: 150.0,
            use_reference: false,
            reference: Vec::new(),
            fft: Fft32::new(1),
            win: Vec::new(),
            wsum2: 1.0,
            buf: Vec::new(),
            tmp: Vec::new(),
            acc: Vec::new(),
            frames: 0,
            completed: 0,
            last: Vec::new(),
            latest: None,
            waterfall: VecDeque::new(),
            power: 0.0,
            n_power: 0,
            power_db: -200.0,
            since_out: 0,
        };
        r.setup();
        r
    }

    fn setup(&mut self) {
        let n = self.n;
        self.fft = Fft32::new(n);
        self.win = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
            .collect();
        let s: f64 = self.win.iter().map(|&w| w as f64).sum();
        self.wsum2 = s * s;
        self.buf = Vec::with_capacity(n);
        self.tmp = vec![Complex32::default(); n];
        self.acc = vec![0.0; n];
        self.frames = 0;
        self.completed = 0;
        self.last.clear();
        self.latest = None;
        self.waterfall.clear();
        if self.reference.len() != n {
            self.reference.clear();
        }
    }

    pub fn set_fft_size(&mut self, n: usize) {
        let n = n.clamp(1024, 16384).next_power_of_two().min(16384);
        if n != self.n {
            self.n = n;
            self.setup();
        }
    }
    pub fn set_integration(&mut self, s: f64) {
        if s.is_finite() {
            self.integration_s = s.clamp(0.01, 3600.0);
        }
    }
    pub fn latest(&self) -> Option<&Integration> {
        self.latest.as_ref()
    }
    pub fn completed(&self) -> u64 {
        self.completed
    }

    pub fn params_now(&self) -> Params {
        Params {
            centre_hz: self.centre,
            rate: self.rate,
            rest_hz: LINES[self.line].1,
            smooth_bins: self.smooth_bins,
            degree: self.degree,
            win_lo_kms: self.win_lo,
            win_hi_kms: self.win_hi,
            ..Default::default()
        }
    }

    /// The latest integration as CSV.
    pub fn csv(&self) -> Option<String> {
        let l = self.latest.as_ref()?;
        Some(dsp::to_csv(
            &l.result,
            &l.spectrum,
            &self.params_now(),
            self.integration_s,
        ))
    }

    fn done_s(&self) -> f64 {
        self.frames as f64 * self.n as f64 / self.rate
    }

    fn frame(&mut self, out: &mut RxOutput) {
        let n = self.n;
        for i in 0..n {
            self.tmp[i] = self.buf[i] * self.win[i];
        }
        self.fft.forward(&mut self.tmp);
        for i in 0..n {
            self.acc[i] += self.tmp[(i + n / 2) % n].norm_sqr() as f64 / self.wsum2;
        }
        self.frames += 1;
        if self.done_s() >= self.integration_s {
            let f = self.frames as f64;
            self.last = self.acc.iter().map(|v| v / f).collect();
            self.acc.iter_mut().for_each(|v| *v = 0.0);
            self.frames = 0;
            self.completed += 1;
            self.finish(out);
        }
    }

    fn finish(&mut self, out: &mut RxOutput) {
        let p = self.params_now();
        let off: &[f64] = if self.use_reference && self.reference.len() == self.last.len() {
            &self.reference
        } else {
            &[]
        };
        let r = dsp::process(&self.last, off, &p);
        let seen = r.peak.is_some() && r.snr >= 5.0;
        let mut d = Decode::new(
            ID,
            if seen {
                format!(
                    "integration {}: line at {:+.1} km/s ({:.4} MHz), {:.2} % over the baseline, S/N {:.1}",
                    self.completed,
                    r.peak_kms,
                    r.peak_hz / 1e6,
                    100.0 * r.peak_ratio,
                    r.snr
                )
            } else {
                format!(
                    "integration {}: no line over 5 sigma (rms {:.3} %)",
                    self.completed,
                    100.0 * r.rms
                )
            },
        )
        .field("integration", self.completed)
        .field("seconds", format!("{:.1}", self.integration_s))
        .field("line", LINES[self.line].0)
        .field("rms_pct", format!("{:.4}", 100.0 * r.rms))
        .field("reference", !off.is_empty());
        if seen {
            d = d
                .field("velocity_kms", format!("{:.2}", r.peak_kms))
                .field("peak_mhz", format!("{:.5}", r.peak_hz / 1e6))
                .field("peak_pct", format!("{:.4}", 100.0 * r.peak_ratio))
                .field("snr", format!("{:.1}", r.snr));
        }
        out.decodes.push(d);
        // the waterfall row: the processed spectrum over the band, resampled
        let n = r.ratio.len();
        if n > 0 {
            let row: Vec<f32> = (0..WATERFALL_COLS)
                .map(|x| {
                    let a = x * n / WATERFALL_COLS;
                    let b = ((x + 1) * n / WATERFALL_COLS).max(a + 1).min(n);
                    (r.ratio[a..b].iter().sum::<f64>() / (b - a) as f64) as f32
                })
                .collect();
            self.waterfall.push_back(row);
            while self.waterfall.len() > WATERFALL_ROWS {
                self.waterfall.pop_front();
            }
        }
        self.latest = Some(Integration {
            index: self.completed,
            result: r,
            spectrum: self.last.clone(),
        });
        self.images(out);
    }

    fn images(&self, out: &mut RxOutput) {
        let Some(l) = &self.latest else { return };
        let r = &l.result;
        let pct: Vec<f32> = r.ratio.iter().map(|v| (100.0 * v) as f32).collect();
        let lo_v = r.vel_kms.last().copied().unwrap_or(0.0);
        let hi_v = r.vel_kms.first().copied().unwrap_or(0.0);
        if let Some(img) = line_plot(
            "astro_spectrum",
            &format!(
                "Spectrum, % over the baseline; {:.4} - {:.4} MHz (velocity {hi_v:+.0} .. {lo_v:+.0} km/s)",
                r.freq_hz.first().copied().unwrap_or(0.0) / 1e6,
                r.freq_hz.last().copied().unwrap_or(0.0) / 1e6
            ),
            &[&pct],
            720,
            240,
        ) {
            out.images.push(img);
        }
        let rows = self.waterfall.len();
        if rows > 0 {
            let mut v = Vec::with_capacity(rows * WATERFALL_COLS);
            for row in self.waterfall.iter().rev() {
                v.extend_from_slice(row);
            }
            let rms = (r.rms as f32).max(1e-6);
            if let Some(img) = grid_image(
                "astro_waterfall",
                "Drift scan: one row per integration (newest at the top), -2 .. 6 sigma",
                &v,
                WATERFALL_COLS,
                rows,
                -2.0 * rms,
                6.0 * rms,
            ) {
                out.images.push(img);
            }
        }
    }

    fn report(&self, out: &mut RxOutput) {
        let mut rows = vec![
            vec!["Line".into(), LINES[self.line].0.into()],
            vec![
                "Bins".into(),
                format!(
                    "{} ({:.0} Hz, {:.2} km/s)",
                    self.n,
                    self.rate / self.n as f64,
                    self.rate / self.n as f64 / self.centre.max(1.0) * C_KMS
                ),
            ],
            vec![
                "Integration".into(),
                format!("{:.0} of {:.0} s", self.done_s(), self.integration_s),
            ],
            vec!["Completed".into(), self.completed.to_string()],
            vec!["Input power".into(), format!("{:.1} dBFS", self.power_db)],
            vec![
                "Reference (off)".into(),
                if self.reference.is_empty() {
                    "none".into()
                } else if self.use_reference {
                    "in use".into()
                } else {
                    "stored, not used".into()
                },
            ],
        ];
        if let Some(l) = &self.latest {
            let r = &l.result;
            rows.push(vec![
                "Peak".into(),
                format!(
                    "{:+.2} km/s, {:.5} MHz, {:.3} %, S/N {:.1}",
                    r.peak_kms,
                    r.peak_hz / 1e6,
                    100.0 * r.peak_ratio,
                    r.snr
                ),
            ]);
            rows.push(vec![
                "Noise (rms)".into(),
                format!("{:.4} %", 100.0 * r.rms),
            ]);
        }
        out.tables.push(TableOut {
            key: "astro_stats".into(),
            title: "Radio astronomy".into(),
            columns: vec!["".into(), "".into()],
            rows,
        });
    }
}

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
const SLOPE: f64 = 0.30;
const CURVE: f64 = -0.10;
const L: usize = 65536;

/// Test signal for a radio tuned to the hydrogen line: Gaussian noise (rms 0.2) whose spectrum has a sloped, slightly
/// curved baseline, plus a weak Gaussian line at SYNTH_LINE_KMS (none when line_db is None: off source).
pub struct AstroGen {
    gain: Vec<f64>,
    blk: Vec<Cd>,
    pos: usize,
    rng: Rng,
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
    fn next(&mut self) {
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
