// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Ionospheric sounders (HF chirp ionosondes and oblique sounders): no decoder, a tool that detects the linear sweeps
//! passing through the captured span, measures their rate, period and start offset, and builds an ionogram (group
//! range against frequency) of each sounder. Port of core/src/iono/iono_rx.cpp, iono_dsp.cpp and iono_gen.cpp.

pub mod dsp;

#[cfg(test)]
mod tests;

use crate::util::{Rng, grid_image};
use dsp::{BAND_HZ, COL_HZ, COLS, DELAY_BIN, Processor, ROWS};
use num_complex::Complex;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use std::f64::consts::PI;
use std::time::{SystemTime, UNIX_EPOCH};

pub const ID: ModeId = ModeId("ionospheric_sounders");
/// The receiver's input rate (a HackRF at 20 MHz covers 1 .. 19 MHz; 2 MHz gives a 1.8 MHz window).
pub const RATE: f64 = 2_000_000.0;
/// Where the test signal places the sweeps (the radio tuned here).
pub const DEFAULT_MHZ: f64 = 2.0;

fn wall_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

pub struct IonoRx {
    rate: f64,
    centre: Hz,
    proc: Processor,
    /// Times from the computer clock (UTC) instead of from 0 at the first sample.
    clock: bool,
    started: bool,
    since_out: u64,
    seen_events: usize,
    locked: bool,
    selected: Option<usize>,
}

impl IonoRx {
    pub fn new(rate: f64) -> IonoRx {
        let rate = if rate.is_finite() && rate >= 10_000.0 {
            rate
        } else {
            RATE
        };
        IonoRx {
            rate,
            centre: DEFAULT_MHZ * 1e6,
            proc: Processor::new(rate, DEFAULT_MHZ * 1e6, 0.0),
            clock: true,
            started: false,
            since_out: 0,
            seen_events: 0,
            locked: true,
            selected: None,
        }
    }
    /// Stream time from 0 (a file or the test signal) instead of the computer clock.
    pub fn stream_time(mut self) -> IonoRx {
        self.clock = false;
        self
    }
    pub fn processor(&self) -> &Processor {
        &self.proc
    }

    fn start(&mut self) {
        let origin = if self.clock { wall_s() } else { 0.0 };
        let mut p = Processor::new(self.rate, self.centre, origin);
        p.locked = self.locked;
        p.selected = self.selected;
        self.proc = p;
        self.started = true;
        self.seen_events = 0;
    }

    fn report(&self, out: &mut RxOutput) {
        let p = &self.proc;
        let sounders = p.sounders();
        out.tables.push(TableOut {
            key: "iono_sounders".into(),
            title: "Chirp sounders".into(),
            columns: [
                "Id",
                "Rate kHz/s",
                "Period s",
                "Offset s",
                "Sweeps",
                "Missed",
                "SNR dB",
                "Heard MHz",
                "Next start",
                "Active",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: sounders
                .iter()
                .map(|s| {
                    vec![
                        s.id.to_string(),
                        format!("{:.0}", s.rate_hz / 1e3),
                        if s.period_s > 0.0 {
                            format!("{:.0}", s.period_s)
                        } else {
                            "-".into()
                        },
                        if s.period_s > 0.0 {
                            format!("{:.2}", s.offset_s)
                        } else {
                            "-".into()
                        },
                        s.sweeps.to_string(),
                        s.missed.to_string(),
                        format!("{:.1}", s.snr_db),
                        format!("{:.2} - {:.2}", s.f_lo_hz / 1e6, s.f_hi_hz / 1e6),
                        if s.next_t0 > 0.0 {
                            format!("{:.1}", s.next_t0)
                        } else {
                            "-".into()
                        },
                        if s.active { "yes" } else { "" }.into(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "iono_timeline".into(),
            title: "Sweeps heard (newest first)".into(),
            columns: [
                "Start",
                "Sounder",
                "Rate kHz/s",
                "MHz",
                "SNR dB",
                "Expected",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: p
                .timeline()
                .iter()
                .rev()
                .take(50)
                .map(|e| {
                    vec![
                        format!("{:.2}", e.t0),
                        e.sounder.to_string(),
                        format!("{:.0}", e.rate_hz / 1e3),
                        format!("{:.2} - {:.2}", e.f_lo_hz / 1e6, e.f_hi_hz / 1e6),
                        format!("{:.1}", e.snr_db),
                        if e.predicted { "yes" } else { "" }.into(),
                    ]
                })
                .collect(),
        });
        if let Some(k) = p.shown()
            && let Some(io) = p.ionogram(k)
        {
            // only the columns that were swept, so a narrow capture gives a readable picture
            let swept: Vec<usize> = (0..COLS).filter(|&c| io.swept[c]).collect();
            if let (Some(&c0), Some(&c1)) = (swept.first(), swept.last()) {
                let w = c1 - c0 + 1;
                let mut v = Vec::with_capacity(w * ROWS);
                for j in (0..ROWS).rev() {
                    v.extend_from_slice(&io.db[j * COLS + c0..j * COLS + c1 + 1]);
                }
                let title = format!(
                    "Ionogram of sounder {}: {:.2} - {:.2} MHz (x), group range 0 - {:.0} km (y, bottom 0), dB over the column median",
                    sounders[k].id,
                    c0 as f64 * COL_HZ / 1e6,
                    (c1 + 1) as f64 * COL_HZ / 1e6,
                    dsp::group_range_km(ROWS as f64 * DELAY_BIN)
                );
                if let Some(img) = grid_image("iono_ionogram", &title, &v, w, ROWS, 0.0, 20.0) {
                    out.images.push(img);
                }
            }
        }
    }
}

impl Receiver for IonoRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        if !self.started {
            self.start();
        }
        self.proc.feed(iq);
        let tl = self.proc.timeline();
        if tl.len() < self.seen_events {
            self.seen_events = 0;
        }
        for e in &tl[self.seen_events..] {
            out.decodes.push(
                Decode::new(
                    ID,
                    format!(
                        "sounder {}: {:.0} kHz/s sweep, {:.2} - {:.2} MHz, {:.1} dB{}",
                        e.sounder,
                        e.rate_hz / 1e3,
                        e.f_lo_hz / 1e6,
                        e.f_hi_hz / 1e6,
                        e.snr_db,
                        if e.predicted { " (expected)" } else { "" }
                    ),
                )
                .field("sounder", e.sounder)
                .field("start_s", format!("{:.3}", e.t0))
                .field("rate_khz_s", format!("{:.0}", e.rate_hz / 1e3))
                .field("f_lo_mhz", format!("{:.3}", e.f_lo_hz / 1e6))
                .field("f_hi_mhz", format!("{:.3}", e.f_hi_hz / 1e6))
                .field("snr_db", format!("{:.1}", e.snr_db))
                .field("expected", e.predicted),
            );
        }
        self.seen_events = tl.len();
        self.since_out += iq.len() as u64;
        if self.since_out as f64 >= self.rate {
            self.since_out = 0;
            self.report(out);
        }
    }

    fn status(&self) -> RxStatus {
        let p = &self.proc;
        if !self.started {
            return RxStatus {
                text: "ionospheric sounders: waiting for samples".into(),
                ..Default::default()
            };
        }
        let s = p.sounders();
        let (lo, hi) = p.span();
        RxStatus {
            locked: !s.is_empty(),
            level_db: p.power_db() as f32,
            snr_db: s.iter().map(|x| x.snr_db as f32).reduce(f32::max),
            text: format!(
                "{:.2} - {:.2} MHz captured, {} sounder{} ({} with a period), {} sweeps heard, {} in the span now, {:.1} dBFS",
                lo / 1e6,
                hi / 1e6,
                s.len(),
                if s.len() == 1 { "" } else { "s" },
                s.iter().filter(|x| x.period_s > 0.0).count(),
                p.timeline().len(),
                p.active_sweeps(),
                p.power_db()
            ),
            decodes: p.timeline().len() as u64,
        }
    }

    fn reset(&mut self) {
        self.started = false;
        self.since_out = 0;
        self.proc = Processor::new(self.rate, self.centre, 0.0);
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::bool(
                "locked",
                "Sweeps start on whole seconds (GPS-timed sounders)",
                self.locked,
            ),
            Param::int(
                "sounder",
                "Ionogram of sounder (index from 0, -1 the latest heard)",
                self.selected.map(|s| s as i64).unwrap_or(-1),
                -1,
                63,
            ),
            Param::choice(
                "time",
                "Time base",
                if self.clock {
                    "computer clock"
                } else {
                    "from the first sample"
                },
                &["computer clock", "from the first sample"],
            ),
            Param::bool("clear", "Forget the sounders and ionograms", false),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        match key {
            "locked" => {
                self.locked = value == "true";
                self.proc.locked = self.locked;
            }
            "sounder" => {
                let v: i64 = value.trim().parse().unwrap_or(-1);
                self.selected = (v >= 0).then_some(v as usize);
                self.proc.selected = self.selected;
            }
            "time" => {
                self.clock = value == "computer clock";
                self.started = false;
            }
            "clear" if value == "true" => self.proc.clear(),
            _ => {}
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        if f.is_finite() && f != self.centre {
            self.centre = f;
            self.proc.set_centre(f);
        }
    }
}

// ---------------------------------------------------------------------------------------------- generator
/// A test sounder: rate, period, start offset, two ionospheric paths (delay, relative amplitude).
#[derive(Clone, Copy, Debug)]
pub struct SynthSounder {
    pub rate_hz: f64,
    pub period_s: f64,
    pub offset_s: f64,
    pub delay_s: [f64; 2],
    pub amp: [f64; 2],
}

/// A: 100 kHz/s every 30 s at +2 s; B: 500 kHz/s every 20 s at +7 s. Each sweep lasts 95 % of the period.
pub const SYNTH: [SynthSounder; 2] = [
    SynthSounder {
        rate_hz: 100e3,
        period_s: 30.0,
        offset_s: 2.0,
        delay_s: [1.6e-3, 2.4e-3],
        amp: [1.0, 0.6],
    },
    SynthSounder {
        rate_hz: 500e3,
        period_s: 20.0,
        offset_s: 7.0,
        delay_s: [1.8e-3, 2.9e-3],
        amp: [1.0, 0.5],
    },
];
/// Noise rms of the test signal.
pub const SYNTH_NOISE: f64 = 0.2;

#[derive(Clone, Copy)]
struct Path {
    r: f64,
    p: f64,
    len: f64,
    a: f64,
    u: f64,
    z: Complex<f64>,
    w: Complex<f64>,
    dw: Complex<f64>,
    on: bool,
}

/// Test signal: the two chirp sounders above, each on two paths, in Gaussian noise; time 0 at the first sample.
pub struct IonoGen {
    fs: f64,
    dt: f64,
    fc: f64,
    rng: Rng,
    paths: Vec<Path>,
    g: u64,
}

impl IonoGen {
    /// amp: of the strongest path (0.063: 10 dB under the noise per sample); centre_hz: where the radio is tuned.
    pub fn new(fs: f64, centre_hz: f64, amp: f64, seed: u64) -> IonoGen {
        let fs = if fs.is_finite() && fs >= 10_000.0 {
            fs
        } else {
            RATE
        };
        let dt = 1.0 / fs;
        let mut paths = Vec::new();
        for s in SYNTH {
            for p in 0..2 {
                let len = (BAND_HZ / s.rate_hz).min(0.95 * s.period_s);
                let mut u = (-s.delay_s[p] - s.offset_s).rem_euclid(s.period_s);
                if u > len {
                    u -= s.period_s;
                }
                paths.push(Path {
                    r: s.rate_hz,
                    p: s.period_s,
                    len,
                    a: amp * s.amp[p],
                    u,
                    z: Complex::new(0.0, 0.0),
                    w: Complex::new(1.0, 0.0),
                    dw: Complex::from_polar(1.0, 2.0 * PI * s.rate_hz * dt * dt),
                    on: false,
                });
            }
        }
        IonoGen {
            fs,
            dt,
            fc: centre_hz,
            rng: Rng::new(seed),
            paths,
            g: 0,
        }
    }
}

impl Generator for IonoGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.rng.cgauss(SYNTH_NOISE);
        }
        let (fs, dt, fc, g0) = (self.fs, self.dt, self.fc, self.g);
        for q in self.paths.iter_mut() {
            for (i, o) in out.iter_mut().enumerate() {
                let u = q.u;
                q.u += dt;
                if q.u >= q.p {
                    q.u -= q.p;
                }
                let fb = q.r * u - fc;
                if !(u >= 0.0 && u < q.len && fb.abs() < 0.5 * fs) {
                    q.on = false;
                    continue;
                }
                if !q.on || (g0 + i as u64) & 4095 == 0 {
                    let ph = 2.0 * PI * (q.r * u * u / 2.0 - fc * u).rem_euclid(1.0);
                    q.z = Complex::from_polar(q.a, ph);
                    q.w = Complex::from_polar(1.0, 2.0 * PI * (fb * dt + q.r * dt * dt / 2.0));
                    q.on = true;
                }
                *o += Complex32::new(q.z.re as f32, q.z.im as f32);
                q.z *= q.w;
                q.w *= q.dw;
            }
        }
        self.g += out.len() as u64;
    }
}
