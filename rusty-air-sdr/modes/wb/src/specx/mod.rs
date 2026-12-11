// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Spectrum explorer: an averaged spectrum of the whole capture, its noise
//! floor, band occupancy and the list of signals in it, each measured
//! (bandwidths, channel power, SNR, symbol rate of flat-topped carriers).
//! Port of core/src/specx/specx_rx.cpp, specx_measure.cpp and specx_gen.cpp.

use crate::common::{Rng, Win, db, freq_text, parse_f64, rrc_taps};
use crate::frames::Framer;
use crate::measure::{Floor, Measure, SpecView, detect, fit_floor, measure};
use crate::plot::{self, Canvas, Waterfall};
use rusty_air_sdr_core::{
    Complex32, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("spectrum_explorer");
pub const RATE: f64 = 10e6;

const FFT_SIZES: &[&str] = &[
    "256", "512", "1024", "2048", "4096", "8192", "16384", "32768", "65536",
];

/// Settings.
#[derive(Clone, Debug)]
struct Cfg {
    fft: usize,
    avg: u32,
    thr_db: f64,
    min_bins: usize,
    /// Measurement region relative to the tuned frequency (both 0: off).
    region_lo: f64,
    region_hi: f64,
}

impl Default for Cfg {
    fn default() -> Self {
        Cfg {
            fft: 4096,
            avg: 4,
            thr_db: 6.0,
            min_bins: 3,
            region_lo: 0.0,
            region_hi: 0.0,
        }
    }
}

/// The latest results, for status and tests.
#[derive(Clone, Debug, Default)]
pub struct SpecxResult {
    pub floor_db: f64,
    pub peak_db: f64,
    pub peak_offset_hz: f64,
    pub power_db: f64,
    pub occupancy: f64,
    pub signals: Vec<Measure>,
    pub region: Option<Measure>,
}

pub struct SpecxReceiver {
    rate: f64,
    cfg: Cfg,
    framer: Framer,
    acc: Vec<f64>,
    frames: u64,
    power: f64,
    n_power: u64,
    centre: Hz,
    wf: Waterfall,
    last: Option<SpecxResult>,
    published: u64,
}

impl SpecxReceiver {
    pub fn new() -> SpecxReceiver {
        SpecxReceiver::with_rate(RATE)
    }

    /// A receiver for input at `rate` (tests use lower rates).
    pub fn with_rate(rate: f64) -> SpecxReceiver {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            RATE
        };
        let cfg = Cfg::default();
        SpecxReceiver {
            rate,
            framer: Framer::new(cfg.fft, Win::BlackmanHarris, rate, 4e6),
            acc: vec![0.0; cfg.fft],
            cfg,
            frames: 0,
            power: 0.0,
            n_power: 0,
            centre: 0.0,
            wf: Waterfall::new(512, 160),
            last: None,
            published: 0,
        }
    }

    pub fn result(&self) -> Option<&SpecxResult> {
        self.last.as_ref()
    }

    fn rebuild(&mut self) {
        self.framer = Framer::new(self.cfg.fft, Win::BlackmanHarris, self.rate, 4e6);
        self.acc = vec![0.0; self.framer.size()];
        self.frames = 0;
        self.power = 0.0;
        self.n_power = 0;
        self.last = None;
    }

    fn publish(&mut self, acc: &[f64], out: &mut RxOutput) {
        let n = acc.len();
        let bin = self.rate / n as f64;
        let s: Vec<f32> = acc.iter().map(|&p| db(p) as f32).collect();
        let v = SpecView {
            db: &s,
            f0: -self.rate / 2.0,
            bin_hz: bin,
            enbw: self.framer.enbw(),
        };
        let fl: Floor = fit_floor(&v);
        let mut pk = 0;
        for (k, x) in s.iter().enumerate() {
            if *x > s[pk] {
                pk = k;
            }
        }
        let signals = detect(&v, self.cfg.thr_db, self.cfg.min_bins, 64);
        // occupancy: bins standing thr over the floor (smoothed over 3)
        let mut occ = 0usize;
        for k in 0..n {
            let a = k.saturating_sub(1);
            let b = (k + 1).min(n - 1);
            let m = db((a..=b).map(|j| acc[j]).sum::<f64>() / (b - a + 1) as f64);
            if m > fl.at(k as f64) + self.cfg.thr_db {
                occ += 1;
            }
        }
        let region = (self.cfg.region_hi > self.cfg.region_lo)
            .then(|| measure(&v, self.cfg.region_lo, self.cfg.region_hi, Some(&fl)))
            .filter(|m| m.valid);
        let res = SpecxResult {
            floor_db: fl.at(n as f64 / 2.0),
            peak_db: s[pk] as f64,
            peak_offset_hz: v.freq(pk as f64),
            power_db: if self.n_power > 0 {
                db(self.power / self.n_power as f64)
            } else {
                -200.0
            },
            occupancy: occ as f64 / n as f64,
            signals,
            region,
        };
        self.power = 0.0;
        self.n_power = 0;
        self.emit(&s, &fl, &res, out);
        self.last = Some(res);
        self.published += 1;
    }

    fn emit(&mut self, s: &[f32], fl: &Floor, r: &SpecxResult, out: &mut RxOutput) {
        let n = s.len();
        let top = ((r.peak_db / 10.0).ceil() * 10.0 + 10.0) as f32;
        let bottom = top - 100.0;
        let mut c = Canvas::new(1024, 300, plot::BG);
        let (rate, cw) = (self.rate, c.w as f64);
        let x_of = |hz: f64| ((hz / rate + 0.5) * cw) as i64;
        for m in &r.signals {
            let (a, b) = (
                x_of(m.centre_hz - m.bw3_hz / 2.0),
                x_of(m.centre_hz + m.bw3_hz / 2.0),
            );
            c.band(a, b, plot::BAND);
        }
        c.grid(10, 10);
        let floor: Vec<f32> = (0..n).map(|k| fl.at(k as f64) as f32).collect();
        plot::trace(&mut c, &floor, bottom, top, plot::GRID);
        plot::trace(&mut c, s, bottom, top, plot::LIVE);
        out.images.push(c.image(
            "specx_spectrum",
            format!(
                "Spectrum: {} span, ref {top:.0} dBFS, 10 dB/div, RBW {:.1} Hz",
                freq_text(self.rate),
                self.rate / n as f64
            ),
        ));
        self.wf.push(s, bottom + 20.0, top - 10.0);
        out.images
            .push(self.wf.image("specx_waterfall", "Waterfall".into()));
        let abs = |hz: f64| freq_text(self.centre + hz);
        let rows = r
            .signals
            .iter()
            .enumerate()
            .map(|(i, m)| {
                vec![
                    (i + 1).to_string(),
                    abs(m.centre_hz),
                    format!("{:+.3} kHz", m.centre_hz / 1e3),
                    freq_text(m.bw3_hz),
                    freq_text(m.obw_hz),
                    format!("{:.1}", m.power_db),
                    format!("{:.1}", m.peak_db),
                    format!("{:.1}", m.snr_db),
                    if m.flat_top {
                        format!(
                            "{} (ro {:.2})",
                            freq_text(m.sym_rate_best).replace("Hz", "Bd"),
                            m.roll_off
                        )
                    } else {
                        "-".into()
                    },
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "specx_signals".into(),
            title: format!(
                "Signals ({} over the floor + {:.0} dB)",
                r.signals.len(),
                self.cfg.thr_db
            ),
            columns: [
                "#",
                "Frequency",
                "Offset",
                "BW -3 dB",
                "OBW 99 %",
                "Power dBFS",
                "Peak dBFS",
                "SNR dB",
                "Symbol rate",
            ]
            .map(String::from)
            .to_vec(),
            rows,
        });
        let mut rows = vec![
            vec![
                "Sample rate".into(),
                freq_text(self.rate).replace("Hz", "sps"),
            ],
            vec![
                "FFT / RBW".into(),
                format!("{n} bins, {:.1} Hz", self.rate / n as f64),
            ],
            vec!["ENBW".into(), format!("{:.2} bins", self.framer.enbw())],
            vec!["Averaging".into(), self.cfg.avg.to_string()],
            vec![
                "Noise floor".into(),
                format!("{:.1} dBFS / bin", r.floor_db),
            ],
            vec![
                "Peak".into(),
                format!("{:.1} dBFS at {}", r.peak_db, abs(r.peak_offset_hz)),
            ],
            vec!["Total power".into(), format!("{:.1} dBFS", r.power_db)],
            vec!["Occupancy".into(), format!("{:.1} %", r.occupancy * 100.0)],
        ];
        if let Some(m) = &r.region {
            rows.push(vec![
                "Region".into(),
                format!("{} .. {}", abs(m.lo_hz), abs(m.hi_hz)),
            ]);
            rows.push(vec![
                "Region power".into(),
                format!("{:.2} dBFS", m.power_db),
            ]);
            rows.push(vec![
                "Region BW -3 / -26 dB".into(),
                format!("{} / {}", freq_text(m.bw3_hz), freq_text(m.bw26_hz)),
            ]);
            rows.push(vec!["Region OBW 99 %".into(), freq_text(m.obw_hz)]);
            rows.push(vec!["Region SNR".into(), format!("{:.1} dB", m.snr_db)]);
        }
        out.tables.push(TableOut {
            key: "specx_band".into(),
            title: "Band".into(),
            columns: vec!["Quantity".into(), "Value".into()],
            rows,
        });
    }
}

impl Default for SpecxReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Receiver for SpecxReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for v in iq {
            if crate::common::finite(*v) {
                let p = v.norm_sqr() as f64;
                if p.is_finite() {
                    self.power += p;
                    self.n_power += 1;
                }
            }
        }
        let avg = self.cfg.avg.max(1) as u64;
        // an update about 5 times a second, counted in frames (so block sizes do not matter)
        let per_frame = self.framer.size() + self.framer.gap();
        let every = ((self.rate / 5.0) / per_frame as f64).max(1.0) as u64;
        let frames = &mut self.frames;
        let acc = &mut self.acc;
        let mut snap: Option<Vec<f64>> = None;
        self.framer.push(iq, |p| {
            let a = if *frames == 0 {
                1.0
            } else {
                1.0 / (*frames + 1).min(avg) as f64
            };
            for (x, &y) in acc.iter_mut().zip(p) {
                let y = if y.is_finite() { y.min(1e30) } else { 0.0 };
                *x += a * (y - *x);
            }
            *frames += 1;
            if (*frames).is_multiple_of(every) {
                snap = Some(acc.clone());
            }
        });
        if let Some(s) = snap {
            self.publish(&s, out);
        }
    }

    fn status(&self) -> RxStatus {
        match &self.last {
            None => RxStatus {
                text: "spectrum: waiting for samples".into(),
                ..RxStatus::default()
            },
            Some(r) => RxStatus {
                locked: !r.signals.is_empty(),
                level_db: r.power_db as f32,
                snr_db: r.signals.iter().map(|m| m.snr_db as f32).reduce(f32::max),
                text: format!(
                    "{} signals, floor {:.1} dBFS, peak {:.1} dBFS at {:+.1} kHz, occupancy {:.1} %",
                    r.signals.len(),
                    r.floor_db,
                    r.peak_db,
                    r.peak_offset_hz / 1e3,
                    r.occupancy * 100.0
                ),
                decodes: 0,
            },
        }
    }

    fn reset(&mut self) {
        self.rebuild();
    }

    fn params(&self) -> Vec<Param> {
        let h = self.rate / 2.0;
        vec![
            Param::choice("fft", "FFT size", &self.cfg.fft.to_string(), FFT_SIZES),
            Param::int("avg", "Averaging (frames)", self.cfg.avg as i64, 1, 100),
            Param::float(
                "threshold",
                "Detection threshold over floor, dB",
                self.cfg.thr_db,
                1.0,
                40.0,
            ),
            Param::int(
                "min_bins",
                "Smallest signal, bins",
                self.cfg.min_bins as i64,
                1,
                1000,
            ),
            Param::float(
                "region_lo",
                "Measure from, Hz (offset)",
                self.cfg.region_lo,
                -h,
                h,
            ),
            Param::float(
                "region_hi",
                "Measure to, Hz (offset; = from: off)",
                self.cfg.region_hi,
                -h,
                h,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let h = self.rate / 2.0;
        match key {
            "fft" => {
                let p = self.params().into_iter().find(|p| p.key == "fft");
                if let Some(p) = p {
                    p.kind.check(value)?;
                }
                let n: usize = value.parse().unwrap_or(4096);
                if n != self.cfg.fft {
                    self.cfg.fft = n;
                    self.rebuild();
                }
            }
            "avg" => self.cfg.avg = parse_f64(value, 1.0, 100.0)?.round() as u32,
            "threshold" => self.cfg.thr_db = parse_f64(value, 1.0, 40.0)?,
            "min_bins" => self.cfg.min_bins = parse_f64(value, 1.0, 1000.0)?.round() as usize,
            "region_lo" => self.cfg.region_lo = parse_f64(value, -h, h)?,
            "region_hi" => self.cfg.region_hi = parse_f64(value, -h, h)?,
            _ => {
                return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        if f.is_finite() {
            self.centre = f;
        }
    }
}

mod generator;
#[cfg(test)]
mod tests;

pub use generator::*;
