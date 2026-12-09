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
use onair_core::{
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
                return Err(onair_core::Error::Unsupported(format!(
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

/// Test signal: a root-raised-cosine QPSK carrier (roll-off 0.35, symbol rate
/// fs / 16) at -0.2 fs and amplitude 0.1, and a CW carrier at +0.15 fs of
/// amplitude 0.03, in white noise (SNR of the QPSK carrier in its band).
pub struct SpecxGen {
    rate: f64,
    h: Vec<f32>,
    sym: Vec<Complex32>,
    k: u64,
    lfsr: u32,
    sigma2: f64,
    rng: Rng,
}

pub const QPSK_OFFSET: f64 = -0.2;
pub const CW_OFFSET: f64 = 0.15;
pub const SYM_DIV: usize = 16;

impl SpecxGen {
    pub fn new(rate: f64, snr_db: f64) -> SpecxGen {
        let h = rrc_taps(0.35, SYM_DIV as f64, 12);
        // the RRC taps have unit energy; scale for unit-power output with unit-power symbols
        let g = (SYM_DIV as f32).sqrt();
        let h: Vec<f32> = h.iter().map(|v| v * g).collect();
        let span = h.len().div_ceil(SYM_DIV) + 1;
        let amp: f64 = 0.1;
        let sigma2 = amp * amp / 10f64.powf(snr_db / 10.0) * SYM_DIV as f64;
        SpecxGen {
            rate,
            h,
            sym: vec![Complex32::default(); span],
            k: 0,
            lfsr: 1,
            sigma2: if snr_db >= 150.0 { 0.0 } else { sigma2 },
            rng: Rng::new(7),
        }
    }
}

impl Generator for SpecxGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let _ = self.rate;
        let span = self.sym.len();
        for o in out.iter_mut() {
            if self.k.is_multiple_of(SYM_DIV as u64) {
                self.lfsr = self.lfsr.wrapping_mul(1_103_515_245).wrapping_add(12345);
                let b = (self.lfsr >> 16) & 3;
                self.sym.rotate_left(1);
                self.sym[span - 1] = Complex32::new(
                    if b & 1 == 1 {
                        std::f32::consts::FRAC_1_SQRT_2
                    } else {
                        -std::f32::consts::FRAC_1_SQRT_2
                    },
                    if b & 2 == 2 {
                        std::f32::consts::FRAC_1_SQRT_2
                    } else {
                        -std::f32::consts::FRAC_1_SQRT_2
                    },
                );
            }
            let ph = (self.k % SYM_DIV as u64) as usize;
            let mut v = Complex32::default();
            for j in 0..span {
                let idx = (span - 1 - j) * SYM_DIV + ph;
                if idx < self.h.len() {
                    v += self.sym[j] * self.h[idx];
                }
            }
            let t = self.k as f64;
            let aq = 2.0 * PI * (QPSK_OFFSET * t).rem_euclid(1.0);
            let ac = 2.0 * PI * (CW_OFFSET * t).rem_euclid(1.0);
            let q = Complex32::new(aq.cos() as f32, aq.sin() as f32);
            let c = Complex32::new(ac.cos() as f32, ac.sin() as f32);
            *o = v * q * 0.1 + c * 0.03;
            if self.sigma2 > 0.0 {
                *o += self.rng.cnoise(self.sigma2);
            }
            self.k += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(rate: f64, snr: f64, blk: usize, secs: f64) -> (SpecxReceiver, RxOutput) {
        let mut g = SpecxGen::new(rate, snr);
        let mut rx = SpecxReceiver::with_rate(rate);
        rx.set_tuning(433.92e6, 0.0);
        let mut x = vec![Complex32::default(); (rate * secs) as usize];
        g.generate(&mut x);
        let mut out = RxOutput::default();
        let mut last = RxOutput::default();
        for c in x.chunks(blk) {
            out.clear();
            rx.process(c, &mut out);
            if !out.tables.is_empty() {
                std::mem::swap(&mut out, &mut last);
            }
        }
        (rx, last)
    }

    /// QPSK at fs / 16 and a CW carrier at 20 dB SNR: both found and measured.
    #[test]
    fn finds_and_measures_the_test_signals() {
        let rate = 1e6;
        let (rx, out) = run(rate, 20.0, 4096, 0.6);
        let r = rx.result().expect("published");
        assert_eq!(r.signals.len(), 2, "{:?}", r.signals);
        let q = &r.signals[0];
        let rs = rate / SYM_DIV as f64;
        assert!(
            (q.centre_hz - QPSK_OFFSET * rate).abs() < 0.01 * rs,
            "centre {}",
            q.centre_hz
        );
        assert!((q.bw3_hz - rs).abs() < 0.05 * rs, "bw3 {}", q.bw3_hz);
        assert!(q.flat_top, "flat top");
        assert!((q.sym_rate_best - rs).abs() < 0.05 * rs);
        assert!(
            (q.obw_hz - rs * crate::measure::tests::rc_obw(0.35)).abs() < 0.05 * rs,
            "obw {}",
            q.obw_hz
        );
        // the carrier's power is -20 dBFS (amplitude 0.1)
        assert!((q.power_db + 20.0).abs() < 1.0, "power {}", q.power_db);
        let c = &r.signals[1];
        assert!((c.peak_hz - CW_OFFSET * rate).abs() < 2.0 * rate / 4096.0);
        assert!(
            (c.peak_db - 20.0 * 0.03f64.log10()).abs() < 1.0,
            "cw {}",
            c.peak_db
        );
        assert!(!c.flat_top);
        assert!(
            r.occupancy > 0.05 && r.occupancy < 0.2,
            "occ {}",
            r.occupancy
        );
        assert_eq!(out.tables.len(), 2);
        assert!(out.images.iter().all(|i| i.is_valid()));
        assert_eq!(out.tables[0].rows.len(), 2);
        assert!(
            out.tables[0].rows[0][1].contains("433.7"),
            "{:?}",
            out.tables[0].rows[0]
        );
        assert!(rx.status().locked);
    }

    #[test]
    fn noise_only_has_no_signals() {
        let mut rx = SpecxReceiver::with_rate(1e6);
        let mut rng = Rng::new(9);
        let x: Vec<Complex32> = (0..300_000).map(|_| rng.cnoise(1e-3)).collect();
        let mut out = RxOutput::default();
        rx.process(&x, &mut out);
        let r = rx.result().unwrap();
        assert!(r.signals.is_empty(), "{:?}", r.signals);
        // per bin: the power times the window's noise bandwidth (2.0 bins for Blackman-Harris) over N
        assert!(
            (r.floor_db - db(1e-3 * 2.0 / 4096.0)).abs() < 1.0,
            "floor {}",
            r.floor_db
        );
    }

    #[test]
    fn block_sizes_agree() {
        let a = run(1e6, 20.0, 4096, 0.25)
            .0
            .result()
            .unwrap()
            .signals
            .clone();
        for blk in [1, 37] {
            let b = run(1e6, 20.0, blk, 0.25)
                .0
                .result()
                .unwrap()
                .signals
                .clone();
            assert_eq!(a.len(), b.len());
            for (x, y) in a.iter().zip(&b) {
                assert!(
                    (x.centre_hz - y.centre_hz).abs() < 1.0
                        && (x.power_db - y.power_db).abs() < 0.2
                );
            }
        }
    }

    #[test]
    fn settings_and_bad_input() {
        let mut rx = SpecxReceiver::with_rate(1e6);
        assert!(rx.set_param("fft", "1000").is_err());
        assert!(rx.set_param("fft", "1024").is_ok());
        assert!(rx.set_param("avg", "NaN").is_err());
        assert!(rx.set_param("region_lo", "-300000").is_ok());
        assert!(rx.set_param("region_hi", "-100000").is_ok());
        let mut out = RxOutput::default();
        let mut x = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
        x[3] = Complex32::new(1e30, -1e30);
        rx.process(&x, &mut out);
        rx.process(&[], &mut out);
        let mut rng = Rng::new(1);
        let y: Vec<Complex32> = (0..300_000)
            .map(|_| Complex32::new(rng.gauss() as f32 * 1e20, rng.uniform() as f32))
            .collect();
        rx.process(&y, &mut out);
        let _ = rx.status();
        let (rx, _) = run(1e6, 20.0, 4096, 0.3);
        let mut rx = rx;
        rx.set_param("region_lo", "-300000").unwrap();
        rx.set_param("region_hi", "-100000").unwrap();
        let mut g = SpecxGen::new(1e6, 20.0);
        let mut x = vec![Complex32::default(); 300_000];
        g.generate(&mut x);
        rx.process(&x, &mut out);
        let m = rx.result().unwrap().region.clone().expect("region");
        assert!((m.power_db + 20.0).abs() < 1.0, "{}", m.power_db);
    }
}
