// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Spectrum analyser: sweeps of the captured band at a chosen resolution
//! bandwidth (RBW, the FFT bin) and video bandwidth (VBW: FFT frames averaged
//! per sweep), live / peak-hold / averaged traces, the LO spur at DC removed,
//! two markers that snap to the nearest peak with their delta, channel power
//! and 99 % occupied bandwidth of a channel, and the band allocation label.
//! Port of core/src/specan/specan_rx.cpp, specan_dsp.cpp, specan_res.h,
//! specan_gen.cpp and app/specan/specan_markers.h, for one band (no retuning).

use crate::common::{Rng, Win, db, finite, freq_text, lin, parse_bool, parse_f64, percentile};
use crate::frames::Framer;
use crate::measure::{Measure, SpecView, measure};
use crate::plot::{self, Canvas, Waterfall};
use rusty_air_sdr_core::{
    Complex32, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_dsp::ComplexFir;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("spectrum_analyser");
pub const RATE: f64 = 10e6;

/// Largest FFT (finest RBW = rate / 65536).
const MAX_FFT: usize = 65536;
/// Bins either side of the clicked one a marker moves to reach the peak.
pub const SNAP_BINS: i64 = 5;

/// The FFT size that gives the widest bin not over `want_hz` (1 % slack),
/// 64 ..= 65536, and the bin width that results.
pub fn pick_res(want_hz: f64, rate: f64) -> (usize, f64) {
    if !(rate > 0.0) || !(want_hz > 0.0) {
        return (64, rate.max(1.0) / 64.0);
    }
    let mut n = 64;
    while n < MAX_FFT && rate / n as f64 > want_hz * 1.01 {
        n *= 2;
    }
    (n, rate / n as f64)
}

#[derive(Clone, Debug)]
struct Cfg {
    rbw: f64,
    vbw: f64,
    avg_n: u32,
    spurs: bool,
    markers: u8,
    m_a: f64,
    m_b: f64,
    ch_centre: f64,
    ch_width: f64,
}

/// The latest sweep's numbers, for status and tests.
#[derive(Clone, Debug, Default)]
pub struct SpecanResult {
    pub bin_hz: f64,
    pub frames_per_sweep: usize,
    pub sweeps: u64,
    pub peak: Point,
    pub marker_a: Option<Point>,
    pub marker_b: Option<Point>,
    pub channel: Option<Measure>,
    pub floor_db: f64,
}

pub struct SpecanReceiver {
    rate: f64,
    cfg: Cfg,
    framer: Framer,
    acc: Vec<f64>,
    frames: usize,
    per_sweep: usize,
    pub_every: u64,
    pub traces: Traces,
    centre: Hz,
    wf: Waterfall,
    last: Option<SpecanResult>,
}

impl SpecanReceiver {
    pub fn new() -> SpecanReceiver {
        SpecanReceiver::with_rate(RATE)
    }

    pub fn with_rate(rate: f64) -> SpecanReceiver {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            RATE
        };
        let cfg = Cfg {
            rbw: 10e3,
            vbw: 2.5e3,
            avg_n: 8,
            spurs: true,
            markers: 0,
            m_a: 0.0,
            m_b: 0.0,
            ch_centre: 0.0,
            ch_width: rate * 0.1,
        };
        let mut r = SpecanReceiver {
            rate,
            cfg,
            framer: Framer::new(64, Win::Hann, rate, 4e6),
            acc: Vec::new(),
            frames: 0,
            per_sweep: 1,
            pub_every: 1,
            traces: Traces::default(),
            centre: 100e6,
            wf: Waterfall::new(512, 160),
            last: None,
        };
        r.rebuild();
        r
    }

    pub fn result(&self) -> Option<&SpecanResult> {
        self.last.as_ref()
    }

    /// The bin width in use (the RBW the FFT gives).
    pub fn bin_hz(&self) -> f64 {
        self.rate / self.framer.size() as f64
    }

    fn rebuild(&mut self) {
        let (n, bin) = pick_res(self.cfg.rbw, self.rate);
        // the C++ app caps the samples a second through the FFT at its own rate; here 4 Msps
        self.framer = Framer::new(n, Win::Hann, self.rate, 4e6);
        self.acc = vec![0.0; n];
        self.frames = 0;
        // VBW: frames averaged per sweep, RBW / VBW (at least 1)
        self.per_sweep = ((bin / self.cfg.vbw.max(1e-3)).round() as usize).clamp(1, 4096);
        let sweep_samples = (self.per_sweep * (n + self.framer.gap())) as f64;
        self.pub_every = ((self.rate / 10.0) / sweep_samples).max(1.0) as u64;
        self.traces = Traces {
            avg_n: self.cfg.avg_n,
            ..Traces::default()
        };
        self.last = None;
    }

    fn finish_sweep(&mut self, out: &mut RxOutput) {
        let n = self.acc.len();
        let k = 1.0 / self.frames.max(1) as f64;
        let mut d: Vec<f32> = self.acc.iter().map(|&p| db(p * k) as f32).collect();
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.frames = 0;
        if self.cfg.spurs {
            // the C++ width: max(grid bin, 3 FFT bins); here the grid is the FFT
            remove_spur(&mut d, n / 2, 3, 3.0);
        }
        self.traces.avg_n = self.cfg.avg_n;
        self.traces.update(&d);
        if self.traces.sweeps.is_multiple_of(self.pub_every) {
            self.publish(out);
        }
    }

    fn publish(&mut self, out: &mut RxOutput) {
        let t = &self.traces;
        let n = t.live.len();
        let bin = self.bin_hz();
        let lo = -self.rate / 2.0;
        let mut pk = 0;
        for i in 0..n {
            if t.live[i] > t.live[pk] {
                pk = i;
            }
        }
        let peak = Point {
            hz: lo + pk as f64 * bin,
            db: t.live[pk],
        };
        let snap = |hz: f64| snap_to_peak(&t.live, lo, bin, hz, SNAP_BINS);
        let ma = (self.cfg.markers >= 1)
            .then(|| snap(self.cfg.m_a))
            .flatten();
        let mb = (self.cfg.markers >= 2)
            .then(|| snap(self.cfg.m_b))
            .flatten();
        let v = SpecView {
            db: &t.avg,
            f0: lo,
            bin_hz: bin,
            enbw: self.framer.enbw(),
        };
        let channel = (self.cfg.ch_width > 0.0)
            .then(|| {
                measure(
                    &v,
                    self.cfg.ch_centre - self.cfg.ch_width / 2.0,
                    self.cfg.ch_centre + self.cfg.ch_width / 2.0,
                    None,
                )
            })
            .filter(|m| m.valid);
        let mut tmp = t.live.clone();
        let floor_db = percentile(&mut tmp, 0.2) as f64;
        let res = SpecanResult {
            bin_hz: bin,
            frames_per_sweep: self.per_sweep,
            sweeps: t.sweeps,
            peak,
            marker_a: ma,
            marker_b: mb,
            channel,
            floor_db,
        };
        // pictures
        let top = ((peak.db / 10.0).ceil() * 10.0 + 10.0).clamp(-150.0, 50.0);
        let bottom = top - 100.0;
        let mut c = Canvas::new(1024, 320, plot::BG);
        let (rate, cw) = (self.rate, c.w as f64);
        let x_of = |hz: f64| ((hz / rate + 0.5) * cw) as i64;
        if let Some(m) = &res.channel {
            c.band(x_of(m.lo_hz), x_of(m.hi_hz), plot::BAND);
        }
        c.grid(10, 10);
        plot::trace(&mut c, &t.avg, bottom, top, plot::AVG);
        plot::trace(&mut c, &t.peak, bottom, top, plot::PEAK);
        plot::trace(&mut c, &t.live, bottom, top, plot::LIVE);
        for (m, col) in [(ma, plot::MARK_A), (mb, plot::MARK_B)] {
            if let Some(p) = m {
                c.vline(x_of(p.hz), col);
            }
        }
        out.images.push(c.image(
            "specan_traces",
            format!(
                "Live (yellow), peak (red), average (blue): {} span at {}, ref {top:.0} dBFS, 10 dB/div, RBW {:.1} Hz, VBW {:.1} Hz",
                freq_text(self.rate),
                freq_text(self.centre),
                bin,
                bin / self.per_sweep as f64
            ),
        ));
        self.wf.push(&t.live, bottom + 20.0, top - 10.0);
        out.images
            .push(self.wf.image("specan_waterfall", "Waterfall".into()));
        let abs = |hz: f64| freq_text(self.centre + hz);
        let mut rows = vec![vec![
            "Peak".into(),
            abs(peak.hz),
            format!("{:.2} dBFS", peak.db),
        ]];
        if let Some(a) = ma {
            rows.push(vec![
                "Marker A".into(),
                abs(a.hz),
                format!("{:.2} dBFS", a.db),
            ]);
        }
        if let Some(b) = mb {
            rows.push(vec![
                "Marker B".into(),
                abs(b.hz),
                format!("{:.2} dBFS", b.db),
            ]);
        }
        if let (Some(a), Some(b)) = (ma, mb) {
            rows.push(vec![
                "Delta B - A".into(),
                format!("{:+.1} Hz", b.hz - a.hz),
                format!("{:+.2} dB", b.db - a.db),
            ]);
        }
        out.tables.push(TableOut {
            key: "specan_markers".into(),
            title: "Markers".into(),
            columns: ["Marker", "Frequency", "Level"].map(String::from).to_vec(),
            rows,
        });
        let mut rows = vec![
            vec!["Centre".into(), freq_text(self.centre)],
            vec!["Span".into(), freq_text(self.rate)],
            vec![
                "RBW (bin)".into(),
                format!(
                    "{bin:.1} Hz ({} point FFT, Hann, ENBW {:.2} bins)",
                    n,
                    self.framer.enbw()
                ),
            ],
            vec![
                "VBW".into(),
                format!(
                    "{:.1} Hz ({} FFTs a sweep)",
                    bin / self.per_sweep as f64,
                    self.per_sweep
                ),
            ],
            vec!["Sweeps".into(), t.sweeps.to_string()],
            vec!["Average of".into(), format!("{} sweeps", self.cfg.avg_n)],
            vec!["Noise floor".into(), format!("{floor_db:.1} dBFS / bin")],
        ];
        if let Some(b) = allocation_at(self.centre / 1e6) {
            rows.push(vec!["Band".into(), format!("{}: {}", b.name, b.what)]);
        }
        if let Some(m) = &res.channel {
            rows.push(vec![
                "Channel".into(),
                format!("{} .. {}", abs(m.lo_hz), abs(m.hi_hz)),
            ]);
            rows.push(vec![
                "Channel power".into(),
                format!("{:.2} dBFS", m.power_db),
            ]);
            rows.push(vec![
                "Occupied BW 99 %".into(),
                format!("{} at {}", freq_text(m.obw_hz), abs(m.obw_centre_hz)),
            ]);
            rows.push(vec![
                "BW -3 / -26 dB".into(),
                format!("{} / {}", freq_text(m.bw3_hz), freq_text(m.bw26_hz)),
            ]);
            rows.push(vec!["Channel SNR".into(), format!("{:.1} dB", m.snr_db)]);
        }
        out.tables.push(TableOut {
            key: "specan_measure".into(),
            title: "Measurements".into(),
            columns: vec!["Quantity".into(), "Value".into()],
            rows,
        });
        self.last = Some(res);
    }
}

impl Default for SpecanReceiver {
    fn default() -> Self {
        Self::new()
    }
}

mod bands;
mod generator;
mod receiver;
#[cfg(test)]
mod tests;
mod trace;

pub use bands::*;
pub use generator::*;
pub use trace::*;
