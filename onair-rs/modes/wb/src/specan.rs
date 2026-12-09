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
use onair_core::{
    Complex32, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use onair_dsp::ComplexFir;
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

/// A band allocation (MHz) with its label.
pub struct Band {
    pub lo_mhz: f64,
    pub hi_mhz: f64,
    pub name: &'static str,
    pub what: &'static str,
}

const fn b(lo_mhz: f64, hi_mhz: f64, name: &'static str, what: &'static str) -> Band {
    Band {
        lo_mhz,
        hi_mhz,
        name,
        what,
    }
}

/// The band overlay of the C++ analyser (saAllocations).
pub const BANDS: &[Band] = &[
    b(0.1485, 0.2835, "LW", "long-wave broadcasting"),
    b(0.5265, 1.6065, "MW", "medium-wave broadcasting"),
    b(1.81, 2.0, "160 m", "amateur"),
    b(3.5, 3.8, "80 m", "amateur"),
    b(5.9, 6.2, "49 m", "short-wave broadcasting"),
    b(7.0, 7.2, "40 m", "amateur"),
    b(9.4, 9.9, "31 m", "short-wave broadcasting"),
    b(14.0, 14.35, "20 m", "amateur"),
    b(26.965, 27.405, "CB", "citizens band"),
    b(28.0, 29.7, "10 m", "amateur"),
    b(50.0, 52.0, "6 m", "amateur"),
    b(87.5, 108.0, "FM", "FM broadcasting"),
    b(108.0, 117.975, "VOR/ILS", "aeronautical radionavigation"),
    b(118.0, 137.0, "Airband", "aeronautical voice (AM)"),
    b(137.0, 138.0, "WX sat", "weather satellites (NOAA, Meteor)"),
    b(144.0, 146.0, "2 m", "amateur"),
    b(146.0, 174.0, "VHF mobile", "land mobile, pagers"),
    b(156.0, 162.05, "Marine", "maritime VHF, AIS"),
    b(174.0, 230.0, "DAB", "DAB+ (band III)"),
    b(225.0, 400.0, "Mil air", "military aviation, satellites"),
    b(380.0, 400.0, "TETRA", "emergency services"),
    b(430.0, 440.0, "70 cm", "amateur"),
    b(433.05, 434.79, "ISM 433", "short-range devices"),
    b(446.0, 446.2, "PMR446", "licence-free radios"),
    b(
        470.0,
        694.0,
        "UHF TV",
        "digital terrestrial TV: DVB-T/T2, DTMB, ISDB-T or ATSC, by country",
    ),
    b(694.0, 790.0, "LTE 700", "mobile (band 28 / n28)"),
    b(791.0, 862.0, "LTE 800", "mobile (band 20)"),
    b(863.0, 870.0, "SRD 868", "short-range devices, LoRa"),
    b(876.0, 880.0, "GSM-R up", "railway GSM uplink"),
    b(880.0, 915.0, "GSM 900 up", "mobile uplink (band 8)"),
    b(921.0, 925.0, "GSM-R", "railway GSM downlink"),
    b(925.0, 960.0, "GSM 900", "mobile downlink (band 8)"),
    b(960.0, 1215.0, "DME", "aeronautical radionavigation"),
    b(1089.0, 1091.0, "ADS-B", "1090 MHz Mode S"),
    b(1164.0, 1300.0, "GNSS L5/L2", "satellite navigation"),
    b(1240.0, 1300.0, "23 cm", "amateur"),
    b(1452.0, 1492.0, "L-band SDL", "mobile downlink (band 32)"),
    b(1525.0, 1559.0, "Inmarsat", "mobile satellite downlink"),
    b(1559.0, 1610.0, "GNSS L1", "GPS, Galileo, GLONASS, BeiDou"),
    b(1616.0, 1626.5, "Iridium", "mobile satellite"),
    b(1710.0, 1785.0, "LTE 1800 up", "mobile uplink (band 3)"),
    b(1805.0, 1880.0, "LTE 1800", "mobile downlink (band 3)"),
    b(1920.0, 1980.0, "UMTS up", "mobile uplink (band 1)"),
    b(2110.0, 2170.0, "UMTS 2100", "mobile downlink (band 1)"),
    b(
        2400.0,
        2483.5,
        "ISM 2.4",
        "Wi-Fi, Bluetooth, microwave ovens",
    ),
    b(2500.0, 2690.0, "LTE 2600", "mobile (band 7)"),
    b(3400.0, 3800.0, "5G n78", "mobile"),
    b(5150.0, 5350.0, "Wi-Fi 5 GHz", "RLAN (UNII-1/2)"),
    b(5470.0, 5725.0, "Wi-Fi 5.5", "RLAN (radar DFS)"),
    b(5725.0, 5875.0, "ISM 5.8", "Wi-Fi, FPV video, SRD"),
];

/// The narrowest allocation holding `mhz`.
pub fn allocation_at(mhz: f64) -> Option<&'static Band> {
    BANDS
        .iter()
        .filter(|b| mhz >= b.lo_mhz && mhz < b.hi_mhz)
        .min_by(|a, b| (a.hi_mhz - a.lo_mhz).total_cmp(&(b.hi_mhz - b.lo_mhz)))
}

/// A marker: the frequency of its bin (offset, Hz) and the level there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    pub hz: f64,
    pub db: f32,
}

/// The highest bin within `radius` bins of the bin nearest to `want_hz` (NaN
/// bins skipped, a tie goes to the nearer bin). None outside the trace.
pub fn snap_to_peak(
    bins: &[f32],
    lo_hz: f64,
    bin_hz: f64,
    want_hz: f64,
    radius: i64,
) -> Option<Point> {
    if bins.is_empty() || !(bin_hz > 0.0) || !want_hz.is_finite() {
        return None;
    }
    let n = bins.len() as i64;
    let c = ((want_hz - lo_hz) / bin_hz).round();
    if !(c >= 0.0 && c < n as f64) {
        return None;
    }
    let c = c as i64;
    let mut best: Option<i64> = None;
    for d in 0..=radius.max(0) {
        for k in [c - d, c + d] {
            if k < 0 || k >= n || bins[k as usize].is_nan() {
                continue;
            }
            if best.is_none_or(|b| bins[k as usize] > bins[b as usize]) {
                best = Some(k);
            }
        }
    }
    best.map(|k| Point {
        hz: lo_hz + k as f64 * bin_hz,
        db: bins[k as usize],
    })
}

/// Live, peak-hold and averaged traces (the average is in linear power over
/// the last `avg_n` sweeps, exponential after the first ones).
#[derive(Clone, Debug, Default)]
pub struct Traces {
    pub live: Vec<f32>,
    pub peak: Vec<f32>,
    pub avg: Vec<f32>,
    avg_pow: Vec<f64>,
    pub sweeps: u64,
    pub avg_n: u32,
}

impl Traces {
    pub fn update(&mut self, d: &[f32]) {
        if d.len() != self.live.len() {
            self.peak = d.to_vec();
            self.avg = d.to_vec();
            self.avg_pow = d.iter().map(|&v| lin(v as f64)).collect();
            self.sweeps = 0;
        }
        self.live = d.to_vec();
        self.sweeps += 1;
        let k = 1.0 / self.sweeps.min(self.avg_n.max(1) as u64) as f64;
        for i in 0..d.len() {
            self.peak[i] = self.peak[i].max(d[i]);
            if self.sweeps > 1 {
                self.avg_pow[i] += (lin(d[i] as f64) - self.avg_pow[i]) * k;
            }
            self.avg[i] = db(self.avg_pow[i]) as f32;
        }
    }

    pub fn reset_peak(&mut self) {
        self.peak = self.live.clone();
    }
}

/// Replace bins round `centre` (±`w` bins) that stand more than `thr` dB over
/// the median of their neighbours by that median (the LO leak at DC).
pub fn remove_spur(d: &mut [f32], centre: usize, w: usize, thr: f32) -> usize {
    let n = d.len() as i64;
    let (c, w) = (centre as i64, w.max(1) as i64);
    let mut nb: Vec<f32> = (c - 2 * w - 2..=c + 2 * w + 2)
        .filter(|&j| j >= 0 && j < n && (j - c).abs() > w && d[j as usize] > -199.0)
        .map(|j| d[j as usize])
        .collect();
    if nb.len() < 2 {
        return 0;
    }
    let med = percentile(&mut nb, 0.5);
    let mut changed = 0;
    for j in (c - w).max(0)..=(c + w).min(n - 1) {
        if d[j as usize] > med + thr {
            d[j as usize] = med;
            changed += 1;
        }
    }
    changed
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

impl Default for Point {
    fn default() -> Self {
        Point {
            hz: 0.0,
            db: -200.0,
        }
    }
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

impl Receiver for SpecanReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let per = self.per_sweep;
        let acc = &mut self.acc;
        let frames = &mut self.frames;
        // collect finished sweeps; a block may finish several
        let mut done: Vec<(Vec<f64>, usize)> = Vec::new();
        self.framer.push(iq, |p| {
            for (a, &v) in acc.iter_mut().zip(p) {
                *a += if v.is_finite() { v.min(1e30) } else { 0.0 };
            }
            *frames += 1;
            if *frames >= per {
                done.push((acc.clone(), *frames));
                acc.iter_mut().for_each(|v| *v = 0.0);
                *frames = 0;
            }
        });
        let (keep_acc, keep_frames) = (std::mem::take(&mut self.acc), self.frames);
        for (a, f) in done {
            self.acc = a;
            self.frames = f;
            self.finish_sweep(out);
        }
        self.acc = keep_acc;
        self.frames = keep_frames;
    }

    fn status(&self) -> RxStatus {
        match &self.last {
            None => RxStatus {
                text: "spectrum analyser: waiting for a sweep".into(),
                ..RxStatus::default()
            },
            Some(r) => RxStatus {
                locked: true,
                level_db: r.peak.db,
                snr_db: Some((r.peak.db as f64 - r.floor_db) as f32),
                text: format!(
                    "RBW {:.0} Hz, {} sweeps, peak {:.1} dBFS at {}",
                    r.bin_hz,
                    r.sweeps,
                    r.peak.db,
                    freq_text(self.centre + r.peak.hz)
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
        let mk = ["Off", "A", "A and B"][self.cfg.markers.min(2) as usize];
        vec![
            Param::float("rbw", "RBW, Hz", self.cfg.rbw, 1.0, 1e6),
            Param::float("vbw", "VBW, Hz", self.cfg.vbw, 0.01, 1e6),
            Param::int(
                "avg",
                "Average trace, sweeps",
                self.cfg.avg_n as i64,
                1,
                1000,
            ),
            Param::bool("spurs", "Remove the LO spur at DC", self.cfg.spurs),
            Param::bool("reset_peak", "Reset peak hold", false),
            Param::choice("markers", "Markers", mk, &["Off", "A", "A and B"]),
            Param::float("marker_a", "Marker A, Hz (offset)", self.cfg.m_a, -h, h),
            Param::float("marker_b", "Marker B, Hz (offset)", self.cfg.m_b, -h, h),
            Param::float(
                "ch_centre",
                "Channel centre, Hz (offset)",
                self.cfg.ch_centre,
                -h,
                h,
            ),
            Param::float(
                "ch_width",
                "Channel width, Hz (0: off)",
                self.cfg.ch_width,
                0.0,
                self.rate,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let h = self.rate / 2.0;
        match key {
            "rbw" => {
                self.cfg.rbw = parse_f64(value, 1.0, 1e6)?;
                self.rebuild();
            }
            "vbw" => {
                self.cfg.vbw = parse_f64(value, 0.01, 1e6)?;
                self.rebuild();
            }
            "avg" => self.cfg.avg_n = parse_f64(value, 1.0, 1000.0)?.round() as u32,
            "spurs" => self.cfg.spurs = parse_bool(value)?,
            "reset_peak" => {
                if parse_bool(value)? {
                    self.traces.reset_peak();
                }
            }
            "markers" => {
                self.cfg.markers = match value {
                    "Off" => 0,
                    "A" => 1,
                    "A and B" => 2,
                    _ => {
                        return Err(onair_core::Error::Format(format!(
                            "\"{value}\": not a choice"
                        )));
                    }
                }
            }
            "marker_a" => self.cfg.m_a = parse_f64(value, -h, h)?,
            "marker_b" => self.cfg.m_b = parse_f64(value, -h, h)?,
            "ch_centre" => self.cfg.ch_centre = parse_f64(value, -h, h)?,
            "ch_width" => self.cfg.ch_width = parse_f64(value, 0.0, self.rate)?,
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

/// The test scene, as fractions of the sample rate: CW carriers at +0.1 fs
/// (-30 dBFS) and +0.33 fs (-40 dBFS), a noise-like carrier 0.1 fs wide at
/// -0.25 fs (-25 dBFS in all), an LO leak at DC (-40 dBFS), white noise.
pub const CW1: (f64, f64) = (0.1, -30.0);
pub const CW2: (f64, f64) = (0.33, -40.0);
pub const CARRIER: (f64, f64, f64) = (-0.25, 0.1, -25.0);
pub const LO_LEAK_DB: f64 = -40.0;

pub struct SpecanGen {
    k: u64,
    rng: Rng,
    fir: ComplexFir,
    carrier_gain: f32,
    sigma2: f64,
    buf: Vec<Complex32>,
    tmp: Vec<Complex32>,
}

impl SpecanGen {
    /// `snr_db` sets the noise: total noise power 0.0625 * 10^(-snr/10) (as the C++ scene).
    pub fn new(snr_db: f64) -> SpecanGen {
        let w = CARRIER.1;
        let taps = onair_dsp::fir::lowpass_taps((w / 2.0) as f32, (w * 0.05) as f32);
        let e: f32 = taps.iter().map(|t| t * t).sum();
        // white noise of power 1 through the filter has power e; scale to the carrier power
        let g = (lin(CARRIER.2) / e as f64).sqrt() as f32;
        SpecanGen {
            k: 0,
            rng: Rng::new(7),
            fir: ComplexFir::new(taps),
            carrier_gain: g,
            sigma2: if snr_db >= 150.0 {
                0.0
            } else {
                0.0625 * 10f64.powf(-snr_db / 10.0)
            },
            buf: Vec::new(),
            tmp: Vec::new(),
        }
    }
}

impl Generator for SpecanGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        self.buf.clear();
        for _ in 0..out.len() {
            let v = self.rng.cnoise(1.0);
            self.buf.push(v);
        }
        self.fir.process(&self.buf, &mut self.tmp);
        let a1 = 10f64.powf(CW1.1 / 20.0) as f32;
        let a2 = 10f64.powf(CW2.1 / 20.0) as f32;
        let leak = 10f64.powf(LO_LEAK_DB / 20.0) as f32;
        for (i, o) in out.iter_mut().enumerate() {
            let t = self.k as f64;
            let ph = |f: f64| {
                let a = 2.0 * PI * (f * t).rem_euclid(1.0);
                Complex32::new(a.cos() as f32, a.sin() as f32)
            };
            let mut v =
                self.tmp[i] * self.carrier_gain * ph(CARRIER.0) + ph(CW1.0) * a1 + ph(CW2.0) * a2;
            v += Complex32::new(leak, 0.0);
            if self.sigma2 > 0.0 {
                v += self.rng.cnoise(self.sigma2);
            }
            *o = if finite(v) { v } else { Complex32::default() };
            self.k += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f64 = 2e6;

    fn feed(rx: &mut SpecanReceiver, secs: f64, blk: usize) -> RxOutput {
        let mut g = SpecanGen::new(25.0);
        let mut x = vec![Complex32::default(); (FS * secs) as usize];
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
        last
    }

    fn analyser() -> SpecanReceiver {
        let mut rx = SpecanReceiver::with_rate(FS);
        rx.set_tuning(100e6, 0.0);
        rx.set_param("rbw", "2000").unwrap();
        rx.set_param("vbw", "500").unwrap();
        rx.set_param("markers", "A and B").unwrap();
        rx.set_param("marker_a", &(CW1.0 * FS + 3.0 * 1953.125).to_string())
            .unwrap();
        rx.set_param("marker_b", &(CW2.0 * FS - 2.0 * 1953.125).to_string())
            .unwrap();
        rx.set_param("ch_centre", &(CARRIER.0 * FS).to_string())
            .unwrap();
        rx.set_param("ch_width", &(0.14 * FS).to_string()).unwrap();
        rx
    }

    #[test]
    fn resolution_choice() {
        assert_eq!(pick_res(10e3, 10e6), (1024, 10e6 / 1024.0));
        assert_eq!(pick_res(1.0, 10e6).0, 65536);
        assert_eq!(pick_res(1e9, 10e6).0, 64);
        assert_eq!(pick_res(f64::NAN, 10e6).0, 64);
        assert_eq!(allocation_at(100.0).map(|b| b.name), Some("FM"));
        assert_eq!(allocation_at(433.92).map(|b| b.name), Some("ISM 433"));
        assert!(allocation_at(-1.0).is_none());
        let t = [0.0, -10.0, 5.0, f32::NAN, 1.0];
        assert_eq!(snap_to_peak(&t, 0.0, 1.0, 0.0, 5).unwrap().hz, 2.0);
        assert!(snap_to_peak(&t, 0.0, 1.0, 9.0, 5).is_none());
        assert!(snap_to_peak(&t, 0.0, 0.0, 1.0, 5).is_none());
    }

    /// Markers, delta, channel power and OBW of the test scene at 25 dB SNR (2 Msps).
    #[test]
    fn measures_the_scene() {
        let mut rx = analyser();
        let out = feed(&mut rx, 0.5, 4096);
        let r = rx.result().expect("a sweep");
        let bin = rx.bin_hz();
        assert!((bin - 1953.125).abs() < 1e-6);
        assert_eq!(r.frames_per_sweep, 4);
        // Hann scalloping is at most 1.42 dB
        let a = r.marker_a.expect("A");
        assert!((a.hz - CW1.0 * FS).abs() <= bin, "A at {}", a.hz);
        assert!(
            a.db as f64 <= CW1.1 + 0.3 && a.db as f64 > CW1.1 - 1.6,
            "A {}",
            a.db
        );
        let b = r.marker_b.expect("B");
        assert!((b.hz - CW2.0 * FS).abs() <= bin, "B at {}", b.hz);
        let dhz = b.hz - a.hz;
        assert!((dhz - (CW2.0 - CW1.0) * FS).abs() <= 2.0 * bin);
        assert!(
            ((b.db - a.db) as f64 + 10.0).abs() < 1.6,
            "delta {}",
            b.db - a.db
        );
        let ch = r.channel.as_ref().expect("channel");
        assert!(
            (ch.power_db - CARRIER.2).abs() < 0.5,
            "channel power {}",
            ch.power_db
        );
        let w = CARRIER.1 * FS;
        assert!((ch.obw_hz - w).abs() < 0.05 * w, "obw {}", ch.obw_hz);
        assert!((ch.obw_centre_hz - CARRIER.0 * FS).abs() < 0.02 * w);
        // the LO leak at DC is gone from the live trace
        let t = &rx.traces;
        let n = t.live.len();
        assert!(
            t.live[n / 2] < r.floor_db as f32 + 4.0,
            "dc {} floor {}",
            t.live[n / 2],
            r.floor_db
        );
        assert!(t.peak.iter().zip(&t.live).all(|(p, l)| p >= l));
        assert!(t.sweeps > 20);
        assert_eq!(out.tables.len(), 2);
        assert_eq!(out.tables[0].rows.len(), 4);
        assert!(out.images.iter().all(|i| i.is_valid()));
        assert!(out.tables[1].rows.iter().any(|r| r[1].contains("FM")));
    }

    #[test]
    fn dc_spur_shows_without_removal() {
        let mut rx = analyser();
        rx.set_param("spurs", "false").unwrap();
        feed(&mut rx, 0.1, 4096);
        let t = &rx.traces;
        let n = t.live.len();
        assert!(
            (t.live[n / 2] as f64 - LO_LEAK_DB).abs() < 1.0,
            "dc {}",
            t.live[n / 2]
        );
        rx.set_param("reset_peak", "true").unwrap();
        assert_eq!(rx.traces.peak, rx.traces.live);
    }

    #[test]
    fn block_sizes_agree() {
        let mut a = analyser();
        feed(&mut a, 0.1, 4096);
        for blk in [1, 37] {
            let mut b = analyser();
            feed(&mut b, 0.1, blk);
            assert_eq!(a.traces.live, b.traces.live);
            assert_eq!(a.traces.sweeps, b.traces.sweeps);
        }
    }

    #[test]
    fn bad_input_and_settings() {
        let mut rx = SpecanReceiver::with_rate(FS);
        assert!(rx.set_param("rbw", "0").is_err());
        assert!(rx.set_param("markers", "C").is_err());
        assert!(rx.set_param("ch_width", "NaN").is_err());
        assert!(rx.set_param("rbw", "1").is_ok());
        assert!(rx.set_param("rbw", "1000000").is_ok());
        let mut out = RxOutput::default();
        let mut x = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
        x[7] = Complex32::new(1e30, 1e30);
        rx.process(&x, &mut out);
        rx.process(&[], &mut out);
        let _ = rx.status();
        rx.reset();
    }
}
