// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Lightning position, timing: the ranked time sources, the sample clock discipline, the sferic leading-edge timer,
//! the MSK common-view timer and the server's common-view alignment. Port of core/src/sferics/ltpos_time.cpp.

use super::solve::{PropModel, geodesic_m, propagation_s};
use num_complex::Complex;
use rusty_air_sdr_core::Complex32;
use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::PI;

type Cd = Complex<f64>;

/// Speed of light, m/s.
pub const C: f64 = 299_792_458.0;
/// A detection timed better than this (1 sigma, ns) takes part in a fix; worse ones only associate.
pub const FINE_LIMIT_NS: f64 = 20_000.0;
const PRIOR_RATE: f64 = 50e-6;
const WARM_BLOCKS: i32 = 3;

// ---------------------------------------------------------------------------------------------- sources
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Default)]
#[repr(u8)]
pub enum TimeSrc {
    #[default]
    None = 0,
    GpsHw = 1,
    Gnss = 2,
    CommonView = 3,
    Ptp = 4,
    Ntp = 5,
    System = 6,
}

impl TimeSrc {
    pub const RANKED: [TimeSrc; 6] = [
        TimeSrc::GpsHw,
        TimeSrc::Gnss,
        TimeSrc::CommonView,
        TimeSrc::Ptp,
        TimeSrc::Ntp,
        TimeSrc::System,
    ];
    pub fn from_u8(v: u8) -> TimeSrc {
        match v {
            1 => TimeSrc::GpsHw,
            2 => TimeSrc::Gnss,
            3 => TimeSrc::CommonView,
            4 => TimeSrc::Ptp,
            5 => TimeSrc::Ntp,
            6 => TimeSrc::System,
            _ => TimeSrc::None,
        }
    }
    pub fn name(self) -> &'static str {
        match self {
            TimeSrc::GpsHw => "GPS (radio time)",
            TimeSrc::Gnss => "GNSS receiver",
            TimeSrc::CommonView => "common view",
            TimeSrc::Ptp => "PTP",
            TimeSrc::Ntp => "NTP",
            TimeSrc::System => "system clock",
            TimeSrc::None => "none",
        }
    }
    /// 1 = best ... 6, 99 for none.
    pub fn rank(self) -> i32 {
        match self {
            TimeSrc::None => 99,
            s => s as i32,
        }
    }
    /// The 1-sigma error to expect before any measurement says otherwise, ns.
    pub fn typical_ns(self) -> f64 {
        match self {
            TimeSrc::GpsHw => 100.0,
            TimeSrc::Gnss => 1000.0,
            TimeSrc::CommonView => 3000.0,
            TimeSrc::Ptp => 100e3,
            TimeSrc::Ntp => 5e6,
            TimeSrc::System => 200e6,
            TimeSrc::None => 1e9,
        }
    }
    /// GPS, GNSS and common view can reach the microsecond level; PTP, NTP and the system clock cannot.
    pub fn fine_capable(self) -> bool {
        matches!(self, TimeSrc::GpsHw | TimeSrc::Gnss | TimeSrc::CommonView)
    }
}

pub fn fine_timing(s: TimeSrc, sigma_ns: f64) -> bool {
    s.fine_capable() && sigma_ns > 0.0 && sigma_ns <= FINE_LIMIT_NS
}

/// One time mark on a radio's sample clock: sample time `sample_s` was at `utc_ns`.
#[derive(Clone, Copy, Debug, Default)]
pub struct TimeMark {
    pub src: TimeSrc,
    pub sample_s: f64,
    pub utc_ns: i64,
    /// The random part, ns (it averages down over many marks).
    pub sigma_ns: f64,
    /// The part that does not average down, ns.
    pub bias_ns: f64,
}

/// The system clock as a source: the time a block arrived marks its last sample. kind: 0 not synchronised, 1 NTP, 2 PTP.
pub fn system_clock_mark(
    kind: i32,
    sample_s: f64,
    now_ns: i64,
    user_sigma_us: f64,
    buffer_s: f64,
) -> TimeMark {
    let src = match kind {
        2 => TimeSrc::Ptp,
        1 => TimeSrc::Ntp,
        _ => TimeSrc::System,
    };
    TimeMark {
        src,
        sample_s,
        utc_ns: now_ns,
        sigma_ns: (buffer_s.max(0.0) * 0.5e9).max(1000.0),
        bias_ns: if user_sigma_us > 0.0 {
            user_sigma_us * 1e3
        } else {
            src.typical_ns()
        },
    }
}

/// RustyAirSDR's GNSS receiver's time at its own signal time.
#[derive(Clone, Copy, Debug, Default)]
pub struct GnssTime {
    pub signal_s: f64,
    pub unix_at_signal: f64,
    pub tdop: f32,
    pub residual_rms_m: f32,
    pub valid: bool,
}

pub fn gnss_mark(g: &GnssTime, stream_to_local_s: f64, align_sigma_ns: f64) -> Option<TimeMark> {
    if !g.valid || !(g.unix_at_signal > 0.0) || !g.unix_at_signal.is_finite() {
        return None;
    }
    let sec = g.unix_at_signal.floor();
    let tdop = if g.tdop > 0.0 { g.tdop as f64 } else { 1.5 };
    let rms = if g.residual_rms_m > 0.0 {
        g.residual_rms_m as f64
    } else {
        5.0
    };
    Some(TimeMark {
        src: TimeSrc::Gnss,
        sample_s: g.signal_s + stream_to_local_s,
        utc_ns: (sec as i64)
            .saturating_mul(1_000_000_000)
            .saturating_add(((g.unix_at_signal - sec) * 1e9).round() as i64),
        sigma_ns: (tdop * rms / C * 1e9).max(20.0),
        bias_ns: align_sigma_ns.max(0.0),
    })
}

// ---------------------------------------------------------------------------------------------- sample clock
/// One radio's sample clock disciplined against one source: utc = a + b (s - sRef), weighted least squares over
/// the last window of marks with a +-50 ppm rate prior. Three refused marks in a row restart the clock.
#[derive(Clone, Debug)]
pub struct SampleClock {
    window_s: f64,
    max_marks: usize,
    marks: VecDeque<TimeMark>,
    src: TimeSrc,
    base_ns: i64,
    s_ref: f64,
    a: f64,
    b: f64,
    var_a: f64,
    var_b: f64,
    bias_ns: f64,
    rms_ns: f64,
    bad_run: i32,
    refused: u64,
    restarts: u64,
}

impl SampleClock {
    pub fn new(window_s: f64) -> SampleClock {
        SampleClock {
            window_s,
            max_marks: 256,
            marks: VecDeque::new(),
            src: TimeSrc::None,
            base_ns: 0,
            s_ref: 0.0,
            a: 0.0,
            b: 1.0,
            var_a: 0.0,
            var_b: 0.0,
            bias_ns: 0.0,
            rms_ns: 0.0,
            bad_run: 0,
            refused: 0,
            restarts: 0,
        }
    }
    pub fn reset(&mut self) {
        self.marks.clear();
        self.src = TimeSrc::None;
        self.a = 0.0;
        self.b = 1.0;
        self.var_a = 0.0;
        self.var_b = 0.0;
        self.bias_ns = 0.0;
        self.rms_ns = 0.0;
        self.bad_run = 0;
    }
    pub fn valid(&self) -> bool {
        !self.marks.is_empty()
    }
    pub fn source(&self) -> TimeSrc {
        self.src
    }
    pub fn marks(&self) -> usize {
        self.marks.len()
    }
    pub fn refused(&self) -> u64 {
        self.refused
    }
    pub fn restarts(&self) -> u64 {
        self.restarts
    }
    pub fn rms_ns(&self) -> f64 {
        self.rms_ns
    }
    pub fn last_mark_s(&self) -> f64 {
        self.marks.back().map(|m| m.sample_s).unwrap_or(-1e300)
    }

    fn fit(&mut self) {
        let Some(last) = self.marks.back() else {
            return;
        };
        self.base_ns = last.utc_ns;
        let (mut sw, mut swx) = (0.0, 0.0);
        for m in &self.marks {
            let w = 1.0 / (m.sigma_ns * m.sigma_ns).max(1.0);
            sw += w;
            swx += w * m.sample_s;
        }
        self.s_ref = swx / sw;
        let (mut r0, mut n11, mut r1) = (0.0, 0.0, 0.0);
        for m in &self.marks {
            let w = 1e18 / (m.sigma_ns * m.sigma_ns).max(1.0);
            let x = m.sample_s - self.s_ref;
            let y = m.utc_ns.wrapping_sub(self.base_ns) as f64 * 1e-9;
            r0 += w * y;
            n11 += w * x * x;
            r1 += w * x * y;
        }
        let n00 = sw * 1e18;
        let wp = 1.0 / (PRIOR_RATE * PRIOR_RATE);
        n11 += wp;
        r1 += wp;
        self.a = r0 / n00;
        self.b = r1 / n11;
        self.var_a = 1.0 / n00;
        self.var_b = 1.0 / n11;
        let (mut chi, mut ss) = (0.0, 0.0);
        self.bias_ns = 0.0;
        for m in &self.marks {
            let x = m.sample_s - self.s_ref;
            let y = m.utc_ns.wrapping_sub(self.base_ns) as f64 * 1e-9;
            let r = (y - self.a - self.b * x) * 1e9;
            chi += r * r / (m.sigma_ns * m.sigma_ns).max(1.0);
            ss += r * r;
            self.bias_ns = self.bias_ns.max(m.bias_ns);
        }
        let n = self.marks.len();
        self.rms_ns = if n > 0 { (ss / n as f64).sqrt() } else { 0.0 };
        if n >= 3 {
            let s2 = chi / (n - 2) as f64;
            if s2 > 1.0 {
                self.var_a *= s2;
                self.var_b *= s2;
            }
        }
    }

    /// False: refused as an outlier (or not finite).
    pub fn add(&mut self, m: &TimeMark) -> bool {
        if !m.sample_s.is_finite() || !(m.sigma_ns >= 0.0) || !m.bias_ns.is_finite() {
            return false;
        }
        if self.src != m.src
            || self
                .marks
                .back()
                .is_some_and(|b| m.sample_s < b.sample_s - 1e-6)
        {
            self.reset();
        }
        if self.marks.len() >= 3
            && let Some((p, s)) = self.stamp(m.sample_s)
        {
            let resid = m.utc_ns.wrapping_sub(p) as f64;
            let thr = 6.0
                * (s * s - self.bias_ns * self.bias_ns + m.sigma_ns * m.sigma_ns)
                    .max(0.0)
                    .sqrt()
                + 3.0 * self.rms_ns
                + 50.0;
            if resid.abs() > thr {
                self.refused += 1;
                self.bad_run += 1;
                if self.bad_run < 3 {
                    return false;
                }
                self.marks.clear();
                self.restarts += 1;
            }
        }
        self.bad_run = 0;
        self.src = m.src;
        self.marks.push_back(*m);
        while self.marks.len() > self.max_marks
            || (self.marks.len() > 1
                && self
                    .marks
                    .front()
                    .is_some_and(|f| f.sample_s < m.sample_s - self.window_s))
        {
            self.marks.pop_front();
        }
        self.fit();
        true
    }

    /// (utc ns, 1-sigma ns) of a sample time; None while there is no mark.
    pub fn stamp(&self, sample_s: f64) -> Option<(i64, f64)> {
        if self.marks.is_empty() {
            return None;
        }
        let x = sample_s - self.s_ref;
        let y = self.a + self.b * x;
        let off = (y * 1e9).round();
        let off = if off.is_finite() {
            off.clamp(-9e18, 9e18) as i64
        } else {
            0
        };
        let v = self.var_a + x * x * self.var_b;
        let sg = (v.max(0.0) * 1e18 + self.bias_ns * self.bias_ns).sqrt();
        Some((self.base_ns.saturating_add(off), sg))
    }

    /// The radio's clock rate error, ppm (+ = it runs fast).
    pub fn ppm(&self) -> f64 {
        if self.marks.is_empty() {
            0.0
        } else {
            (1.0 / self.b - 1.0) * 1e6
        }
    }
    pub fn ppm_sigma(&self) -> f64 {
        self.var_b.sqrt() * 1e6
    }
}

// ---------------------------------------------------------------------------------------------- sferic timer
/// One sferic with precise timing.
#[derive(Clone, Copy, Debug, Default)]
pub struct Pulse {
    /// The leading edge (envelope first reaching half of its peak), sample time, s.
    pub sample_s: f64,
    pub sigma_s: f64,
    pub peak_db: f32,
    pub amp: f32,
    pub width_us: f32,
    pub rise_us: f32,
    pub freq_hz: f32,
}

/// A sferic detector that times the leading edge (half of the peak, interpolated) and measures waveform features.
#[derive(Clone, Debug)]
pub struct PulseTimer {
    rate: f64,
    thr_db: f64,
    w: usize,
    b: usize,
    hold: usize,
    pre: usize,
    max_len: usize,
    win: Vec<f32>,
    wpos: usize,
    wsum: f64,
    block_sum: f64,
    block_n: usize,
    since_median: usize,
    blocks: VecDeque<f32>,
    floor_lin: f64,
    floor_ok: bool,
    n: u64,
    too_long: u64,
    hist: VecDeque<Complex32>,
    active: bool,
    ev: Vec<Complex32>,
    ev_start: u64,
    below: usize,
}

mod common_view_aligner;
mod msk_ref_timer;
mod pulse_timer;

pub use msk_ref_timer::*;
pub use pulse_timer::*;
