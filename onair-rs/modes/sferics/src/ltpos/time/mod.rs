// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Lightning position, timing: the ranked time sources, the sample clock discipline, the sferic leading-edge timer,
//! the MSK common-view timer and the server's common-view alignment. Port of core/src/sferics/ltpos_time.cpp.

use super::solve::{PropModel, geodesic_m, propagation_s};
use num_complex::Complex;
use onair_core::Complex32;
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

/// OnAir's GNSS receiver's time at its own signal time.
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

impl PulseTimer {
    pub fn new(rate: f64) -> PulseTimer {
        let r = |x: f64| (x * rate).round().max(0.0) as usize;
        let w = r(10e-6).max(2);
        let mut p = PulseTimer {
            rate,
            thr_db: 12.0,
            w,
            b: r(1e-3).max(16),
            hold: r(100e-6).max(2),
            pre: (w + r(20e-6)).max(4),
            max_len: r(5e-3).max(64),
            win: Vec::new(),
            wpos: 0,
            wsum: 0.0,
            block_sum: 0.0,
            block_n: 0,
            since_median: 0,
            blocks: VecDeque::new(),
            floor_lin: 0.0,
            floor_ok: false,
            n: 0,
            too_long: 0,
            hist: VecDeque::new(),
            active: false,
            ev: Vec::new(),
            ev_start: 0,
            below: 0,
        };
        p.reset();
        p
    }
    pub fn reset(&mut self) {
        self.win = vec![0.0; self.w];
        self.wpos = 0;
        self.wsum = 0.0;
        self.block_sum = 0.0;
        self.block_n = 0;
        self.since_median = 0;
        self.blocks.clear();
        self.floor_lin = 0.0;
        self.floor_ok = false;
        self.n = 0;
        self.too_long = 0;
        self.hist.clear();
        self.active = false;
        self.ev.clear();
        self.ev_start = 0;
        self.below = 0;
    }
    pub fn set_threshold_db(&mut self, db: f64) {
        self.thr_db = db;
    }
    pub fn threshold_db(&self) -> f64 {
        self.thr_db
    }
    pub fn floor_db(&self) -> f64 {
        if self.floor_ok && self.floor_lin > 0.0 {
            10.0 * self.floor_lin.log10()
        } else {
            -200.0
        }
    }
    pub fn floor_valid(&self) -> bool {
        self.floor_ok
    }
    pub fn samples(&self) -> u64 {
        self.n
    }
    pub fn too_long(&self) -> u64 {
        self.too_long
    }

    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<Pulse>) {
        if self.rate <= 0.0 {
            return;
        }
        let on = 10f64.powf(self.thr_db / 10.0);
        let off = on * 0.5;
        for &v in x {
            let v = crate::util::clean(v);
            let p = v.norm_sqr();
            self.wsum += (p - self.win[self.wpos]) as f64;
            self.win[self.wpos] = p;
            self.wpos = (self.wpos + 1) % self.w;
            let ps = (self.wsum / self.w as f64).max(0.0);
            self.block_sum += p as f64;
            self.block_n += 1;
            if self.block_n >= self.b {
                self.blocks
                    .push_back((self.block_sum / self.b as f64) as f32);
                self.block_sum = 0.0;
                self.block_n = 0;
                if self.blocks.len() > 2000 {
                    self.blocks.pop_front();
                }
                self.since_median += 1;
                if self.since_median >= 100 || (!self.floor_ok && self.blocks.len() >= 300) {
                    self.since_median = 0;
                    let m = crate::util::median_f32(self.blocks.make_contiguous());
                    self.floor_lin = (m as f64).max(1e-12);
                    self.floor_ok = self.blocks.len() >= 300;
                    self.wsum = self.win.iter().map(|&f| f as f64).sum();
                }
            }
            if self.active {
                self.ev.push(v);
                if ps < off * self.floor_lin {
                    self.below += 1;
                    if self.below >= self.hold {
                        self.finish(out);
                        self.active = false;
                    }
                } else {
                    self.below = 0;
                }
                if self.active && self.ev.len() > self.max_len + self.pre + self.hold {
                    self.too_long += 1;
                    self.active = false;
                    self.ev.clear();
                }
            } else if self.floor_ok && ps > on * self.floor_lin {
                self.active = true;
                self.below = 0;
                self.ev.clear();
                self.ev.extend(self.hist.iter().copied());
                self.ev.push(v);
                self.ev_start = self.n - self.hist.len() as u64;
            }
            if !self.active {
                self.hist.push_back(v);
                if self.hist.len() > self.pre {
                    self.hist.pop_front();
                }
            } else if !self.hist.is_empty() {
                self.hist.clear();
            }
            self.n += 1;
        }
    }

    fn finish(&mut self, out: &mut Vec<Pulse>) {
        let m = self.ev.len();
        if m < 4 {
            self.ev.clear();
            return;
        }
        let ev = &self.ev;
        let a: Vec<f64> = (0..m)
            .map(|k| {
                let mut s = ev[k].norm_sqr() as f64;
                let mut c = 1.0;
                if k > 0 {
                    s += ev[k - 1].norm_sqr() as f64;
                    c += 1.0;
                }
                if k + 1 < m {
                    s += ev[k + 1].norm_sqr() as f64;
                    c += 1.0;
                }
                (s / c).sqrt()
            })
            .collect();
        let mut kp = 0;
        for k in 1..m {
            if a[k] > a[kp] {
                kp = k;
            }
        }
        let ap = a[kp];
        // last crossing of level before the peak, interpolated; (position, slope)
        let edge = |level: f64| -> (f64, f64) {
            let mut k = kp;
            while k > 0 && a[k - 1] >= level {
                k -= 1;
            }
            if k == 0 {
                return (0.0, 0.0);
            }
            let d = a[k] - a[k - 1];
            let frac = if d > 0.0 { (level - a[k - 1]) / d } else { 0.5 };
            ((k - 1) as f64 + frac, d)
        };
        let (e50, slope) = edge(0.5 * ap);
        let (e10, _) = edge(0.1 * ap);
        let (e90, _) = edge(0.9 * ap);
        let (mut lo, mut hi) = (kp, kp);
        while lo > 0 && a[lo - 1] >= 0.5 * ap {
            lo -= 1;
        }
        while hi + 1 < m && a[hi + 1] >= 0.5 * ap {
            hi += 1;
        }
        let mut f = Cd::new(0.0, 0.0);
        for k in lo..hi {
            if k + 1 < m {
                let x1 = Cd::new(ev[k + 1].re as f64, ev[k + 1].im as f64);
                let x0 = Cd::new(ev[k].re as f64, ev[k].im as f64);
                f += x1 * x0.conj();
            }
        }
        let sa = (self.floor_lin.max(1e-30) / 2.0).sqrt() / 1.5f64.sqrt();
        let sl = slope.abs().max(1e-12);
        out.push(Pulse {
            sample_s: (self.ev_start as f64 + e50) / self.rate,
            sigma_s: (sa / sl).clamp(0.02, 5.0) / self.rate,
            peak_db: (10.0 * ((ap * ap).max(1e-30) / self.floor_lin.max(1e-30)).log10()) as f32,
            amp: ap as f32,
            width_us: ((hi - lo + 1) as f64 / self.rate * 1e6) as f32,
            rise_us: ((e90 - e10).max(0.0) / self.rate * 1e6) as f32,
            freq_hz: (f.arg() * self.rate / (2.0 * PI)) as f32,
        });
        self.ev.clear();
    }
}

// ---------------------------------------------------------------------------------------------- common view
/// A reference transmitter that every station receives (a VLF / LF MSK station).
#[derive(Clone, Debug, Default)]
pub struct RefTx {
    pub id: i32,
    pub name: String,
    pub freq_hz: f64,
    pub baud: f64,
    pub lat: f64,
    pub lon: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RefObs {
    pub ref_id: i32,
    /// A symbol boundary, sample time (the one nearest the middle of the block).
    pub sample_s: f64,
    pub sigma_s: f64,
    pub snr_db: f32,
    pub freq_err_hz: f64,
}

/// MSK symbol timing from the two spectral lines of the squared signal (+-baud/2), refined decision-directed.
/// One observation per block.
#[derive(Clone, Debug, Default)]
pub struct MskRefTimer {
    rate: f64,
    off: f64,
    baud: f64,
    block_s: f64,
    id: i32,
    d: usize,
    sub_n: usize,
    subs_per_block: usize,
    ph: f64,
    dph: f64,
    acc: Cd,
    acc_n: usize,
    n_dec: u64,
    fs2: f64,
    ap: Cd,
    am: Cd,
    pz: f64,
    sub_fill: usize,
    sub_d: Vec<Cd>,
    sub_p: Vec<Cd>,
    sub_t: Vec<f64>,
    yb: Vec<Cd>,
    tb: Vec<f64>,
    hist: VecDeque<f64>,
    eps: f64,
    n_obs: i32,
    n_blocks: i32,
    f_err: f64,
    locked: bool,
    last_sigma: f64,
    last_snr: f32,
}

impl MskRefTimer {
    pub fn new(rate: f64, offset_hz: f64, baud: f64, ref_id: i32, block_s: f64) -> MskRefTimer {
        let baud = if baud > 0.0 && baud.is_finite() {
            baud
        } else {
            200.0
        };
        let d = ((rate / (8.0 * baud)).floor().max(1.0)) as usize;
        let fs2 = rate / d as f64;
        let block_s = block_s.max(0.2);
        let sub_n = ((0.05 * fs2).round() as usize).max(8);
        let mut t = MskRefTimer {
            rate,
            off: offset_hz,
            baud,
            block_s,
            id: ref_id,
            d,
            sub_n,
            subs_per_block: ((block_s * fs2 / sub_n as f64).round() as usize).max(2),
            fs2,
            ..Default::default()
        };
        t.reset();
        t
    }
    pub fn reset(&mut self) {
        self.ph = 0.0;
        self.f_err = 0.0;
        self.dph = if self.rate > 0.0 {
            -2.0 * PI * self.off / self.rate
        } else {
            0.0
        };
        self.acc = Cd::default();
        self.acc_n = 0;
        self.n_dec = 0;
        self.ap = Cd::default();
        self.am = Cd::default();
        self.pz = 0.0;
        self.sub_fill = 0;
        self.sub_d.clear();
        self.sub_p.clear();
        self.sub_t.clear();
        self.yb.clear();
        self.tb.clear();
        self.hist.clear();
        self.eps = 0.0;
        self.n_obs = 0;
        self.n_blocks = 0;
        self.locked = false;
        self.last_sigma = 0.0;
        self.last_snr = 0.0;
    }
    pub fn locked(&self) -> bool {
        self.locked
    }
    pub fn last_sigma_s(&self) -> f64 {
        self.last_sigma
    }
    pub fn last_snr_db(&self) -> f32 {
        self.last_snr
    }
    pub fn freq_err_hz(&self) -> f64 {
        self.f_err
    }
    pub fn block_s(&self) -> f64 {
        self.block_s
    }

    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<RefObs>) {
        if self.rate <= 0.0 {
            return;
        }
        for &v in x {
            let v = crate::util::clean(v);
            self.acc += Cd::new(v.re as f64, v.im as f64) * Cd::new(self.ph.cos(), self.ph.sin());
            self.ph += self.dph;
            if self.ph > PI {
                self.ph -= 2.0 * PI;
            } else if self.ph < -PI {
                self.ph += 2.0 * PI;
            }
            self.acc_n += 1;
            if self.acc_n < self.d {
                continue;
            }
            let y = self.acc / self.d as f64;
            self.acc = Cd::default();
            self.acc_n = 0;
            let tk = (self.n_dec as f64 * self.d as f64 + 0.5 * (self.d - 1) as f64) / self.rate;
            self.n_dec += 1;
            self.yb.push(y);
            self.tb.push(tk);
            let z = y * y;
            let mut fr = 0.5 * self.baud * tk;
            fr -= fr.floor();
            let e = Cd::new((2.0 * PI * fr).cos(), (2.0 * PI * fr).sin());
            self.ap += z * e.conj();
            self.am += z * e;
            self.pz += z.norm_sqr();
            if self.sub_t.len() == self.sub_d.len() {
                self.sub_t.push(tk);
            }
            self.sub_fill += 1;
            if self.sub_fill >= self.sub_n {
                self.sub_block();
                if self.sub_d.len() >= self.subs_per_block {
                    self.block(out);
                }
            }
        }
    }

    fn sub_block(&mut self) {
        self.sub_d.push(self.am * self.ap.conj());
        self.sub_p.push(self.ap * self.am);
        self.ap = Cd::default();
        self.am = Cd::default();
        self.pz = 0.0;
        self.sub_fill = 0;
    }

    fn block(&mut self, out: &mut Vec<RefObs>) {
        let m_sub = self.sub_d.len();
        let mut sd = Cd::default();
        let mut sa = 0.0;
        for d in &self.sub_d {
            sd += d;
            sa += d.norm();
        }
        let t = 1.0 / self.baud;
        let mut tau = sd.arg() / (2.0 * PI) * t;
        if tau < 0.0 {
            tau += t;
        }
        let r = if sa > 0.0 { sd.norm() / sa } else { 0.0 };
        let mut pp = Cd::default();
        for j in 1..m_sub {
            pp += self.sub_p[j] * self.sub_p[j - 1].conj();
        }
        let dt = self.sub_n as f64 / self.fs2;
        if pp.norm() > 0.0 {
            let df = pp.arg() / (2.0 * PI * 4.0 * dt);
            self.f_err += if self.n_blocks < 2 { 1.0 } else { 0.5 } * df;
            self.n_blocks += 1;
            self.dph = -2.0 * PI * (self.off + self.f_err) / self.rate;
        }
        let tc = 0.5
            * (self.sub_t.first().copied().unwrap_or(0.0)
                + self.sub_t.last().copied().unwrap_or(0.0)
                + dt);
        let tau_c = tau + t * ((tc - tau) / t).round();
        let n = self.yb.len();
        let ts = t * (1.0 + self.eps);
        let t0 = self.tb.first().copied().unwrap_or(0.0);
        let dts = self.d as f64 / self.rate;
        let k_lo = ((t0 - tau_c) / ts).floor() as i64 - 1;
        let k_hi = ((self.tb.last().copied().unwrap_or(0.0) - tau_c) / ts).ceil() as i64 + 1;
        let mut bits: Vec<i32> = Vec::new();
        if n > 16 && k_hi > k_lo && k_hi - k_lo < 1_000_000 {
            bits = vec![0; (k_hi - k_lo + 1) as usize];
            for k in k_lo..=k_hi {
                let b0 = tau_c + k as f64 * ts;
                let i1 = ((b0 + 0.15 * ts - t0) / dts).round() as i64;
                let i2 = ((b0 + 0.85 * ts - t0) / dts).round() as i64;
                if i1 < 0 || i2 >= n as i64 || i2 <= i1 {
                    continue;
                }
                bits[(k - k_lo) as usize] =
                    if (self.yb[i2 as usize] * self.yb[i1 as usize].conj()).arg() >= 0.0 {
                        1
                    } else {
                        -1
                    };
            }
        }
        let mut theta = vec![0.0; bits.len() + 1];
        for k in 0..bits.len() {
            theta[k + 1] = theta[k] + bits[k] as f64 * PI / 2.0;
        }
        let w_box = self.d as f64 / self.rate;
        // the boxcar average of the MSK phasor over one decimated sample; (value, sign of its first bit)
        let model = |tt: f64, tc0: f64| -> (Cd, i32) {
            let mut acc = Cd::default();
            let mut a = tt - 0.5 * w_box;
            let end = tt + 0.5 * w_box;
            let mut sign = 0;
            let mut guard = 0;
            while a < end - 1e-15 {
                guard += 1;
                if guard > 64 {
                    return (Cd::default(), 0);
                }
                let mut k = ((a - tc0) / ts).floor() as i64;
                if tc0 + (k + 1) as f64 * ts <= a + 1e-15 {
                    k += 1;
                }
                let kk = k - k_lo;
                let bnd = tc0 + k as f64 * ts;
                let b_end = end.min(bnd + ts).max(a + 1e-12);
                if kk < 0 || kk >= bits.len() as i64 {
                    return (Cd::default(), 0);
                }
                let bt = bits[kk as usize];
                if bt == 0 {
                    return (Cd::default(), 0);
                }
                if sign == 0 {
                    sign = bt;
                }
                let w = bt as f64 * PI / (2.0 * ts);
                let pa = theta[kk as usize] + w * (a - bnd);
                let l = b_end - a;
                acc += Cd::from_polar(1.0, pa) * Cd::new((w * l).sin(), 1.0 - (w * l).cos()) / w;
                a = b_end;
            }
            (acc / w_box, sign)
        };
        let mut used = vec![false; n];
        if !bits.is_empty() {
            for i in 0..n {
                let (_, s1) = model(self.tb[i], tau_c - t / 4.0);
                let (_, s2) = model(self.tb[i], tau_c + t / 4.0);
                used[i] = s1 != 0 && s2 != 0;
            }
        }
        let sub_n = self.sub_n;
        // (fitted energy, summed amplitude, residual, count of + bits)
        let jfun = |yb: &[Cd], tb: &[f64], tc0: f64| -> (f64, f64, f64, f64) {
            let (mut sum, mut p, mut np, mut fitted, mut mm) = (0.0, 0.0, 0.0, 0.0, 0.0);
            let mut c = Cd::default();
            let mut in_sub = 0;
            for i in 0..yb.len() {
                if !used[i] {
                    continue;
                }
                let (m, sign) = model(tb[i], tc0);
                if sign == 0 {
                    continue;
                }
                c += yb[i] * m.conj();
                mm += m.norm_sqr();
                p += yb[i].norm_sqr();
                if sign > 0 {
                    np += 1.0;
                }
                in_sub += 1;
                if in_sub >= sub_n {
                    sum += c.norm();
                    if mm > 0.0 {
                        fitted += c.norm_sqr() / mm;
                    }
                    c = Cd::default();
                    mm = 0.0;
                    in_sub = 0;
                }
            }
            sum += c.norm();
            if mm > 0.0 {
                fitted += c.norm_sqr() / mm;
            }
            (fitted, sum, (p - fitted).max(0.0), np)
        };
        let mut refined = tau_c;
        let mut sigma = 0.0;
        let mut fine_hz = 0.0;
        let mut good = false;
        if !bits.is_empty() {
            let search = |yb: &[Cd], tb: &[f64], refined: &mut f64, mut h: f64| {
                let mut it = 0;
                while it < 40 && h > t / 20000.0 {
                    let jm = jfun(yb, tb, *refined - h).0;
                    let j0 = jfun(yb, tb, *refined).0;
                    let jp = jfun(yb, tb, *refined + h).0;
                    let den = jm - 2.0 * j0 + jp;
                    let x = if den < 0.0 {
                        (0.5 * h * (jm - jp) / den).clamp(-h, h)
                    } else if jp > jm {
                        h
                    } else if jm > jp {
                        -h
                    } else {
                        0.0
                    };
                    *refined += x;
                    if x.abs() < 0.75 * h {
                        h /= 4.0;
                    }
                    it += 1;
                }
            };
            search(&self.yb, &self.tb, &mut refined, t / 16.0);
            for _pass in 0..2 {
                let (mut tj, mut pj) = (Vec::new(), Vec::new());
                let mut c = Cd::default();
                let mut tsum = 0.0;
                let mut in_sub = 0usize;
                let mut prev = 0.0;
                for i in 0..n {
                    if !used[i] {
                        continue;
                    }
                    let (m, sign) = model(self.tb[i], refined);
                    if sign == 0 {
                        continue;
                    }
                    c += self.yb[i] * m.conj();
                    tsum += self.tb[i];
                    in_sub += 1;
                    if in_sub >= sub_n {
                        let mut a = c.arg();
                        if !pj.is_empty() {
                            while a - prev > PI {
                                a -= 2.0 * PI;
                            }
                            while a - prev < -PI {
                                a += 2.0 * PI;
                            }
                        }
                        prev = a;
                        tj.push(tsum / in_sub as f64);
                        pj.push(a);
                        c = Cd::default();
                        tsum = 0.0;
                        in_sub = 0;
                    }
                }
                if pj.len() < 3 {
                    break;
                }
                let k = pj.len() as f64;
                let mt = tj.iter().sum::<f64>() / k;
                let mp = pj.iter().sum::<f64>() / k;
                let (mut sxx, mut sxy) = (0.0, 0.0);
                for j in 0..pj.len() {
                    sxx += (tj[j] - mt) * (tj[j] - mt);
                    sxy += (tj[j] - mt) * (pj[j] - mp);
                }
                let w = if sxx > 0.0 { sxy / sxx } else { 0.0 };
                for i in 0..n {
                    self.yb[i] *= Cd::from_polar(1.0, -w * (self.tb[i] - mt));
                }
                fine_hz += w / (2.0 * PI);
                search(&self.yb, &self.tb, &mut refined, t / 64.0);
            }
            let (_, amp, res, np) = jfun(&self.yb, &self.tb, refined);
            let nu = used.iter().filter(|&&u| u).count().max(1) as f64;
            let a = amp / nu;
            let nv = (res / nu).max(1e-30);
            let snr = a * a / nv;
            let nm = nu - np;
            let balance = 4.0 * np * nm / (nu * nu);
            let wq = PI / (2.0 * ts);
            let info = 2.0 * snr * nu * wq * wq * balance.max(1e-3);
            sigma = 1.0 / info.sqrt();
            good = (refined - tau_c).abs() < t / 8.0 && snr > 1.0;
            self.last_snr = (10.0 * (snr * self.fs2 / self.baud).max(1e-30).log10()) as f32;
        }
        if good && fine_hz.abs() < 2.0 {
            self.f_err += fine_hz;
            self.dph = -2.0 * PI * (self.off + self.f_err) / self.rate;
        }
        if !good {
            refined = tau_c;
            sigma = t / 50.0;
            self.last_snr = (10.0 * ((r * r).max(1e-9) / (1.0 - r * r).max(1e-9)).log10()) as f32;
        }
        let o = RefObs {
            ref_id: self.id,
            sample_s: refined,
            sigma_s: if sigma.is_finite() {
                sigma.max(1e-9)
            } else {
                t
            },
            snr_db: self.last_snr,
            freq_err_hz: self.f_err,
        };
        self.last_sigma = o.sigma_s;
        self.locked = good && r > 0.3 && o.sigma_s < t / 200.0;
        if self.locked {
            self.hist.push_back(o.sample_s);
            if self.hist.len() > 30 {
                self.hist.pop_front();
            }
            if self.hist.len() >= 2 {
                let dlt = self.hist.back().unwrap_or(&0.0) - self.hist.front().unwrap_or(&0.0);
                let m = (dlt / t).round();
                if m > 0.0 {
                    self.eps = (dlt / (m * t) - 1.0).clamp(-200e-6, 200e-6);
                }
            }
            self.n_obs += 1;
            if self.n_obs > WARM_BLOCKS {
                out.push(o);
            }
        } else {
            self.hist.clear();
            self.n_obs = 0;
        }
        self.sub_d.clear();
        self.sub_p.clear();
        self.sub_t.clear();
        self.yb.clear();
        self.tb.clear();
    }
}

/// Into (-T/2, T/2].
pub fn wrap_period(x: f64, t: f64) -> f64 {
    if !(t > 0.0) {
        return x;
    }
    let mut r = x % t;
    if r > t / 2.0 {
        r -= t;
    } else if r <= -t / 2.0 {
        r += t;
    }
    r
}

#[derive(Clone, Copy, Debug, Default)]
struct CvSt {
    anchor_ns: i64,
    sigma_ns: f64,
    delay_ns: f64,
    absolute: bool,
}

/// The server's view of one reference: each station's symbol-boundary reading turned into a clock correction.
#[derive(Clone, Debug, Default)]
pub struct CommonViewAligner {
    reference: RefTx,
    st: BTreeMap<u32, CvSt>,
}

impl CommonViewAligner {
    pub fn set_ref(&mut self, r: RefTx) {
        self.reference = r;
    }
    pub fn reference(&self) -> &RefTx {
        &self.reference
    }
    pub fn period_ns(&self) -> f64 {
        if self.reference.baud > 0.0 {
            1e9 / self.reference.baud
        } else {
            0.0
        }
    }
    pub fn stations(&self) -> usize {
        self.st.len()
    }
    pub fn report(
        &mut self,
        station: u32,
        anchor_ns: i64,
        sigma_ns: f64,
        lat: f64,
        lon: f64,
        absolute: bool,
        pm: &PropModel,
    ) {
        let delay_ns = propagation_s(
            pm,
            geodesic_m(self.reference.lat, self.reference.lon, lat, lon).0,
        ) * 1e9;
        self.st.insert(
            station,
            CvSt {
                anchor_ns,
                sigma_ns,
                delay_ns,
                absolute,
            },
        );
    }
    /// (correction ns, its 1-sigma ns, tied to UTC) of a station.
    pub fn correction(&self, station: u32) -> Option<(f64, f64, bool)> {
        let s = self.st.get(&station)?;
        let t = self.period_ns();
        if !(t > 0.0) {
            return None;
        }
        let r0 = self.st.values().next()?.anchor_ns;
        let phase = |s: &CvSt| (s.anchor_ns.wrapping_sub(r0) as f64) % t;
        let mut e = Cd::default();
        let mut s_e = 0.0;
        let mut n_abs = 0;
        for v in self.st.values().filter(|v| v.absolute) {
            let th = 2.0 * PI * (phase(v) - v.delay_ns) / t;
            e += Cd::new(th.cos(), th.sin());
            s_e += v.sigma_ns * v.sigma_ns;
            n_abs += 1;
        }
        let mut ep = 0.0;
        if n_abs > 0 {
            ep = e.arg() / (2.0 * PI) * t;
            s_e = s_e.sqrt() / n_abs as f64;
        }
        let corr = if s.absolute {
            0.0
        } else {
            wrap_period(ep + s.delay_ns - phase(s), t)
        };
        let prop = 2e-4 * s.delay_ns;
        let sg = if s.absolute {
            s.sigma_ns
        } else {
            (s.sigma_ns * s.sigma_ns + s_e * s_e + prop * prop).sqrt()
        };
        Some((corr, sg, n_abs > 0))
    }
}
