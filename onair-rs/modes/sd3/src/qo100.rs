// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! QO-100 (Es'hail-2) tools, a port of core/src/qo100 (qo100_dsp, qo100_plan, qo100_rx, qo100_gen): the geostationary amateur
//! satellite's downlink, 10489.5 - 10500 MHz, through a Ku-band LNB (IF 739.5 - 750 MHz with the usual 9750 MHz oscillator).
//!
//! * Beacon lock: the two CW beacons of the narrowband transponder (10489.500 and 10490.000 MHz) are found in a +-600 kHz search,
//!   then followed by a fine estimate (about 1.2 Hz bins, a new value every 0.42 s); a gated alpha-beta tracker turns them into one
//!   smooth LNB error and drift, which corrects every frequency shown ("held" keeps the last correction while the beacons are out).
//! * The narrowband transponder as a high-resolution spectrum (about 76 Hz bins) with its signals listed and checked against the
//!   band plan, and SSB listening: upper sideband, 300 - 3000 Hz, on the corrected dial, as 48 kHz audio.
//! * The wideband transponder: the radio's whole band, its DATV carriers measured (width, symbol rate, Es/N0) for the DVB-S2 mode.
//!
//! Frequencies: "apparent" RF is what the IF gives with the nominal LO. The LNB's oscillator is off by the LNB error (actual LO =
//! nominal + error), so apparent = true - error for both kinds of LNB; the beacons measure the error, and true = apparent + error.

use onair_core::{
    AudioBlock, Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut,
};
use onair_dsp::fir::lowpass_taps;
use onair_dsp::{ComplexFir, FirDecimator, Mixer, Nco, Resampler};
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

pub const ID: &str = "qo_100";

pub const LOW_BEACON_HZ: f64 = 10489.500e6;
pub const PSK_BEACON_HZ: f64 = 10489.750e6;
pub const HIGH_BEACON_HZ: f64 = 10490.000e6;
pub const NB_LO_HZ: f64 = 10489.500e6;
pub const NB_HI_HZ: f64 = 10490.000e6;
pub const NB_CENTRE_HZ: f64 = 10489.750e6;
pub const WB_LO_HZ: f64 = 10491.000e6;
pub const WB_HI_HZ: f64 = 10499.000e6;
pub const DATV_BEACON_HZ: f64 = 10491.500e6;
pub const DATV_BEACON_SYM: f64 = 1.5e6;
pub const DOWN_LO_HZ: f64 = 10489.500e6;
pub const DOWN_HI_HZ: f64 = 10500.000e6;
/// Radio centre for the whole downlink at 10 Msps.
pub const WHOLE_CENTRE_HZ: f64 = 10494.000e6;
/// Radio centre for the narrowband transponder alone (2 Msps and up).
pub const NARROW_CENTRE_HZ: f64 = 10490.100e6;

/// The LNB oscillators offered (MHz, name).
pub const LO_PRESETS: [(&str, f64); 4] = [
    ("9750", 9750e6),
    ("9739", 9739e6),
    ("10000", 10000e6),
    ("10600", 10600e6),
];

pub fn inverted_lo(lo: f64) -> bool {
    lo > DOWN_LO_HZ
}
pub fn if_of(rf: f64, lo: f64) -> f64 {
    if inverted_lo(lo) { lo - rf } else { rf - lo }
}
pub fn rf_of(iff: f64, lo: f64) -> f64 {
    if inverted_lo(lo) { lo - iff } else { iff + lo }
}

// ------------------------------------------------------------------ band plan

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlanUse {
    Beacon,
    Cw,
    NarrowDigital,
    Digital,
    Ssb,
    Mixed,
}

pub struct PlanSegment {
    pub lo: f64,
    pub hi: f64,
    pub usage: PlanUse,
    pub name: &'static str,
    pub max_bw: f64,
}

const fn seg(lo: f64, hi: f64, usage: PlanUse, name: &'static str, max_bw: f64) -> PlanSegment {
    PlanSegment {
        lo,
        hi,
        usage,
        name,
        max_bw,
    }
}

/// The published band plan of the narrowband transponder (AMSAT-DL / BATC), lowest first.
pub const BAND_PLAN: [PlanSegment; 9] = [
    seg(
        10489.500e6,
        10489.505e6,
        PlanUse::Beacon,
        "lower CW beacon",
        0.0,
    ),
    seg(10489.505e6, 10489.540e6, PlanUse::Cw, "CW only", 500.0),
    seg(
        10489.540e6,
        10489.580e6,
        PlanUse::NarrowDigital,
        "narrow digital (up to 500 Hz)",
        500.0,
    ),
    seg(
        10489.580e6,
        10489.650e6,
        PlanUse::Digital,
        "digital (up to 2.7 kHz)",
        2700.0,
    ),
    seg(10489.650e6, 10489.745e6, PlanUse::Ssb, "SSB only", 2700.0),
    seg(
        10489.745e6,
        10489.755e6,
        PlanUse::Beacon,
        "middle beacon (400 bit/s BPSK)",
        0.0,
    ),
    seg(10489.755e6, 10489.850e6, PlanUse::Ssb, "SSB only", 2700.0),
    seg(
        10489.850e6,
        10489.995e6,
        PlanUse::Mixed,
        "mixed and special modes (up to 2.7 kHz)",
        2700.0,
    ),
    seg(
        10489.995e6,
        10490.000e6,
        PlanUse::Beacon,
        "experimental beacon",
        0.0,
    ),
];

pub fn segment_at(rf: f64) -> Option<&'static PlanSegment> {
    BAND_PLAN.iter().find(|s| rf >= s.lo && rf < s.hi)
}

/// "" when the signal fits its segment, else the reason.
pub fn plan_problem(centre: f64, width: f64) -> String {
    let Some(s) = segment_at(centre) else {
        return "outside the narrowband transponder".into();
    };
    if s.usage == PlanUse::Beacon {
        return String::new();
    }
    if width > s.max_bw * 1.15 {
        return format!(
            "{width:.0} Hz wide, the {} segment allows {:.0} Hz",
            s.name, s.max_bw
        );
    }
    String::new()
}

/// Where a click on a signal puts the dial (top edge and -6 dB width), and the mode.
pub fn click_tune(top: f64, width: f64) -> (f64, &'static str) {
    let s = segment_at(top - 0.5 * width);
    let cw = width < 400.0
        && s.is_none_or(|s| {
            matches!(
                s.usage,
                PlanUse::Cw | PlanUse::NarrowDigital | PlanUse::Beacon
            )
        });
    if cw {
        return (top - 700.0, "CW");
    }
    let digital = s.is_some_and(|s| matches!(s.usage, PlanUse::Digital | PlanUse::NarrowDigital));
    (
        top - width - 300.0,
        if digital {
            "USB (digital)"
        } else {
            "USB (SSB)"
        },
    )
}

pub const DATV_THRESHOLD_DB: f64 = 2.0;

/// A plain quality word for a DATV carrier from its Es/N0.
pub fn datv_quality(esn0: f64, decoding: bool, ts_lock: bool) -> &'static str {
    let good = esn0 >= DATV_THRESHOLD_DB + 6.0;
    if decoding && ts_lock {
        return if good { "good" } else { "locked" };
    }
    if esn0 < 1.0 {
        "no signal"
    } else if esn0 < DATV_THRESHOLD_DB + 1.5 {
        "weak"
    } else if good {
        "good"
    } else {
        "strong enough to try"
    }
}

// ------------------------------------------------------------------ DSP pieces

/// Decimation by 2 per stage, as many stages as keep the output at `min_out` or above; `pass` either side of 0 is kept.
struct Decimator {
    st: Vec<FirDecimator<Complex32>>,
    out_rate: f64,
    a: Vec<Complex32>,
    b: Vec<Complex32>,
}

impl Decimator {
    fn new(in_rate: f64, pass: f64, min_out: f64) -> Self {
        let mut st = Vec::new();
        let mut r = in_rate;
        while r / 2.0 >= min_out && r / 2.0 > 2.2 * pass && st.len() < 24 {
            let tr = (0.5 - 2.0 * pass / r).max(0.02) as f32;
            st.push(FirDecimator::with_taps(2, lowpass_taps(0.25, tr)));
            r /= 2.0;
        }
        Decimator {
            st,
            out_rate: r,
            a: Vec::new(),
            b: Vec::new(),
        }
    }

    fn factor(&self) -> usize {
        1 << self.st.len()
    }

    fn reset(&mut self) {
        self.st.iter_mut().for_each(|s| s.reset());
    }

    /// Appends.
    fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
        if self.st.is_empty() {
            out.extend_from_slice(x);
            return;
        }
        self.a.clear();
        self.a.extend_from_slice(x);
        for s in self.st.iter_mut() {
            s.process(&self.a, &mut self.b);
            std::mem::swap(&mut self.a, &mut self.b);
        }
        out.extend_from_slice(&self.a);
    }
}

/// Hann-windowed power spectra of blocks of N, accumulated (shifted: bin N/2 = 0 Hz).
struct Spec {
    n: usize,
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    wsum2: f64,
    buf: Vec<Complex32>,
    tmp: Vec<Complex32>,
}

impl Spec {
    fn new(n: usize) -> Self {
        let fft = FftPlanner::new().plan_fft_forward(n);
        let win: Vec<f32> = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
            .collect();
        let s: f64 = win.iter().map(|&w| w as f64).sum();
        Spec {
            n,
            fft,
            win,
            wsum2: s * s,
            buf: Vec::with_capacity(n),
            tmp: vec![Complex32::default(); n],
        }
    }

    /// The spectrum of `x` (N samples) into `tmp`, its power added to `acc`.
    fn power(&mut self, x: &[Complex32], acc: &mut Vec<f64>) {
        let n = self.n;
        for i in 0..n {
            self.tmp[i] = x[i] * self.win[i];
        }
        self.fft.process(&mut self.tmp);
        if acc.len() != n {
            *acc = vec![0.0; n];
        }
        for i in 0..n {
            acc[i] += self.tmp[(i + n / 2) % n].norm_sqr() as f64 / self.wsum2;
        }
    }
}

fn pow2_at_least(v: f64, lo: usize, hi: usize) -> usize {
    let mut k = lo;
    while (k as f64) < v && k < hi {
        k <<= 1;
    }
    k
}

fn median(v: &[f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut v = v.to_vec();
    let m = v.len() / 2;
    *v.select_nth_unstable_by(m, f64::total_cmp).1
}

/// The offset (bins, -0.5 .. 0.5) of the top of a parabola through three log powers.
fn parabola(a: f64, b: f64, c: f64) -> f64 {
    let (la, lb, lc) = (
        10.0 * (a + 1e-30).log10(),
        10.0 * (b + 1e-30).log10(),
        10.0 * (c + 1e-30).log10(),
    );
    let d = la - 2.0 * lb + lc;
    if d < 0.0 {
        (0.5 * (la - lc) / d).clamp(-0.5, 0.5)
    } else {
        0.0
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Peak {
    pub ok: bool,
    pub hz: f64,
    pub snr_db: f64,
    pub level_db: f64,
}

/// The strongest carrier of a shifted power spectrum within +-max_hz of 0.
pub fn strongest(pow: &[f64], rate: f64, max_hz: f64) -> Peak {
    let n = pow.len();
    if n < 8 || rate <= 0.0 {
        return Peak::default();
    }
    let bin = rate / n as f64;
    let span = ((n / 2 - 2) as f64).min(max_hz / bin).max(0.0) as usize;
    let mut best = n / 2 - span;
    for k in n / 2 - span..=n / 2 + span {
        if pow[k] > pow[best] {
            best = k;
        }
    }
    if best == 0 || best >= n - 1 {
        return Peak::default();
    }
    let med = median(pow);
    let d = parabola(pow[best - 1], pow[best], pow[best + 1]);
    Peak {
        ok: true,
        hz: (best as f64 + d - (n / 2) as f64) * bin,
        level_db: 10.0 * (pow[best] + 1e-30).log10(),
        snr_db: 10.0 * ((pow[best] + 1e-30) / (med + 1e-30)).log10(),
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BeaconFit {
    pub ok: bool,
    pub shift_hz: f64,
    pub low_db: f64,
    pub high_db: f64,
    pub floor_db: f64,
}

/// The CW beacon pair in an averaged spectrum (bin k at f0 + k * bin, apparent RF): the shift e (|e| <= max_shift) where both
/// beacons + e hold a carrier at least min_db over the median.
pub fn find_beacons(pow: &[f64], f0: f64, bin: f64, max_shift: f64, min_db: f64) -> BeaconFit {
    let mut r = BeaconFit::default();
    let n = pow.len() as i64;
    if n < 16 || bin <= 0.0 {
        return r;
    }
    let med = median(pow);
    r.floor_db = 10.0 * (med + 1e-30).log10();
    let at = |k: i64| {
        (k - 1..=k + 1)
            .filter(|&j| j >= 0 && j < n)
            .map(|j| pow[j as usize])
            .fold(0.0, f64::max)
    };
    let steps = (max_shift / bin) as i64;
    let (mut best, mut best_s, mut any) = (0.0, 0i64, false);
    for s in -steps..=steps {
        let e = s as f64 * bin;
        let kl = ((LOW_BEACON_HZ + e - f0) / bin).round() as i64;
        let kh = ((HIGH_BEACON_HZ + e - f0) / bin).round() as i64;
        if kl < 2 || kh > n - 3 {
            continue;
        }
        let sc = at(kl).min(at(kh));
        if !any || sc > best {
            best = sc;
            best_s = s;
            any = true;
        }
    }
    if !any || 10.0 * ((best + 1e-30) / (med + 1e-30)).log10() < min_db {
        return r;
    }
    let mut fsum = 0.0;
    let mut lv = [0.0; 2];
    for b in 0..2 {
        let nom = if b == 1 {
            HIGH_BEACON_HZ
        } else {
            LOW_BEACON_HZ
        };
        let k0 = ((nom + best_s as f64 * bin - f0) / bin).round() as i64;
        let mut k = k0;
        for j in k0 - 1..=k0 + 1 {
            if j > 0 && j < n - 1 && pow[j as usize] > pow[k as usize] {
                k = j;
            }
        }
        if k <= 0 || k >= n - 1 {
            return r;
        }
        let ku = k as usize;
        let f = f0 + (k as f64 + parabola(pow[ku - 1], pow[ku], pow[ku + 1])) * bin;
        fsum += f - nom;
        lv[b] = 10.0 * (pow[ku] + 1e-30).log10();
    }
    r.ok = true;
    r.shift_hz = fsum / 2.0;
    r.low_db = lv[0];
    r.high_db = lv[1];
    r
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BeaconMeas {
    pub ok: bool,
    pub err_hz: f64,
    pub snr_db: f64,
}

/// Two beacons 500 kHz apart agree to this when they measure one LNB error.
const BEACON_AGREE_HZ: f64 = 60.0;

/// The beacon tracker: raw fine estimates of the LNB error -> one steady, slew-limited correction (a gated alpha-beta filter;
/// a new level only when the beacons agree on it several epochs in a row; coasts on the drift when they fade).
#[derive(Clone, Debug, Default)]
pub struct BeaconTracker {
    locked: bool,
    init: bool,
    est: f64,
    rate: f64,
    t_est: f64,
    out: f64,
    t_out: f64,
    miss_run: i32,
    cand_n: i32,
    cand_two: bool,
    cand_sum: f64,
    inno: Vec<f64>,
    n_acc: i32,
}

impl BeaconTracker {
    pub const SLEW_HZ_PER_SEC: f64 = 100.0;
    pub const GATE_MIN_HZ: f64 = 8.0;
    pub const GATE_MAX_HZ: f64 = 40.0;

    pub fn locked(&self) -> bool {
        self.locked
    }
    pub fn estimate(&self) -> f64 {
        self.est
    }
    pub fn rate_hz_per_sec(&self) -> f64 {
        self.rate
    }
    pub fn miss_run(&self) -> i32 {
        self.miss_run
    }

    pub fn gate_hz(&self) -> f64 {
        if self.inno.len() < 6 {
            return 15.0;
        }
        let a: Vec<f64> = self.inno.iter().map(|v| v.abs()).collect();
        (5.0 * 1.4826 * median(&a)).clamp(Self::GATE_MIN_HZ, Self::GATE_MAX_HZ)
    }

    fn miss(&mut self) {
        self.miss_run += 1;
    }

    fn accept(&mut self, t: f64, z: f64) -> bool {
        if !self.init {
            self.est = z;
            self.rate = 0.0;
            self.t_est = t;
            self.out = z;
            self.t_out = t;
            self.init = true;
            self.locked = true;
            self.miss_run = 0;
            self.inno.clear();
            self.n_acc = 1;
            return true;
        }
        let dt = (t - self.t_est).clamp(0.05, 5.0);
        let p = self.est + self.rate * dt;
        let r = z - p;
        let (a, b) = if self.n_acc < 4 {
            (0.6, 0.15)
        } else {
            (0.3, 0.04)
        };
        self.est = p + a * r;
        self.rate = (self.rate + b / dt * r).clamp(-20.0, 20.0);
        self.t_est = t;
        self.inno.push(r);
        if self.inno.len() > 16 {
            self.inno.remove(0);
        }
        self.n_acc += 1;
        self.miss_run = 0;
        self.locked = true;
        true
    }

    /// One epoch at time t: the lower and the upper beacon. True when an estimate was taken.
    pub fn update(&mut self, t: f64, m: &[BeaconMeas; 2]) -> bool {
        let (g0, g1) = (m[0].ok, m[1].ok);
        if !g0 && !g1 {
            self.miss();
            return false;
        }
        if self.init {
            let p = self.est + self.rate * (t - self.t_est).clamp(0.0, 30.0);
            let gate = self.gate_hz();
            let in0 = g0 && (m[0].err_hz - p).abs() <= gate;
            let in1 = g1 && (m[1].err_hz - p).abs() <= gate;
            if in0 || in1 {
                let mut z = if in0 { m[0].err_hz } else { m[1].err_hz };
                if in0 && in1 {
                    z = if (m[0].err_hz - m[1].err_hz).abs() <= BEACON_AGREE_HZ {
                        0.5 * (m[0].err_hz + m[1].err_hz)
                    } else if (m[0].err_hz - p).abs() <= (m[1].err_hz - p).abs() {
                        m[0].err_hz
                    } else {
                        m[1].err_hz
                    };
                }
                self.cand_n = 0;
                return self.accept(t, z);
            }
        }
        let two = g0 && g1 && (m[0].err_hz - m[1].err_hz).abs() < BEACON_AGREE_HZ;
        if g0 && g1 && !two {
            self.cand_n = 0;
            self.miss();
            return false;
        }
        let z = if two {
            0.5 * (m[0].err_hz + m[1].err_hz)
        } else if g0 {
            m[0].err_hz
        } else {
            m[1].err_hz
        };
        if self.cand_n > 0 && (z - self.cand_sum / self.cand_n as f64).abs() < 15.0 {
            self.cand_n += 1;
            self.cand_sum += z;
            self.cand_two = self.cand_two && two;
        } else {
            self.cand_n = 1;
            self.cand_sum = z;
            self.cand_two = two;
        }
        let need = match (self.init, self.cand_two) {
            (true, true) => 4,
            (true, false) => 10,
            (false, true) => 3,
            (false, false) => 5,
        };
        if self.cand_n >= need {
            let v = self.cand_sum / self.cand_n as f64;
            self.cand_n = 0;
            if self.init {
                // a step: keep the drift, restart the gate
                self.est = v;
                self.t_est = t;
                self.inno.clear();
                self.n_acc = 4;
                self.miss_run = 0;
                self.locked = true;
                return true;
            }
            self.accept(t, v);
            return true;
        }
        self.miss();
        false
    }

    /// The smooth correction at time t (call with non-decreasing t).
    pub fn value(&mut self, t: f64) -> f64 {
        if !self.init {
            return 0.0;
        }
        let coast = (t - self.t_est).clamp(0.0, 30.0);
        let target = self.est + self.rate * coast;
        let dt = (t - self.t_out).max(0.0);
        self.t_out = self.t_out.max(t);
        let lim = Self::SLEW_HZ_PER_SEC * dt;
        self.out += (target - self.out).clamp(-lim, lim);
        self.out
    }
}

/// Least-squares slope of (t, v) per minute; None with fewer than 3 points or no time spread.
pub fn slope_per_min(t: &[f64], v: &[f64]) -> Option<f64> {
    let n = t.len().min(v.len());
    if n < 3 {
        return None;
    }
    let mt = t[..n].iter().sum::<f64>() / n as f64;
    let mv = v[..n].iter().sum::<f64>() / n as f64;
    let (mut sxx, mut sxy) = (0.0, 0.0);
    for i in 0..n {
        sxx += (t[i] - mt) * (t[i] - mt);
        sxy += (t[i] - mt) * (v[i] - mv);
    }
    (sxx >= 1e-9).then(|| sxy / sxx * 60.0)
}

// ------------------------------------------------------------------ SSB listening

/// Upper sideband, 300 .. 3000 Hz above the dial, to 48 kHz audio with a slow AGC.
struct Ssb {
    rate: f64,
    mix: Mixer,
    res: Resampler,
    lp: ComplexFir,
    up: Nco,
    env: f32,
    off: f64,
    pow: f64,
    cnt: u64,
    a: Vec<Complex32>,
    b: Vec<Complex32>,
    c: Vec<Complex32>,
}

pub const AUDIO_RATE: f64 = 48_000.0;

impl Ssb {
    fn new(rate: f64) -> Self {
        Ssb {
            rate,
            mix: Mixer::new(rate, 0.0),
            res: Resampler::with_passband(rate, AUDIO_RATE, 0.5),
            lp: ComplexFir::new(lowpass_taps(
                1500.0 / AUDIO_RATE as f32,
                300.0 / AUDIO_RATE as f32,
            )),
            up: Nco::new(AUDIO_RATE, 1650.0),
            env: 0.0,
            off: f64::NAN,
            pow: 0.0,
            cnt: 0,
            a: Vec::new(),
            b: Vec::new(),
            c: Vec::new(),
        }
    }

    /// Appends audio; `off`: where the dial is in the input.
    fn feed(&mut self, x: &[Complex32], off: f64, out: &mut Vec<f32>) {
        if off != self.off {
            self.off = off;
            self.mix.set_shift(-(off + 1650.0));
        }
        let _ = self.rate;
        self.a.clear();
        self.a.extend_from_slice(x);
        self.mix.process_in_place(&mut self.a);
        self.res.process(&self.a, &mut self.b);
        self.lp.process(&self.b, &mut self.c);
        for &v in &self.c {
            let y = v * self.up.next_sample();
            let m2 = v.norm_sqr();
            self.pow += m2 as f64;
            self.cnt += 1;
            let mag = m2.sqrt();
            self.env += if mag > self.env { 0.002 } else { 0.00002 } * (mag - self.env);
            out.push((y.re * 0.5 / (self.env + 1e-9)).clamp(-1.0, 1.0));
        }
    }
}

// ------------------------------------------------------------------ receiver

const FINE_SNR_DB: f64 = 15.0;
const FINE_N: usize = 4096;
const DROP_MAX: i32 = 40;
const MISS_MAX: i32 = 6;

#[derive(Clone, Debug, Default)]
pub struct Beacon {
    pub nominal: f64,
    pub found: bool,
    /// Apparent RF (nominal LO, no correction).
    pub rf: f64,
    pub snr_db: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Signal {
    /// Top of the signal (CW: the carrier), corrected.
    pub rf: f64,
    pub width: f64,
    pub level_db: f32,
    pub snr_db: f32,
    /// 0 lower CW, 1 PSK, 2 upper CW.
    pub beacon: Option<usize>,
}

#[derive(Clone, Debug, Default)]
pub struct Datv {
    pub rf: f64,
    pub iff: f64,
    pub bw3: f64,
    pub sym: f64,
    pub snr_db: f32,
    pub looks_dvbs: bool,
    pub beacon: bool,
}

#[derive(Clone, Debug)]
struct Settings {
    lo: f64,
    centre_if: f64,
    search: f64,
    dial: f64,
    detail: usize,
    auto_corr: bool,
    seed: f64,
    listen: bool,
    squelch: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            lo: 9750e6,
            centre_if: 0.0,
            search: 600e3,
            dial: 10489.600e6,
            detail: 1,
            auto_corr: true,
            seed: 0.0,
            listen: false,
            squelch: false,
        }
    }
}

pub struct Qo100Receiver {
    rate: f64,
    set: Settings,
    lo: f64,
    inv: bool,
    centre_if: f64,
    rc: f64,
    // narrowband
    nb_ok: bool,
    nb_rate: f64,
    nb_use: f64,
    nb_nco: Nco,
    nb_dec: Decimator,
    nb_spec: Spec,
    nb_acc: Vec<f64>,
    nb_avg: Vec<f64>,
    sr_acc: Vec<f64>,
    nb_acc_n: usize,
    sr_n: usize,
    // fine beacon estimates
    fine_on: bool,
    fine_nco: [Nco; 2],
    fine_dec: [Decimator; 2],
    fine_buf: [Vec<Complex32>; 2],
    fine_rate: f64,
    fine_spec: Spec,
    fine_pw: Vec<f64>,
    last_pk: [Peak; 2],
    epoch_ready: [bool; 2],
    miss: i32,
    tr: BeaconTracker,
    // the lock
    state: u8,
    corr_valid: bool,
    lnb_err: f64,
    lock_start: f64,
    meas: u64,
    hist: Vec<(f64, f64)>,
    // wideband
    wb_n: usize,
    wb_hop: u64,
    wb_skip: u64,
    wb_spec: Spec,
    wb_acc: Vec<f64>,
    wb_avg: Vec<f64>,
    wb_acc_n: usize,
    // SSB
    ssb: Ssb,
    aud: Vec<f32>,
    aud_pow: f64,
    aud_n: u64,
    audio_db: f32,
    sq_floor: f64,
    sq_acc: f64,
    sq_n: usize,
    sq_open: bool,
    sq_hold: i32,
    // buffers and counters
    tmp: Vec<Complex32>,
    mixed: Vec<Complex32>,
    nb_s: Vec<Complex32>,
    fine_s: Vec<Complex32>,
    in_samples: u64,
    nb_count: u64,
    next_pub: u64,
    next_tab: f64,
    power: f64,
    n_power: u64,
    power_db: f64,
    // what was published
    beacons: [Beacon; 3],
    signals: Vec<Signal>,
    datv: Vec<Datv>,
    nb_floor_db: f32,
    wb_ok: bool,
    drift: Option<f64>,
    events: Vec<Decode>,
}

impl Qo100Receiver {
    pub fn new(rate: f64) -> Self {
        Self::with_settings(rate, Settings::default())
    }

    fn with_settings(rate: f64, set: Settings) -> Self {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            10e6
        };
        let lo = set.lo;
        let inv = inverted_lo(lo);
        let centre_if = if set.centre_if > 0.0 {
            set.centre_if
        } else {
            if_of(
                if rate >= 9e6 {
                    WHOLE_CENTRE_HZ
                } else {
                    NARROW_CENTRE_HZ
                },
                lo,
            )
        };
        let rc = rf_of(centre_if, lo);
        let nb_off = NB_CENTRE_HZ - rc;
        let nb_ok = nb_off.abs() + 260e3 < 0.48 * rate;
        let nb_dec = Decimator::new(rate, (0.4 * rate).min(1.0e6), 1.8e6);
        let nb_rate = nb_dec.out_rate;
        let nb_use = (if nb_dec.factor() > 1 {
            (0.4 * rate).min(1.0e6)
        } else {
            0.45 * nb_rate
        })
        .min(0.48 * rate - nb_off.abs());
        let dm = set.detail.clamp(1, 4);
        let nb_spec = Spec::new(pow2_at_least(
            nb_rate / 100.0 * dm as f64,
            4096 * dm,
            65536 * dm,
        ));
        let fine_dec = [
            Decimator::new(nb_rate, 1200.0, 3500.0),
            Decimator::new(nb_rate, 1200.0, 3500.0),
        ];
        let fine_rate = fine_dec[0].out_rate;
        let wb_n = pow2_at_least(rate / 1500.0, 1024, 16384);
        let ssb = Ssb::new(nb_rate);
        Qo100Receiver {
            rate,
            lo,
            inv,
            centre_if,
            rc,
            nb_ok,
            nb_rate,
            nb_use,
            nb_nco: Nco::new(rate, -nb_off),
            nb_dec,
            nb_spec,
            nb_acc: Vec::new(),
            nb_avg: Vec::new(),
            sr_acc: Vec::new(),
            nb_acc_n: 0,
            sr_n: 0,
            fine_on: false,
            fine_nco: [Nco::new(nb_rate, 0.0), Nco::new(nb_rate, 0.0)],
            fine_dec,
            fine_buf: [Vec::new(), Vec::new()],
            fine_rate,
            fine_spec: Spec::new(FINE_N),
            fine_pw: vec![0.0; FINE_N],
            last_pk: [Peak::default(); 2],
            epoch_ready: [false; 2],
            miss: 0,
            tr: BeaconTracker::default(),
            state: if nb_ok { 1 } else { 0 },
            corr_valid: false,
            lnb_err: 0.0,
            lock_start: 0.0,
            meas: 0,
            hist: Vec::new(),
            wb_n,
            wb_hop: (wb_n as u64).max((rate / 40.0) as u64),
            wb_skip: 0,
            wb_spec: Spec::new(wb_n),
            wb_acc: Vec::new(),
            wb_avg: Vec::new(),
            wb_acc_n: 0,
            ssb,
            aud: Vec::new(),
            aud_pow: 0.0,
            aud_n: 0,
            audio_db: -200.0,
            sq_floor: 0.0,
            sq_acc: 0.0,
            sq_n: 0,
            sq_open: false,
            sq_hold: 0,
            tmp: Vec::new(),
            mixed: Vec::new(),
            nb_s: Vec::new(),
            fine_s: Vec::new(),
            in_samples: 0,
            nb_count: 0,
            next_pub: 0,
            next_tab: 0.0,
            power: 0.0,
            n_power: 0,
            power_db: -200.0,
            beacons: Default::default(),
            signals: Vec::new(),
            datv: Vec::new(),
            nb_floor_db: -200.0,
            wb_ok: false,
            drift: None,
            events: Vec::new(),
            set,
        }
    }

    fn restart(&mut self) {
        let set = self.set.clone();
        *self = Self::with_settings(self.rate, set);
    }

    fn t_sec(&self) -> f64 {
        self.in_samples as f64 / self.rate
    }

    /// The correction applied now (Hz).
    pub fn corr(&self) -> f64 {
        if !self.set.auto_corr {
            0.0
        } else if self.corr_valid {
            self.lnb_err
        } else {
            self.set.seed
        }
    }

    /// The measured LNB error (actual LO - nominal), when there is one.
    pub fn lnb_error(&self) -> Option<f64> {
        self.corr_valid.then_some(self.lnb_err)
    }

    pub fn state(&self) -> u8 {
        self.state
    }
    pub fn signals(&self) -> &[Signal] {
        &self.signals
    }
    pub fn datv(&self) -> &[Datv] {
        &self.datv
    }
    pub fn beacons(&self) -> &[Beacon; 3] {
        &self.beacons
    }
    pub fn drift_hz_per_min(&self) -> Option<f64> {
        self.drift
    }

    fn start_fine(&mut self, shift: f64) {
        let c = [
            LOW_BEACON_HZ + shift - NB_CENTRE_HZ,
            HIGH_BEACON_HZ + shift - NB_CENTRE_HZ,
        ];
        for i in 0..2 {
            self.fine_nco[i] = Nco::new(self.nb_rate, -c[i]);
            self.fine_dec[i].reset();
            self.fine_buf[i].clear();
            self.epoch_ready[i] = false;
        }
        self.fine_on = true;
        self.miss = 0;
    }

    fn fine_centre(&self, i: usize) -> f64 {
        -self.fine_nco[i].frequency()
    }

    fn epoch(&mut self, now: f64) {
        self.epoch_ready = [false; 2];
        let mut bm = [BeaconMeas::default(); 2];
        for i in 0..2 {
            bm[i].ok = self.last_pk[i].ok && self.last_pk[i].snr_db >= FINE_SNR_DB;
            bm[i].snr_db = self.last_pk[i].snr_db;
            let nom = if i == 1 {
                HIGH_BEACON_HZ
            } else {
                LOW_BEACON_HZ
            };
            bm[i].err_hz = nom - (NB_CENTRE_HZ + self.fine_centre(i) + self.last_pk[i].hz);
        }
        let took = self.tr.update(now, &bm);
        if took && self.tr.locked() {
            if self.state != 2 {
                if !self.corr_valid {
                    self.lock_start = now;
                }
                let e = self.tr.estimate();
                self.events.push(
                    Decode::new(
                        ModeId(ID),
                        format!(
                            "Beacons locked: LNB error {:+.3} kHz ({:+.3} ppm)",
                            e / 1e3,
                            e / self.lo * 1e6
                        ),
                    )
                    .field("event", "lock")
                    .field("lnb_error_hz", format!("{e:.1}"))
                    .field("lnb_error_ppm", format!("{:.4}", e / self.lo * 1e6)),
                );
            }
            self.state = 2;
            self.corr_valid = true;
            self.meas += 1;
            self.miss = 0;
            self.lnb_err = self.tr.value(now);
            self.hist.push((now, self.lnb_err));
            if self.hist.len() > 1500 {
                self.hist.drain(..300);
            }
            // keep each beacon near the middle of its fine channel
            if (0..2).any(|i| bm[i].ok && self.last_pk[i].hz.abs() > 300.0) {
                let e = self.tr.estimate();
                self.start_fine(-e);
            }
        } else {
            self.miss += 1;
            if self.miss >= MISS_MAX && self.state == 2 {
                self.state = 3;
                self.events.push(
                    Decode::new(ModeId(ID), "Beacons lost: keeping the last correction")
                        .field("event", "lost"),
                );
            }
            if self.miss >= if self.tr.locked() { DROP_MAX } else { MISS_MAX } {
                self.fine_on = false;
                self.sr_acc.clear();
                self.sr_n = 0;
            }
        }
    }

    fn search(&mut self) {
        let bin = self.nb_rate / self.nb_spec.n as f64;
        let m: Vec<f64> = self
            .sr_acc
            .iter()
            .map(|v| v / self.sr_n.max(1) as f64)
            .collect();
        let max_shift = self.set.search.min(self.nb_use - 252e3).max(0.0);
        let f = find_beacons(
            &m,
            NB_CENTRE_HZ - (self.nb_spec.n / 2) as f64 * bin,
            bin,
            max_shift,
            12.0,
        );
        self.sr_acc.clear();
        self.sr_n = 0;
        if f.ok {
            log::debug!(
                "QO-100: beacons found {:+.1} kHz from nominal",
                f.shift_hz / 1e3
            );
            self.start_fine(f.shift_hz);
        }
    }

    /// One narrowband sample: the spectrum, the search, the fine channels.
    fn nb_sample(&mut self, x: Complex32) {
        let n = self.nb_spec.n;
        self.nb_spec.buf.push(x);
        if self.nb_spec.buf.len() == n {
            let buf = std::mem::take(&mut self.nb_spec.buf);
            let mut acc = std::mem::take(&mut self.nb_acc);
            self.nb_spec.power(&buf, &mut acc);
            self.nb_acc = acc;
            self.nb_acc_n += 1;
            if !self.fine_on {
                if self.sr_acc.len() != n {
                    self.sr_acc = vec![0.0; n];
                }
                for i in 0..n {
                    self.sr_acc[i] +=
                        self.nb_spec.tmp[(i + n / 2) % n].norm_sqr() as f64 / self.nb_spec.wsum2;
                }
                self.sr_n += 1;
                if (self.sr_n * n) as f64 / self.nb_rate >= 0.5 {
                    self.search();
                }
            }
            self.nb_spec.buf = buf;
            self.nb_spec.buf.clear();
        }
        if self.fine_on {
            for i in 0..2 {
                if !self.fine_on {
                    break;
                }
                let v = x * self.fine_nco[i].next_sample();
                self.fine_s.clear();
                let one = [v];
                let mut fs = std::mem::take(&mut self.fine_s);
                self.fine_dec[i].process(&one, &mut fs);
                for &y in &fs {
                    self.fine_buf[i].push(y);
                    if self.fine_buf[i].len() < FINE_N {
                        continue;
                    }
                    self.fine_pw.iter_mut().for_each(|p| *p = 0.0);
                    let mut pw = std::mem::take(&mut self.fine_pw);
                    let b = std::mem::take(&mut self.fine_buf[i]);
                    self.fine_spec.power(&b, &mut pw);
                    self.fine_buf[i] = b;
                    self.fine_buf[i].drain(..FINE_N / 2);
                    self.last_pk[i] = strongest(
                        &pw,
                        self.fine_rate,
                        if self.state == 2 { 400.0 } else { 1000.0 },
                    );
                    self.fine_pw = pw;
                    self.epoch_ready[i] = true;
                    if self.epoch_ready[0] && self.epoch_ready[1] {
                        self.epoch(self.nb_count as f64 / self.nb_rate);
                    }
                }
                self.fine_s = fs;
            }
        }
    }

    fn nb_feed(&mut self, x: &[Complex32], out_audio: &mut Vec<f32>) {
        if self.corr_valid && self.tr.locked() {
            self.lnb_err = self.tr.value(self.t_sec());
        }
        for &v in x {
            self.nb_count += 1;
            self.nb_sample(v);
        }
        if self.set.listen {
            let off = self.set.dial - self.corr() - NB_CENTRE_HZ;
            self.aud.clear();
            let mut aud = std::mem::take(&mut self.aud);
            self.ssb.feed(x, off, &mut aud);
            self.aud_pow += self.ssb.pow;
            self.aud_n += self.ssb.cnt;
            self.ssb.pow = 0.0;
            self.ssb.cnt = 0;
            if self.set.squelch {
                for v in aud.iter_mut() {
                    self.sq_acc += (*v as f64) * (*v as f64);
                    self.sq_n += 1;
                    if self.sq_n >= 4800 {
                        let bp = self.sq_acc / self.sq_n as f64;
                        self.sq_acc = 0.0;
                        self.sq_n = 0;
                        self.sq_floor = if self.sq_floor <= 0.0 {
                            bp
                        } else {
                            bp.min(self.sq_floor * 1.0003)
                        };
                        if bp > self.sq_floor * 4.0 + 1e-9 {
                            self.sq_open = true;
                            self.sq_hold = 4;
                        } else if self.sq_hold > 0 && bp > self.sq_floor * 2.5 {
                            self.sq_hold = 4;
                        } else if self.sq_hold > 0 {
                            self.sq_hold -= 1;
                        }
                        if self.sq_hold == 0 {
                            self.sq_open = false;
                        }
                    }
                    if !self.sq_open {
                        *v = 0.0;
                    }
                }
            }
            out_audio.extend_from_slice(&aud);
            self.aud = aud;
        }
    }

    fn chunk(&mut self, x: &[Complex32], audio: &mut Vec<f32>) {
        let c = x.len();
        self.tmp.clear();
        self.mixed.clear();
        for &v0 in x {
            let mut v = if v0.re.is_finite() && v0.im.is_finite() {
                v0
            } else {
                Complex32::default()
            };
            if self.inv {
                v = v.conj();
            }
            self.power += v.norm_sqr() as f64;
            self.n_power += 1;
            self.tmp.push(v);
            if self.nb_ok {
                self.mixed.push(v * self.nb_nco.next_sample());
            }
        }
        // wideband: one block of wb_n every wb_hop samples
        let mut k = 0;
        while k < c {
            if self.wb_skip > 0 {
                let s = (self.wb_skip as usize).min(c - k);
                self.wb_skip -= s as u64;
                k += s;
                continue;
            }
            let take = (c - k).min(self.wb_n - self.wb_spec.buf.len());
            self.wb_spec.buf.extend_from_slice(&self.tmp[k..k + take]);
            k += take;
            if self.wb_spec.buf.len() == self.wb_n {
                let buf = std::mem::take(&mut self.wb_spec.buf);
                let mut acc = std::mem::take(&mut self.wb_acc);
                self.wb_spec.power(&buf, &mut acc);
                self.wb_acc = acc;
                self.wb_acc_n += 1;
                self.wb_spec.buf = buf;
                self.wb_spec.buf.clear();
                self.wb_skip = self.wb_hop - self.wb_n as u64;
            }
        }
        if self.nb_ok {
            self.nb_s.clear();
            let mixed = std::mem::take(&mut self.mixed);
            let mut nb = std::mem::take(&mut self.nb_s);
            self.nb_dec.process(&mixed, &mut nb);
            self.mixed = mixed;
            self.nb_feed(&nb, audio);
            self.nb_s = nb;
        }
        self.in_samples += c as u64;
        if self.in_samples >= self.next_pub {
            self.next_pub = self.in_samples + (self.rate / 10.0) as u64;
            self.publish();
        }
    }

    fn publish(&mut self) {
        let c = self.corr();
        self.wb_ok = (self.rc + 0.45 * self.rate).min(WB_HI_HZ)
            - (self.rc - 0.45 * self.rate).max(WB_LO_HZ)
            >= 2e6;
        let recent: Vec<(f64, f64)> = match self.hist.last() {
            Some(&(t1, _)) => self
                .hist
                .iter()
                .copied()
                .filter(|&(t, _)| t >= t1 - 30.0)
                .collect(),
            None => Vec::new(),
        };
        self.drift = if recent.len() >= 8 && recent[recent.len() - 1].0 - recent[0].0 > 10.0 {
            let (t, v): (Vec<f64>, Vec<f64>) = recent.into_iter().unzip();
            slope_per_min(&t, &v)
        } else {
            None
        };
        let nom = [LOW_BEACON_HZ, PSK_BEACON_HZ, HIGH_BEACON_HZ];
        for i in 0..3 {
            self.beacons[i].nominal = nom[i];
        }
        if self.corr_valid {
            for i in [0, 2] {
                let k = i / 2;
                self.beacons[i].found =
                    self.state == 2 && self.last_pk[k].ok && self.last_pk[k].snr_db >= FINE_SNR_DB;
                self.beacons[i].rf = NB_CENTRE_HZ + self.fine_centre(k) + self.last_pk[k].hz;
                self.beacons[i].snr_db = self.last_pk[k].snr_db;
            }
        }
        // narrowband spectrum
        if self.nb_acc_n > 0 {
            let n = self.nb_acc_n as f64;
            if self.nb_avg.len() != self.nb_acc.len() {
                self.nb_avg = self.nb_acc.iter().map(|v| v / n).collect();
            } else {
                for (a, v) in self.nb_avg.iter_mut().zip(&self.nb_acc) {
                    *a = 0.5 * *a + 0.5 * v / n;
                }
            }
            self.nb_acc.iter_mut().for_each(|v| *v = 0.0);
            self.nb_acc_n = 0;
        }
        self.signals.clear();
        if self.nb_ok && !self.nb_avg.is_empty() {
            let n = self.nb_avg.len() as i64;
            let bin = self.nb_rate / n as f64;
            let f0 = NB_CENTRE_HZ - (n / 2) as f64 * bin;
            let lim = self.nb_use.min(0.5 * self.nb_rate);
            let ka = (((NB_LO_HZ - 50e3 - c).max(NB_CENTRE_HZ - lim) - f0) / bin).ceil() as i64;
            let kb = (((NB_HI_HZ + 50e3 - c).min(NB_CENTRE_HZ + lim) - f0) / bin).floor() as i64;
            let ka = ka.clamp(0, n - 1);
            let kb = kb.clamp(ka, n - 1);
            let nb: Vec<f32> = (ka..=kb)
                .map(|k| (10.0 * (self.nb_avg[k as usize] + 1e-20).log10()) as f32)
                .collect();
            let nb_f0 = f0 + ka as f64 * bin + c;
            let mut s = nb.clone();
            let mid = s.len() / 2;
            let floor = *s.select_nth_unstable_by(mid, f32::total_cmp).1;
            self.nb_floor_db = floor;
            self.signals = find_signals(&nb, nb_f0, bin, floor);
            if self.corr_valid {
                let k0 = ((PSK_BEACON_HZ - nb_f0) / bin).round() as i64;
                let w = (500.0 / bin) as i64 + 1;
                let (mut m, mut km) = (-200f32, -1i64);
                for k in (k0 - w).max(0)..=(k0 + w).min(nb.len() as i64 - 1) {
                    if nb[k as usize] > m {
                        m = nb[k as usize];
                        km = k;
                    }
                }
                self.beacons[1].snr_db = (m - floor) as f64;
                self.beacons[1].found = km >= 0 && m - floor >= 8.0;
                if km >= 0 {
                    self.beacons[1].rf = nb_f0 + km as f64 * bin - c;
                }
            }
        }
        // wideband spectrum and its DATV carriers
        if self.wb_acc_n > 0 {
            let n = self.wb_acc_n as f64;
            if self.wb_avg.len() != self.wb_acc.len() {
                self.wb_avg = self.wb_acc.iter().map(|v| v / n).collect();
            } else {
                for (a, v) in self.wb_avg.iter_mut().zip(&self.wb_acc) {
                    *a = 0.7 * *a + 0.3 * v / n;
                }
            }
            self.wb_acc.iter_mut().for_each(|v| *v = 0.0);
            self.wb_acc_n = 0;
        }
        self.datv.clear();
        if !self.wb_avg.is_empty() && self.wb_ok {
            let n = self.wb_avg.len();
            let wb: Vec<f32> = self
                .wb_avg
                .iter()
                .map(|v| (10.0 * (v + 1e-20).log10()) as f32)
                .collect();
            let bin = self.rate / n as f64;
            let f0 = self.rc - (n / 2) as f64 * bin + c;
            self.datv = find_datv(&wb, f0, bin)
                .into_iter()
                .filter(|d| {
                    d.rf >= WB_LO_HZ - 500e3
                        && d.rf <= DOWN_HI_HZ
                        && d.bw3 >= 60e3
                        && !((d.rf - self.rc - c).abs() < 2.0 * bin && d.bw3 < 10.0 * bin)
                })
                .map(|mut d| {
                    d.iff = if_of(d.rf - c, self.lo);
                    d.beacon = (d.rf - DATV_BEACON_HZ).abs() < 150e3
                        && (d.sym - DATV_BEACON_SYM).abs() < 0.25e6;
                    d
                })
                .take(24)
                .collect();
        }
        if self.aud_n > 0 {
            self.audio_db = (10.0 * (self.aud_pow / self.aud_n as f64 + 1e-20).log10()) as f32;
            self.aud_pow = 0.0;
            self.aud_n = 0;
        }
        self.power_db = if self.n_power > 0 {
            10.0 * (self.power / self.n_power as f64).max(1e-20).log10()
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
    }

    fn tables(&self, out: &mut RxOutput) {
        let mhz = |f: f64| format!("{:.6}", f / 1e6);
        let names = ["lower CW", "PSK (middle)", "upper CW"];
        out.tables.push(TableOut {
            key: "beacons".into(),
            title: "Beacons".into(),
            columns: ["beacon", "nominal MHz", "found", "apparent MHz", "SNR dB"]
                .map(String::from)
                .to_vec(),
            rows: (0..3)
                .map(|i| {
                    let b = &self.beacons[i];
                    vec![
                        names[i].into(),
                        mhz(b.nominal),
                        if b.found { "yes" } else { "no" }.into(),
                        if b.rf != 0.0 {
                            mhz(b.rf)
                        } else {
                            String::new()
                        },
                        format!("{:.1}", b.snr_db),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "signals".into(),
            title: "Narrowband signals".into(),
            columns: [
                "MHz", "width Hz", "level dB", "SNR dB", "what", "segment", "plan",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .signals
                .iter()
                .map(|s| {
                    let what = match s.beacon {
                        Some(0) => "lower CW beacon".into(),
                        Some(1) => "PSK beacon".into(),
                        Some(_) => "upper CW beacon".into(),
                        None if s.width < 200.0 => "carrier".into(),
                        None => click_tune(s.rf + 0.5 * s.width, s.width).1.to_string(),
                    };
                    vec![
                        mhz(s.rf),
                        format!("{:.0}", s.width),
                        format!("{:.1}", s.level_db),
                        format!("{:.1}", s.snr_db),
                        what,
                        segment_at(s.rf).map_or("", |g| g.name).into(),
                        plan_problem(s.rf, s.width),
                    ]
                })
                .collect(),
        });
        if self.wb_ok {
            out.tables.push(TableOut {
                key: "datv".into(),
                title: "DATV carriers".into(),
                columns: [
                    "MHz",
                    "IF MHz",
                    "-3 dB kHz",
                    "ksym/s",
                    "Es/N0 dB",
                    "quality",
                    "note",
                ]
                .map(String::from)
                .to_vec(),
                rows: self
                    .datv
                    .iter()
                    .map(|d| {
                        vec![
                            format!("{:.3}", d.rf / 1e6),
                            format!("{:.3}", d.iff / 1e6),
                            format!("{:.0}", d.bw3 / 1e3),
                            format!("{:.0}", d.sym / 1e3),
                            format!("{:.1}", d.snr_db),
                            datv_quality(d.snr_db as f64, false, false).into(),
                            if d.beacon {
                                "DATV beacon".into()
                            } else if d.looks_dvbs {
                                "DVB-S/S2".into()
                            } else {
                                String::new()
                            },
                        ]
                    })
                    .collect(),
            });
        }
    }

    /// One plain sentence on how reception is doing.
    pub fn plain_status(&self) -> String {
        if self.state == 0 {
            return "The narrowband transponder is outside the radio's band: tune to the whole downlink or the narrowband centre."
                .into();
        }
        if self.state == 1 && self.set.seed != 0.0 && !self.corr_valid {
            return format!(
                "Looking for the beacons. Meanwhile the {:.1} kHz LNB error remembered from last time is applied.",
                self.set.seed.abs() / 1e3
            );
        }
        if self.state == 1 {
            return "Looking for the two CW beacons. Check the dish points at QO-100 and the LO setting matches your LNB.".into();
        }
        let k = self.lnb_err.abs() / 1e3;
        let dir = if self.lnb_err < 0.0 { "low" } else { "high" };
        let held = if self.state == 3 {
            " Beacons lost for now: using the last correction."
        } else {
            ""
        };
        if !self.set.auto_corr {
            format!("Beacons found. The LNB is {k:.1} kHz {dir}; correction is off.{held}")
        } else if k < 0.05 {
            format!("Locked on the beacons. Your LNB is spot on.{held}")
        } else {
            format!(
                "Locked on the beacons. Your LNB runs {k:.1} kHz {dir}; every frequency is corrected for it.{held}"
            )
        }
    }
}

/// Runs of bins 6 dB over the floor (gaps under 600 Hz bridged): one signal each, its top found by a parabola.
fn find_signals(nb: &[f32], f0: f64, bin: f64, floor: f32) -> Vec<Signal> {
    let n = nb.len();
    let thr = floor + 6.0;
    let gap = ((600.0 / bin) as usize).max(1);
    let mut out = Vec::new();
    let mut k = 0;
    while k < n && out.len() < 40 {
        if nb[k] < thr {
            k += 1;
            continue;
        }
        let (a, mut b, mut quiet) = (k, k, 0);
        for j in k + 1..n {
            if nb[j] >= thr {
                b = j;
                quiet = 0;
            } else {
                quiet += 1;
                if quiet > gap {
                    break;
                }
            }
        }
        let mut top = a;
        for j in a..=b {
            if nb[j] > nb[top] {
                top = j;
            }
        }
        let mut d = 0.0;
        if top > 0 && top < n - 1 {
            let (l, m, r) = (nb[top - 1] as f64, nb[top] as f64, nb[top + 1] as f64);
            let den = l - 2.0 * m + r;
            if den < 0.0 {
                d = (0.5 * (l - r) / den).clamp(-0.5, 0.5);
            }
        }
        let level = nb[top];
        let (mut wa, mut wb) = (top, top);
        while wa > a && nb[wa - 1] >= level - 6.0 {
            wa -= 1;
        }
        while wb < b && nb[wb + 1] >= level - 6.0 {
            wb += 1;
        }
        let rf = f0 + (top as f64 + d) * bin;
        let nom = [LOW_BEACON_HZ, PSK_BEACON_HZ, HIGH_BEACON_HZ];
        out.push(Signal {
            rf,
            width: (wb - wa + 1) as f64 * bin,
            level_db: level,
            snr_db: level - floor,
            beacon: (0..3).find(|&i| (rf - nom[i]).abs() < 1000.0),
        });
        k = b + 1;
    }
    out
}

/// Wide carriers of the whole-band spectrum (bin k at f0 + k * bin): smoothed runs 4 dB over the median floor; each one's plateau,
/// -3 dB width (taken as the symbol rate: a root-raised-cosine carrier is that wide at -3 dB), Es/N0 (the plateau over the floor)
/// and whether its top is flat (DVB-S / S2). (The C++ used specx::detect; this is a smaller measure of the same things.)
fn find_datv(wb: &[f32], f0: f64, bin: f64) -> Vec<Datv> {
    let n = wb.len();
    if n < 64 {
        return Vec::new();
    }
    let h = 3usize;
    let sm: Vec<f32> = (0..n)
        .map(|k| {
            let (a, b) = (k.saturating_sub(h), (k + h).min(n - 1));
            wb[a..=b].iter().sum::<f32>() / (b - a + 1) as f32
        })
        .collect();
    let mut s = sm.clone();
    let floor = *s.select_nth_unstable_by(n / 2, f32::total_cmp).1;
    let thr = floor + 4.0;
    let mut out = Vec::new();
    let mut k = 0;
    while k < n {
        if sm[k] < thr {
            k += 1;
            continue;
        }
        let a = k;
        while k < n && sm[k] >= thr {
            k += 1;
        }
        let b = k - 1;
        if b - a < 4 {
            continue;
        }
        let mut v: Vec<f32> = sm[a..=b].to_vec();
        v.sort_by(|x, y| y.total_cmp(x));
        let plateau = v[v.len() / 4];
        let lvl = plateau - 3.0;
        let mut lo = a;
        while lo <= b && sm[lo] < lvl {
            lo += 1;
        }
        let mut hi = b;
        while hi > lo && sm[hi] < lvl {
            hi -= 1;
        }
        // the -3 dB edges by linear interpolation
        let edge = |i: usize, j: usize| -> f64 {
            let (y0, y1) = (sm[i] as f64, sm[j] as f64);
            if (y1 - y0).abs() < 1e-6 {
                0.0
            } else {
                ((lvl as f64 - y0) / (y1 - y0)).clamp(0.0, 1.0)
            }
        };
        let flo = if lo > 0 {
            lo as f64 - 1.0 + edge(lo - 1, lo)
        } else {
            lo as f64
        };
        let fhi = if hi + 1 < n {
            hi as f64 + edge(hi, hi + 1)
        } else {
            hi as f64
        };
        let bw3 = (fhi - flo) * bin;
        let inner = &wb[lo + (hi - lo) / 5..=hi - (hi - lo) / 5];
        let mean = inner.iter().sum::<f32>() / inner.len() as f32;
        let sd = (inner.iter().map(|x| (x - mean) * (x - mean)).sum::<f32>() / inner.len() as f32)
            .sqrt();
        let lin = 10f32.powf((plateau - floor) / 10.0) - 1.0;
        out.push(Datv {
            rf: f0 + 0.5 * (flo + fhi) * bin,
            iff: 0.0,
            bw3,
            sym: bw3,
            snr_db: 10.0 * lin.max(1e-3).log10(),
            looks_dvbs: (hi - lo) >= 8 && sd < 1.5,
            beacon: false,
        });
    }
    out
}

impl Receiver for Qo100Receiver {
    fn mode(&self) -> ModeId {
        ModeId(ID)
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut audio = Vec::new();
        let mut at = 0;
        while at < iq.len() {
            // chunks end at the publication points: the same results for any block size
            let left = self.next_pub.saturating_sub(self.in_samples).max(1) as usize;
            let c = (iq.len() - at).min(8192).min(left);
            self.chunk(&iq[at..at + c], &mut audio);
            at += c;
            let now = self.t_sec();
            if now >= self.next_tab {
                self.next_tab = now + 1.0;
                self.tables(out);
            }
        }
        out.decodes.append(&mut self.events);
        if self.set.listen && !audio.is_empty() {
            out.audio = Some(AudioBlock {
                rate: AUDIO_RATE as u32,
                channels: 1,
                samples: audio,
            });
        }
    }

    fn status(&self) -> RxStatus {
        let st = [
            "narrowband transponder not in the band",
            "searching for the beacons",
            "locked",
            "beacons lost, correction held",
        ][self.state.min(3) as usize];
        let text = if self.corr_valid {
            format!(
                "QO-100 {st}: LNB {:+.3} kHz ({:+.2} ppm){}, {} signals, {} DATV, {:.1} dBFS",
                self.lnb_err / 1e3,
                self.lnb_err / self.lo * 1e6,
                self.drift
                    .map_or(String::new(), |d| format!(", drift {d:.0} Hz/min")),
                self.signals.len(),
                self.datv.len(),
                self.power_db
            )
        } else {
            format!(
                "QO-100 {st}: IF {:.3} MHz, LO {:.0} MHz, {} DATV, {:.1} dBFS",
                self.centre_if / 1e6,
                self.lo / 1e6,
                self.datv.len(),
                self.power_db
            )
        };
        RxStatus {
            locked: self.state == 2,
            level_db: self.power_db as f32,
            snr_db: self.beacons[0]
                .found
                .then_some(self.beacons[0].snr_db as f32),
            text,
            decodes: self.meas,
        }
    }

    fn reset(&mut self) {
        self.restart();
    }

    fn params(&self) -> Vec<Param> {
        let lo = LO_PRESETS
            .iter()
            .find(|p| p.1 == self.set.lo)
            .map_or("9750", |p| p.0);
        vec![
            Param::choice("lo", "LNB oscillator (MHz)", lo, &LO_PRESETS.map(|p| p.0)),
            Param::int(
                "search_khz",
                "Beacon search (kHz)",
                (self.set.search / 1e3) as i64,
                5,
                2000,
            ),
            Param::bool("correction", "Correct the LNB error", self.set.auto_corr),
            Param::float(
                "seed_error_hz",
                "Remembered LNB error (Hz)",
                self.set.seed,
                -2e6,
                2e6,
            ),
            Param::choice(
                "detail",
                "Narrowband detail",
                &self.set.detail.to_string(),
                &["1", "2", "4"],
            ),
            Param::bool("listen", "Listen (USB)", self.set.listen),
            Param::float(
                "dial_mhz",
                "USB dial (MHz)",
                self.set.dial / 1e6,
                10489.4,
                10490.1,
            ),
            Param::bool("squelch", "Squelch", self.set.squelch),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Format(format!("\"{value}\": not valid for {key}"));
        let num = || {
            value
                .trim()
                .parse::<f64>()
                .ok()
                .filter(|v| v.is_finite())
                .ok_or_else(bad)
        };
        let flag = || match value.trim() {
            "true" | "1" | "on" => Ok(true),
            "false" | "0" | "off" => Ok(false),
            _ => Err(bad()),
        };
        match key {
            "lo" => {
                let lo = LO_PRESETS
                    .iter()
                    .find(|p| p.0 == value.trim())
                    .ok_or_else(bad)?
                    .1;
                if lo != self.set.lo {
                    self.set.lo = lo;
                    self.restart();
                }
            }
            "search_khz" => self.set.search = (num()? * 1e3).clamp(5e3, 2e6),
            "correction" => self.set.auto_corr = flag()?,
            "seed_error_hz" => self.set.seed = num()?.clamp(-2e6, 2e6),
            "detail" => {
                let d = match value.trim() {
                    "1" => 1,
                    "2" => 2,
                    "4" => 4,
                    _ => return Err(bad()),
                };
                if d != self.set.detail {
                    self.set.detail = d;
                    self.restart();
                }
            }
            "listen" => self.set.listen = flag()?,
            "dial_mhz" => {
                let v = num()?;
                if !(10489.0..=10490.5).contains(&v) {
                    return Err(bad());
                }
                self.set.dial = v * 1e6;
            }
            "squelch" => self.set.squelch = flag()?,
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        let f = if f.is_finite() && f > 0.0 { f } else { 0.0 };
        if f != self.set.centre_if {
            self.set.centre_if = f;
            self.restart();
        }
    }
}

// ------------------------------------------------------------------ test signal

/// The LNB error the test signal starts with (actual LO - nominal) and its drift.
pub const SYNTH_ERR_HZ: f64 = 27000.0;
pub const SYNTH_DRIFT_HZ_PER_MIN: f64 = 120.0;
pub const TEST_CARRIER_HZ: f64 = 10489.650e6;
pub const SSB_DIALS_HZ: [f64; 4] = [10489.540e6, 10489.600e6, 10489.820e6, 10489.905e6];
pub const DATV2_HZ: f64 = 10494.750e6;
pub const DATV2_SYM: f64 = 333e3;

#[derive(Clone, Debug)]
pub struct Qo100GenCfg {
    /// Added to SYNTH_ERR_HZ.
    pub err_offset_hz: f64,
    pub drift_hz_per_min: f64,
    /// The radio's centre (RF); 0: the default for the rate.
    pub centre_rf: f64,
    pub lo: f64,
    /// Noise only.
    pub quiet: bool,
    pub jitter_hz: f64,
    pub step_hz: f64,
    pub step_at: f64,
    pub drop_at: f64,
    pub drop_sec: f64,
    pub sweep_hz_per_sec: f64,
    pub sweep_start_hz: f64,
}

impl Default for Qo100GenCfg {
    fn default() -> Self {
        Qo100GenCfg {
            err_offset_hz: 0.0,
            drift_hz_per_min: SYNTH_DRIFT_HZ_PER_MIN,
            centre_rf: 0.0,
            lo: 9750e6,
            quiet: false,
            jitter_hz: 0.0,
            step_hz: 0.0,
            step_at: 0.0,
            drop_at: 0.0,
            drop_sec: 0.0,
            sweep_hz_per_sec: 0.0,
            sweep_start_hz: -1500.0,
        }
    }
}

impl Qo100GenCfg {
    /// The LNB error of the test signal at time t.
    pub fn err_hz(&self, t: f64) -> f64 {
        let mut e = SYNTH_ERR_HZ + self.err_offset_hz + self.drift_hz_per_min * t / 60.0;
        e +=
            self.jitter_hz * ((2.0 * PI * 0.7 * t).sin() + 0.6 * (2.0 * PI * 0.23 * t + 1.0).sin());
        if self.step_hz != 0.0 && t >= self.step_at {
            e += self.step_hz;
        }
        e
    }

    pub fn centre(&self, fs: f64) -> f64 {
        if self.centre_rf > 0.0 {
            self.centre_rf
        } else if fs >= 9e6 {
            WHOLE_CENTRE_HZ
        } else {
            NARROW_CENTRE_HZ
        }
    }
}

const GL: usize = 65536;
const GG: usize = 8192;
const GSUB: usize = 1024;

/// What a Ku LNB hands the radio: the CW and PSK beacons, a test carrier, four SSB stations of three tones, the DATV beacon and a
/// 333 ksym/s carrier as flat-topped noise, white noise.
pub struct Qo100Gen {
    c: Qo100GenCfg,
    fs: f64,
    rc: f64,
    inv: bool,
    sigma: f64,
    ifft: Arc<dyn Fft<f32>>,
    gain: Vec<f32>,
    blk: Vec<Complex32>,
    gtab: Vec<f32>,
    pos: usize,
    sub: usize,
    n: u64,
    s: u64,
    rf: Vec<f64>,
    base: Vec<f32>,
    kind: Vec<i32>,
    rot: Vec<Complex32>,
    step: Vec<Complex32>,
    am: Vec<f32>,
    psk_idx: Option<usize>,
    psk_amp: f32,
    psk_gain: f32,
    psk_prev: f32,
    psk_cur: f32,
    psk_sym: u64,
    lfsr: u64,
    sweep_idx: Option<usize>,
}

impl Qo100Gen {
    pub fn new(fs: f64, c: Qo100GenCfg) -> Self {
        let rc = c.centre(fs);
        let inv = inverted_lo(c.lo);
        let mut g = Qo100Gen {
            fs,
            rc,
            inv,
            sigma: 0.05 * (fs / 10e6).min(1.0).sqrt(),
            ifft: FftPlanner::new().plan_fft_inverse(GL),
            gain: vec![1.0; GL],
            blk: vec![Complex32::default(); GL],
            gtab: Vec::with_capacity(GG),
            pos: GL,
            sub: 0,
            n: 0,
            s: 0x9E37_79B9_7F4A_7C15,
            rf: Vec::new(),
            base: Vec::new(),
            kind: Vec::new(),
            rot: Vec::new(),
            step: Vec::new(),
            am: Vec::new(),
            psk_idx: None,
            psk_amp: 0.0,
            psk_gain: 1.0,
            psk_prev: 1.0,
            psk_cur: 1.0,
            psk_sym: u64::MAX,
            lfsr: 12345,
            sweep_idx: None,
            c,
        };
        for _ in 0..GG {
            let v = g.gauss() as f32;
            g.gtab.push(v);
        }
        if !g.c.quiet {
            let e0 = g.c.err_hz(0.0);
            let dv = [
                (DATV_BEACON_HZ, DATV_BEACON_SYM, 10.0),
                (DATV2_HZ, DATV2_SYM, 6.0),
            ];
            for k in 0..GL {
                let kk = if k < GL / 2 {
                    k as f64
                } else {
                    k as f64 - GL as f64
                };
                let f = kk * fs / GL as f64;
                let mut g2 = 1.0;
                for &(rf, sym, psd) in &dv {
                    let u = (f - (rf - e0 - rc)).abs();
                    let a = 0.25;
                    let (f1, f2) = (sym * (1.0 - a) / 2.0, sym * (1.0 + a) / 2.0);
                    if u <= f1 {
                        g2 += psd;
                    } else if u < f2 {
                        g2 += psd * 0.5 * (1.0 + (PI * (u - f1) / (a * sym)).cos());
                    }
                }
                g.gain[k] = (g2 as f32).sqrt();
            }
            g.add(LOW_BEACON_HZ, 0.006, 0);
            g.add(HIGH_BEACON_HZ, 0.006, 0);
            g.add(PSK_BEACON_HZ, 0.005, 1);
            g.add(TEST_CARRIER_HZ, 0.004, 0);
            if g.c.sweep_hz_per_sec != 0.0 {
                g.sweep_idx = Some(g.rf.len());
                let f = LOW_BEACON_HZ + g.c.sweep_start_hz;
                g.add(f, 0.02, 0);
            }
            const AUD: [f64; 3] = [450.0, 1100.0, 2100.0];
            for s in 0..4 {
                for &a in &AUD {
                    g.add(SSB_DIALS_HZ[s] + a + 37.0 * s as f64, 0.0022, 2 + s as i32);
                }
            }
        }
        g
    }

    fn add(&mut self, rf: f64, amp: f32, kind: i32) {
        if kind == 1 {
            self.psk_idx = Some(self.rf.len());
            self.psk_amp = amp;
        }
        self.rf.push(rf);
        self.base.push(amp);
        self.kind.push(kind);
        let ph = 2.0 * PI * ((self.rf.len()) as f64 * 0.618034);
        self.rot
            .push(Complex32::new(ph.cos() as f32, ph.sin() as f32));
        self.step.push(Complex32::new(1.0, 0.0));
        self.am.push(amp);
    }

    fn uni(&mut self) -> f64 {
        self.s ^= self.s << 13;
        self.s ^= self.s >> 7;
        self.s ^= self.s << 17;
        (self.s >> 11) as f64 * (1.0 / 9007199254740992.0)
    }

    fn gauss(&mut self) -> f64 {
        let mut u = self.uni();
        while u <= 1e-300 {
            u = self.uni();
        }
        (-2.0 * u.ln()).sqrt() * (2.0 * PI * self.uni()).cos()
    }

    fn sub_block(&mut self) {
        let t = (self.n as f64 + GSUB as f64 / 2.0) / self.fs;
        let e = self.c.err_hz(t);
        let drop =
            self.c.drop_sec > 0.0 && t >= self.c.drop_at && t < self.c.drop_at + self.c.drop_sec;
        self.psk_gain = if drop { 0.0 } else { 1.0 };
        if let Some(i) = self.sweep_idx {
            self.rf[i] = LOW_BEACON_HZ + self.c.sweep_start_hz + self.c.sweep_hz_per_sec * t;
        }
        for k in 0..self.rf.len() {
            let w = 2.0 * PI * (self.rf[k] - e - self.rc) / self.fs;
            self.step[k] = Complex32::new(w.cos() as f32, w.sin() as f32);
            let m = self.rot[k].norm();
            if m > 0.0 {
                self.rot[k] /= m;
            }
            if k < 2 {
                self.am[k] = if drop { 0.0 } else { self.base[k] };
            }
            if self.kind[k] >= 2 {
                let s = (self.kind[k] - 2) as f64;
                let v = (2.0 * PI * (2.3 + 0.4 * s) * t + 1.7 * s + 0.9 * (k % 3) as f64).sin();
                self.am[k] = self.base[k] * (0.25 + 0.75 * v.max(0.0)) as f32;
            }
        }
    }

    fn next_block(&mut self) {
        let sc = (self.sigma / (2.0 * GL as f64).sqrt()) as f32;
        for k in 0..GL {
            self.s ^= self.s << 13;
            self.s ^= self.s >> 7;
            self.s ^= self.s << 17;
            let g = self.gain[k] * sc;
            self.blk[k] = Complex32::new(
                g * self.gtab[(self.s as usize) & (GG - 1)],
                g * self.gtab[((self.s >> 20) as usize) & (GG - 1)],
            );
        }
        self.ifft.process(&mut self.blk);
        self.pos = 0;
    }
}

impl Generator for Qo100Gen {
    fn mode(&self) -> ModeId {
        ModeId(ID)
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            if self.pos >= GL {
                self.next_block();
            }
            if self.sub == 0 {
                self.sub_block();
            }
            let mut acc = self.blk[self.pos];
            self.pos += 1;
            if let Some(pi) = self.psk_idx {
                // the BPSK beacon: the sign turns over (linearly in the first quarter of a symbol)
                let ph = self.n as f64 * 400.0 / self.fs;
                let sym = ph as u64;
                if sym != self.psk_sym {
                    self.psk_sym = sym;
                    self.psk_prev = self.psk_cur;
                    self.lfsr = self
                        .lfsr
                        .wrapping_mul(6364136223846793005)
                        .wrapping_add(1442695040888963407);
                    self.psk_cur = if self.lfsr >> 63 != 0 { 1.0 } else { -1.0 };
                }
                let u = ph - sym as f64;
                self.am[pi] = self.psk_gain
                    * self.psk_amp
                    * if u < 0.25 {
                        self.psk_prev + (self.psk_cur - self.psk_prev) * (u * 4.0) as f32
                    } else {
                        self.psk_cur
                    };
            }
            for k in 0..self.rot.len() {
                acc += self.rot[k] * self.am[k];
                self.rot[k] *= self.step[k];
            }
            *o = if self.inv { acc.conj() } else { acc };
            self.n += 1;
            self.sub += 1;
            if self.sub >= GSUB {
                self.sub = 0;
            }
        }
    }
}
