// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn inverted_lo(lo: f64) -> bool {
    lo > DOWN_LO_HZ
}

pub fn if_of(rf: f64, lo: f64) -> f64 {
    if inverted_lo(lo) { lo - rf } else { rf - lo }
}

pub fn rf_of(iff: f64, lo: f64) -> f64 {
    if inverted_lo(lo) { lo - iff } else { iff + lo }
}

pub(super) const fn seg(
    lo: f64,
    hi: f64,
    usage: PlanUse,
    name: &'static str,
    max_bw: f64,
) -> PlanSegment {
    PlanSegment {
        lo,
        hi,
        usage,
        name,
        max_bw,
    }
}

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

impl Decimator {
    pub(super) fn new(in_rate: f64, pass: f64, min_out: f64) -> Self {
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

    pub(super) fn factor(&self) -> usize {
        1 << self.st.len()
    }

    pub(super) fn reset(&mut self) {
        self.st.iter_mut().for_each(|s| s.reset());
    }

    /// Appends.
    pub(super) fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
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

impl Spec {
    pub(super) fn new(n: usize) -> Self {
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
    pub(super) fn power(&mut self, x: &[Complex32], acc: &mut Vec<f64>) {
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

pub(super) fn pow2_at_least(v: f64, lo: usize, hi: usize) -> usize {
    let mut k = lo;
    while (k as f64) < v && k < hi {
        k <<= 1;
    }
    k
}

pub(super) fn median(v: &[f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut v = v.to_vec();
    let m = v.len() / 2;
    *v.select_nth_unstable_by(m, f64::total_cmp).1
}

/// The offset (bins, -0.5 .. 0.5) of the top of a parabola through three log powers.
pub(super) fn parabola(a: f64, b: f64, c: f64) -> f64 {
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

    pub(super) fn miss(&mut self) {
        self.miss_run += 1;
    }

    pub(super) fn accept(&mut self, t: f64, z: f64) -> bool {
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
