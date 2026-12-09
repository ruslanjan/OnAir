// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Gain helpers (port of `core/src/source/gain.cpp` and `optimise.cpp`):
//! the split of a total gain over the HackRF stages, the ADC level verdict,
//! the automatic gain control that keeps the ADC level in a healthy window,
//! the gain sweep that keeps the setting with the best SNR, and the signal
//! optimiser that tries one knob at a time.
//!
//! [`SoftAgc`] joins them for a driver: it measures the samples that `read`
//! gives and says when to change the gain of a radio without an AGC of its own.

use onair_core::Complex32;

/// The three HackRF gain stages (generic radios: one gain in `vga`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GainSetting {
    /// 0..40 dB in 8 dB steps.
    pub lna: i32,
    /// 0..62 dB in 2 dB steps.
    pub vga: i32,
    /// The +14 dB RF amplifier.
    pub amp: bool,
}

impl Default for GainSetting {
    fn default() -> Self {
        GainSetting {
            lna: 16,
            vga: 20,
            amp: false,
        }
    }
}

impl GainSetting {
    pub fn total(&self) -> i32 {
        self.lna + self.vga + if self.amp { 14 } else { 0 }
    }
}

/// A sensible split of a total gain: the amp only for high totals, the LNA before the VGA.
pub fn gain_for_total(total: i32) -> GainSetting {
    let total = total.clamp(0, 40 + 62 + 14);
    let amp = total >= 62;
    let r = total - if amp { 14 } else { 0 };
    let lna = ((f64::from(r - 20) / 8.0).round() as i32 * 8).clamp(0, 40);
    let vga = (r - lna).clamp(0, 62) & !1;
    GainSetting { lna, vga, amp }
}

/// A radio with one overall gain: it travels in `vga`, limited to `max_db`.
pub fn generic_gain(total: i32, max_db: i32) -> GainSetting {
    GainSetting {
        lna: 0,
        vga: total.clamp(0, max_db.max(0)),
        amp: false,
    }
}

/// ADC level statistics of a block of samples.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SignalStats {
    /// Largest |I| or |Q|, full scale 1.
    pub peak: f32,
    pub rms_dbfs: f32,
    /// Part of the samples within 1/128 of full scale.
    pub clip_fraction: f32,
}

impl Default for SignalStats {
    fn default() -> Self {
        SignalStats {
            peak: 0.0,
            rms_dbfs: -120.0,
            clip_fraction: 0.0,
        }
    }
}

/// Measures `x` (full scale 1.0). NaN samples count as zero.
pub fn measure(x: &[Complex32]) -> SignalStats {
    if x.is_empty() {
        return SignalStats::default();
    }
    let mut p = 0f64;
    let mut peak = 0f32;
    let mut clip = 0usize;
    let lim = 1.0 - 1.0 / 128.0;
    for s in x {
        let i = if s.re.is_finite() { s.re.abs() } else { 0.0 };
        let q = if s.im.is_finite() { s.im.abs() } else { 0.0 };
        p += f64::from(i * i + q * q);
        let m = i.max(q);
        peak = peak.max(m);
        if m >= lim {
            clip += 1;
        }
    }
    let mean = p / x.len() as f64;
    SignalStats {
        peak,
        rms_dbfs: (10.0 * mean.max(1e-12).log10()) as f32,
        clip_fraction: clip as f32 / x.len() as f32,
    }
}

/// The verdict on the ADC level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AdcStatus {
    NoSignal,
    Low,
    Good,
    High,
    Overload,
}

impl AdcStatus {
    pub fn name(self) -> &'static str {
        match self {
            AdcStatus::NoSignal => "no signal",
            AdcStatus::Low => "low",
            AdcStatus::Good => "good",
            AdcStatus::High => "high",
            AdcStatus::Overload => "OVERLOAD",
        }
    }

    /// One line of advice.
    pub fn advice(self) -> &'static str {
        match self {
            AdcStatus::NoSignal => {
                "ADC sees almost nothing: check the antenna, the frequency and the gains."
            }
            AdcStatus::Low => "ADC level is low (quantisation noise): raise the gain.",
            AdcStatus::Good => "ADC level is good.",
            AdcStatus::High => "ADC level is high: close to clipping, consider lowering the gain.",
            AdcStatus::Overload => {
                "ADC is clipping (overload): reduce the gain, the decoder sees distorted samples."
            }
        }
    }
}

/// The converter of a radio: its bits set what counts as "low".
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Adc {
    /// 8 (HackRF, RTL-SDR) .. 16.
    pub bits: i32,
    /// The radio's level does not follow its gain (Airspy HF+): never "low".
    pub compensated: bool,
}

impl Default for Adc {
    fn default() -> Self {
        Adc {
            bits: 8,
            compensated: false,
        }
    }
}

impl Adc {
    /// The "too low" level in dBFS: -22 at 8 bits, 6 dB lower per bit, at most -46.
    pub fn low_dbfs(&self) -> f64 {
        (-22.0 - 6.0 * f64::from(self.bits.clamp(8, 16) - 8)).max(-46.0)
    }

    pub fn classify(&self, rms: f64, peak: f64, clip: f64) -> AdcStatus {
        if clip > 0.002 || peak >= 0.99 {
            return AdcStatus::Overload;
        }
        if self.compensated {
            if rms < -120.0 {
                return AdcStatus::NoSignal;
            }
            return if rms > -11.0 {
                AdcStatus::High
            } else {
                AdcStatus::Good
            };
        }
        if rms < -50.0 {
            AdcStatus::NoSignal
        } else if rms < self.low_dbfs() {
            AdcStatus::Low
        } else if rms > -11.0 {
            AdcStatus::High
        } else {
            AdcStatus::Good
        }
    }
}

/// Settings of [`AutoGain`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AutoGainConfig {
    pub target_dbfs: f64,
    pub low_dbfs: f64,
    pub high_dbfs: f64,
    /// Wait after each change before judging again (s).
    pub settle_sec: f64,
    pub max_step_db: f64,
    /// > 0: one overall gain of 0..generic_max_db instead of the HackRF stages.
    pub generic_max_db: i32,
    pub adc: Adc,
}

impl Default for AutoGainConfig {
    fn default() -> Self {
        AutoGainConfig {
            target_dbfs: -16.0,
            low_dbfs: -22.0,
            high_dbfs: -11.0,
            settle_sec: 1.2,
            max_step_db: 8.0,
            generic_max_db: 0,
            adc: Adc::default(),
        }
    }
}

/// Keeps the ADC level in a healthy window (about -16 dBFS rms, no clipping).
#[derive(Debug, Clone)]
pub struct AutoGain {
    pub cfg: AutoGainConfig,
    rms: f64,
    peak: f64,
    clip: f64,
    last: f64,
    changed_at: f64,
    init: bool,
}

impl AutoGain {
    pub fn new(cfg: AutoGainConfig) -> AutoGain {
        AutoGain {
            cfg,
            rms: -120.0,
            peak: 0.0,
            clip: 0.0,
            last: -1.0,
            changed_at: -1e9,
            init: false,
        }
    }

    pub fn reset(&mut self) {
        self.init = false;
        self.changed_at = -1e9;
        self.last = -1.0;
    }

    pub fn status(&self) -> AdcStatus {
        self.cfg.adc.classify(self.rms, self.peak, self.clip)
    }

    pub fn rms_dbfs(&self) -> f64 {
        self.rms
    }

    /// Feeds the newest statistics at time `now` (s); true when `g` changed
    /// and must go to the radio.
    pub fn update(&mut self, now: f64, st: &SignalStats, g: &mut GainSetting) -> bool {
        let c = self.cfg;
        let deep = c.adc.bits > 8;
        let low = if deep { c.adc.low_dbfs() } else { c.low_dbfs };
        let target = if deep {
            (low + 6.0).max(-28.0)
        } else {
            c.target_dbfs
        };
        let (rms, peak, clip) = (
            f64::from(st.rms_dbfs),
            f64::from(st.peak),
            f64::from(st.clip_fraction),
        );
        if !self.init {
            self.rms = rms;
            self.peak = peak;
            self.clip = clip;
            self.init = true;
            self.last = now;
        }
        let dt = (now - self.last).max(0.0);
        self.last = now;
        let k = 1.0 - (-dt / 0.35).exp();
        self.rms += k * (rms - self.rms);
        self.peak = if peak > self.peak {
            peak
        } else {
            self.peak + k * (peak - self.peak)
        };
        self.clip = if clip > self.clip {
            clip
        } else {
            self.clip + k * (clip - self.clip)
        };
        if now - self.changed_at < c.settle_sec {
            return false;
        }
        let generic_low = if c.generic_max_db > 0 {
            c.generic_max_db * 6 / 10
        } else {
            62
        };
        let delta = if self.clip > 0.002 || self.peak >= 0.99 {
            -6.0
        } else if self.rms > c.high_dbfs {
            (-c.max_step_db).max(target - self.rms)
        } else if self.rms < low
            && self.peak < 0.85
            && (self.rms > -70.0 || g.total() < generic_low)
        {
            c.max_step_db.min((target - self.rms).max(4.0))
        } else {
            0.0
        };
        if delta.abs() < 1.0 {
            return false;
        }
        let tot = g.total();
        let dir = if delta > 0.0 { 2 } else { -2 };
        let mut step = (delta / 2.0).round() as i32 * 2;
        if step == 0 {
            step = dir;
        }
        for _ in 0..6 {
            let n = if c.generic_max_db > 0 {
                generic_gain(tot + step, c.generic_max_db)
            } else {
                gain_for_total(tot + step)
            };
            if n != *g
                && (if delta > 0.0 {
                    n.total() > tot
                } else {
                    n.total() < tot
                })
            {
                *g = n;
                self.changed_at = now;
                self.init = false;
                return true;
            }
            step += dir;
        }
        false
    }
}

/// One measurement for [`GainSweep`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SweepSample {
    pub snr_db: f64,
    pub locked: bool,
    pub clip: f32,
    pub rms: f32,
    pub peak: f32,
}

/// One tried setting of a sweep and what it gave.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepEntry {
    pub g: GainSetting,
    /// RF state (-1: none).
    pub rf: i32,
    pub snr_db: f64,
    pub rms: f32,
    pub clip: f32,
    pub n: i32,
    pub done: bool,
    pub overload: bool,
}

impl SweepEntry {
    fn new(g: GainSetting, rf: i32) -> SweepEntry {
        SweepEntry {
            g,
            rf,
            snr_db: -100.0,
            rms: -120.0,
            clip: 0.0,
            n: 0,
            done: false,
            overload: false,
        }
    }
}

/// Tries a set of gain settings and keeps the one with the best SNR (without
/// a lock: the ADC level nearest -16 dBFS).
#[derive(Debug, Clone, Default)]
pub struct GainSweep {
    e: Vec<SweepEntry>,
    idx: i32,
    t0: f64,
    active: bool,
    best: GainSetting,
    best_rf: i32,
    snr_sum: f64,
    rms_sum: f64,
    clip_max: f64,
    n_snr: i32,
    n_all: i32,
    pub adc: Adc,
}

impl GainSweep {
    /// `generic_max_db` > 0: one overall gain; `rf_max` > 0: RF states too;
    /// `amp_mode`: 0 the sweep may switch the amp, 1 off, 2 on.
    pub fn start(&mut self, now: f64, generic_max_db: i32, rf_max: i32, amp_mode: i32) {
        self.e.clear();
        self.best_rf = -1;
        if generic_max_db > 0 && rf_max > 0 {
            let step = ((rf_max + 2) / 3).max(1);
            let mut rf = 0;
            while rf <= rf_max {
                for pct in [40, 60, 80] {
                    self.e.push(SweepEntry::new(
                        generic_gain(generic_max_db * pct / 100, generic_max_db),
                        rf,
                    ));
                }
                rf += step;
            }
        } else if generic_max_db > 0 {
            for pct in [20, 32, 44, 56, 68, 80] {
                self.e.push(SweepEntry::new(
                    generic_gain(generic_max_db * pct / 100, generic_max_db),
                    -1,
                ));
            }
        } else {
            for lna in [24, 32, 40] {
                for vga in [12, 20, 28] {
                    self.e.push(SweepEntry::new(
                        GainSetting {
                            lna,
                            vga,
                            amp: true,
                        },
                        -1,
                    ));
                }
            }
            for lna in [32, 40] {
                for vga in [20, 32] {
                    self.e.push(SweepEntry::new(
                        GainSetting {
                            lna,
                            vga,
                            amp: false,
                        },
                        -1,
                    ));
                }
            }
        }
        if amp_mode != 0 && generic_max_db <= 0 {
            let keep = amp_mode == 2;
            for e in &mut self.e {
                if e.g.amp == keep {
                    continue;
                }
                e.g.vga = (e.g.vga + if keep { -14 } else { 14 }).clamp(0, 62);
                e.g.amp = keep;
            }
        }
        self.idx = -1;
        self.active = true;
        self.t0 = now;
        self.best = GainSetting::default();
    }

    pub fn active(&self) -> bool {
        self.active
    }

    pub fn entries(&self) -> &[SweepEntry] {
        &self.e
    }

    pub fn best(&self) -> GainSetting {
        self.best
    }

    /// The RF state to apply (-1: none).
    pub fn rf(&self) -> i32 {
        if self.active && self.idx >= 0 && (self.idx as usize) < self.e.len() {
            self.e[self.idx as usize].rf
        } else {
            self.best_rf
        }
    }

    fn finish(&mut self, g: &mut GainSetting) {
        let mut bi = None;
        let mut bs = -1e9;
        for (i, x) in self.e.iter().enumerate() {
            if !x.done || x.clip > 0.001 || x.overload {
                continue;
            }
            let s = if x.n > 0 {
                x.snr_db
            } else {
                -50.0 - (f64::from(x.rms) + 16.0).abs()
            };
            if s > bs {
                bs = s;
                bi = Some(i);
            }
        }
        if let Some(i) = bi {
            self.best = self.e[i].g;
            self.best_rf = self.e[i].rf;
            *g = self.best;
        }
        self.active = false;
    }

    fn reset_sums(&mut self, now: f64) {
        self.t0 = now;
        self.snr_sum = 0.0;
        self.rms_sum = 0.0;
        self.clip_max = 0.0;
        self.n_snr = 0;
        self.n_all = 0;
    }

    /// True when `g` changed (apply it). At the end `g` is the winner.
    pub fn update(&mut self, now: f64, s: &SweepSample, g: &mut GainSetting) -> bool {
        if !self.active || self.e.is_empty() {
            self.active = false;
            return false;
        }
        let (settle, meas) = (1.0, 2.0);
        if self.idx < 0 {
            self.idx = 0;
            *g = self.e[0].g;
            self.reset_sums(now);
            return true;
        }
        let el = now - self.t0;
        if el > settle {
            if s.locked {
                self.snr_sum += s.snr_db;
                self.n_snr += 1;
            }
            self.rms_sum += f64::from(s.rms);
            self.n_all += 1;
            self.clip_max = self.clip_max.max(f64::from(s.clip));
            if self
                .adc
                .classify(f64::from(s.rms), f64::from(s.peak), f64::from(s.clip))
                == AdcStatus::Overload
            {
                self.e[self.idx as usize].overload = true;
            }
        }
        if el < settle + meas {
            return false;
        }
        let i = self.idx as usize;
        let e = &mut self.e[i];
        e.n = self.n_snr;
        e.snr_db = if self.n_snr > 0 {
            self.snr_sum / f64::from(self.n_snr)
        } else {
            -100.0
        };
        e.rms = if self.n_all > 0 {
            (self.rms_sum / f64::from(self.n_all)) as f32
        } else {
            -120.0
        };
        e.clip = self.clip_max as f32;
        e.done = true;
        self.idx += 1;
        if self.idx as usize >= self.e.len() {
            self.finish(g);
            return true;
        }
        *g = self.e[self.idx as usize].g;
        self.reset_sums(now);
        true
    }

    pub fn summary(&self) -> String {
        format!(
            "best: LNA {} dB, VGA {} dB, amp {}",
            self.best.lna,
            self.best.vga,
            if self.best.amp { "on" } else { "off" }
        )
    }
}

/// One knob the optimiser may turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum OptCandidate {
    Gain(f64),
    Rate(f64),
    Bandwidth(f64),
}

/// The settings the optimiser works on.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct OptSettings {
    pub gain_db: f64,
    pub rate_hz: f64,
    pub bw_hz: f64,
}

/// One measurement of the current settings.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct OptMeasure {
    pub score: f64,
    pub locked: bool,
    pub overload: bool,
}

/// Tries one knob at a time against the best so far (port of `SignalOptimiser`).
#[derive(Debug, Clone, Default)]
pub struct SignalOptimiser {
    c: Vec<OptCandidate>,
    start: OptSettings,
    cur: OptSettings,
    best: OptSettings,
    min_gain: f64,
    best_score: f64,
    start_score: f64,
    i: usize,
    active: bool,
    done: bool,
    improved: bool,
    saw_overload: bool,
    any_locked: bool,
    got_start: bool,
}

impl SignalOptimiser {
    pub fn start(&mut self, cands: Vec<OptCandidate>, s: OptSettings, min_gain: f64) {
        *self = SignalOptimiser {
            active: !cands.is_empty(),
            done: cands.is_empty(),
            c: cands,
            start: s,
            cur: s,
            best: s,
            min_gain,
            best_score: -1e9,
            start_score: -1e9,
            ..SignalOptimiser::default()
        };
    }

    pub fn cancel(&mut self) -> bool {
        if !self.active {
            return false;
        }
        self.active = false;
        self.done = true;
        self.cur = self.start;
        true
    }

    pub fn active(&self) -> bool {
        self.active
    }

    pub fn done(&self) -> bool {
        self.done
    }

    /// The settings to apply now.
    pub fn current(&self) -> OptSettings {
        self.cur
    }

    fn apply(&mut self, c: OptCandidate) {
        match c {
            OptCandidate::Gain(v) => self.cur.gain_db = v,
            OptCandidate::Rate(v) => self.cur.rate_hz = v,
            OptCandidate::Bandwidth(v) => self.cur.bw_hz = v,
        }
    }

    /// Feeds the measurement of [`SignalOptimiser::current`]; true when the
    /// settings to apply changed.
    pub fn update(&mut self, m: &OptMeasure) -> bool {
        if !self.active {
            return false;
        }
        self.any_locked |= m.locked;
        self.saw_overload |= m.overload;
        let sc = if m.overload { m.score - 100.0 } else { m.score };
        if !self.got_start {
            self.got_start = true;
            self.start_score = sc;
            self.best_score = sc;
            self.best = self.cur;
        } else {
            if sc > self.best_score + self.min_gain {
                self.best_score = sc;
                self.best = self.cur;
            }
            self.i += 1;
        }
        if self.i >= self.c.len() {
            self.active = false;
            self.done = true;
            self.improved = self.best_score > self.start_score + self.min_gain - 1e-9
                && self.best != self.start;
            self.cur = if self.improved { self.best } else { self.start };
            return true;
        }
        self.cur = self.best;
        self.apply(self.c[self.i]);
        true
    }

    pub fn verdict(&self) -> &'static str {
        if !self.done {
            ""
        } else if !self.any_locked {
            "Nothing decoded in any setting: the signal is too weak or not there: try a better antenna"
        } else if self.saw_overload && self.improved {
            "The radio was overloaded: the best setting uses less gain"
        } else if self.saw_overload {
            "The radio overloads at higher gain: keep the gain lower or add a filter"
        } else if self.improved {
            "Found a better setting"
        } else {
            "Nothing helped: the signal is weak, a better antenna or a better position would help"
        }
    }
}

/// Automatic gain in software for a radio without its own AGC: `read` passes
/// its samples to [`SoftAgc::feed`], which says when the gain must change.
#[derive(Debug, Clone)]
pub struct SoftAgc {
    pub agc: AutoGain,
    pub gain: GainSetting,
    t0: std::time::Instant,
    acc: Vec<Complex32>,
    block: usize,
}

impl SoftAgc {
    /// `block`: samples per measurement (about 50 ms of samples).
    pub fn new(cfg: AutoGainConfig, start: GainSetting, block: usize) -> SoftAgc {
        SoftAgc {
            agc: AutoGain::new(cfg),
            gain: start,
            t0: std::time::Instant::now(),
            acc: Vec::new(),
            block: block.max(64),
        }
    }

    /// Returns the new gain when it changed.
    pub fn feed(&mut self, x: &[Complex32]) -> Option<GainSetting> {
        let now = self.t0.elapsed().as_secs_f64();
        self.feed_at(now, x)
    }

    /// As [`SoftAgc::feed`] with a given clock (s), for tests.
    pub fn feed_at(&mut self, now: f64, x: &[Complex32]) -> Option<GainSetting> {
        let room = self.block - self.acc.len();
        self.acc.extend_from_slice(&x[..x.len().min(room)]);
        if self.acc.len() < self.block {
            return None;
        }
        let st = measure(&self.acc);
        self.acc.clear();
        let mut g = self.gain;
        if self.agc.update(now, &st, &mut g) {
            self.gain = g;
            Some(g)
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn split_of_a_total() {
        assert_eq!(
            gain_for_total(0),
            GainSetting {
                lna: 0,
                vga: 0,
                amp: false
            }
        );
        assert_eq!(
            gain_for_total(40),
            GainSetting {
                lna: 24,
                vga: 16,
                amp: false
            }
        );
        assert_eq!(
            gain_for_total(61),
            GainSetting {
                lna: 40,
                vga: 20,
                amp: false
            }
        );
        assert_eq!(
            gain_for_total(62),
            GainSetting {
                lna: 32,
                vga: 16,
                amp: true
            }
        );
        assert_eq!(
            gain_for_total(500),
            GainSetting {
                lna: 40,
                vga: 62,
                amp: true
            }
        );
        assert_eq!(gain_for_total(-5).total(), 0);
        for t in 0..=116 {
            let g = gain_for_total(t);
            assert!(g.lna % 8 == 0 && g.vga % 2 == 0 && (0..=62).contains(&g.vga));
            assert!((g.total() - t).abs() <= 1, "{t} {g:?}");
        }
        assert_eq!(generic_gain(70, 49).vga, 49);
    }

    #[test]
    fn adc_verdicts() {
        let a = Adc::default();
        assert_eq!(a.classify(-30.0, 0.1, 0.0), AdcStatus::Low);
        assert_eq!(a.classify(-16.0, 0.5, 0.0), AdcStatus::Good);
        assert_eq!(a.classify(-8.0, 0.5, 0.0), AdcStatus::High);
        assert_eq!(a.classify(-16.0, 0.995, 0.0), AdcStatus::Overload);
        assert_eq!(a.classify(-60.0, 0.0, 0.0), AdcStatus::NoSignal);
        let deep = Adc {
            bits: 12,
            compensated: false,
        };
        assert_eq!(deep.low_dbfs(), -46.0);
        assert_eq!(deep.classify(-30.0, 0.1, 0.0), AdcStatus::Good);
        let c = Adc {
            bits: 16,
            compensated: true,
        };
        assert_eq!(c.classify(-100.0, 0.0, 0.0), AdcStatus::Good);
        assert_eq!(AdcStatus::Overload.name(), "OVERLOAD");
        let st = measure(&[Complex32::new(1.0, 0.0), Complex32::new(0.0, 0.0)]);
        assert_eq!(st.peak, 1.0);
        assert!((st.rms_dbfs + 3.0103).abs() < 1e-3);
        assert_eq!(st.clip_fraction, 0.5);
        assert_eq!(measure(&[]).rms_dbfs, -120.0);
        assert_eq!(measure(&[Complex32::new(f32::NAN, 0.0)]).peak, 0.0);
    }

    #[test]
    fn auto_gain_climbs_and_backs_off() {
        let mut agc = AutoGain::new(AutoGainConfig::default());
        let mut g = gain_for_total(20);
        let low = SignalStats {
            peak: 0.05,
            rms_dbfs: -35.0,
            clip_fraction: 0.0,
        };
        assert!(agc.update(0.0, &low, &mut g));
        assert_eq!(g.total(), 28);
        // inside the settle time nothing changes
        assert!(!agc.update(0.5, &low, &mut g));
        assert!(agc.update(2.0, &low, &mut g));
        assert!(g.total() > 28);
        let clip = SignalStats {
            peak: 1.0,
            rms_dbfs: -5.0,
            clip_fraction: 0.1,
        };
        let before = g.total();
        assert!(agc.update(4.0, &clip, &mut g));
        assert!(g.total() < before);
        let good = SignalStats {
            peak: 0.5,
            rms_dbfs: -16.0,
            clip_fraction: 0.0,
        };
        assert!(!agc.update(6.0, &good, &mut g));
        assert_eq!(agc.status(), AdcStatus::Good);
        // generic radio
        let mut agc = AutoGain::new(AutoGainConfig {
            generic_max_db: 49,
            ..Default::default()
        });
        let mut g = generic_gain(10, 49);
        assert!(agc.update(0.0, &low, &mut g));
        assert_eq!((g.lna, g.amp), (0, false));
        assert_eq!(g.vga, 18);
    }

    #[test]
    fn sweep_keeps_best_snr() {
        let mut s = GainSweep::default();
        s.start(0.0, 0, 0, 0);
        assert_eq!(s.entries().len(), 13);
        let mut g = GainSetting::default();
        let mut t = 0.0;
        assert!(s.update(t, &SweepSample::default(), &mut g));
        let mut step = 0;
        while s.active() {
            t += 0.25;
            // entry 4 gives the best SNR
            let snr = if step == 4 { 20.0 } else { 5.0 };
            let smp = SweepSample {
                snr_db: snr,
                locked: true,
                rms: -16.0,
                peak: 0.5,
                clip: 0.0,
            };
            if s.update(t, &smp, &mut g) {
                step += 1;
            }
            assert!(t < 100.0);
        }
        assert_eq!(g, s.entries()[4].g);
        assert!(s.summary().starts_with("best: LNA 32"));
        let mut s = GainSweep::default();
        s.start(0.0, 0, 0, 1);
        assert!(s.entries().iter().all(|e| !e.g.amp));
        s.start(0.0, 49, 3, 0);
        assert_eq!(s.entries().len(), 12);
        assert_eq!(s.rf(), -1);
    }

    #[test]
    fn optimiser_tries_each_knob() {
        let mut o = SignalOptimiser::default();
        let s = OptSettings {
            gain_db: 20.0,
            rate_hz: 2e6,
            bw_hz: 1e6,
        };
        o.start(
            vec![
                OptCandidate::Gain(10.0),
                OptCandidate::Gain(30.0),
                OptCandidate::Rate(3e6),
            ],
            s,
            0.5,
        );
        let scores = [5.0, 4.0, 8.0, 7.0];
        for sc in scores {
            assert!(o.update(&OptMeasure {
                score: sc,
                locked: true,
                overload: false
            }));
        }
        assert!(o.done());
        assert_eq!(o.current().gain_db, 30.0);
        assert_eq!(o.current().rate_hz, 2e6);
        assert_eq!(o.verdict(), "Found a better setting");
        o.start(vec![OptCandidate::Gain(1.0)], s, 0.5);
        assert!(o.cancel());
        assert_eq!(o.current(), s);
    }

    #[test]
    fn soft_agc_raises_a_quiet_radio() {
        let mut a = SoftAgc::new(AutoGainConfig::default(), gain_for_total(16), 100);
        let quiet = vec![Complex32::new(0.02, 0.0); 100];
        assert_eq!(a.feed_at(0.0, &quiet[..50]), None);
        let g = a.feed_at(0.0, &quiet[..50]).unwrap();
        assert!(g.total() > 16);
    }
}
