// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

/// A sensible split of `total` dB over the LNA and the VGA (the LNA first).
/// The RF amplifier is never chosen here: `amp` is the user's own switch and
/// passes through as it is, its 14 dB are not part of `total`.
pub fn gain_for_total(total: i32, amp: bool) -> GainSetting {
    let r = total.clamp(0, 40 + 62);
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
        // the amplifier stays as the user left it: only the LNA and the VGA move
        let amp_db = g.total() - g.lna - g.vga;
        let tot = g.total() - amp_db;
        let dir = if delta > 0.0 { 2 } else { -2 };
        let mut step = (delta / 2.0).round() as i32 * 2;
        if step == 0 {
            step = dir;
        }
        for _ in 0..6 {
            let n = if c.generic_max_db > 0 {
                generic_gain(tot + step, c.generic_max_db)
            } else {
                gain_for_total(tot + step, g.amp)
            };
            if n != *g
                && (if delta > 0.0 {
                    n.total() - amp_db > tot
                } else {
                    n.total() - amp_db < tot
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

impl SweepEntry {
    pub(super) fn new(g: GainSetting, rf: i32) -> SweepEntry {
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
