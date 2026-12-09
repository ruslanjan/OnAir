// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
