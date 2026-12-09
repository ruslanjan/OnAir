// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

    pub(super) fn add(&mut self, rf: f64, amp: f32, kind: i32) {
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

    pub(super) fn uni(&mut self) -> f64 {
        self.s ^= self.s << 13;
        self.s ^= self.s >> 7;
        self.s ^= self.s << 17;
        (self.s >> 11) as f64 * (1.0 / 9007199254740992.0)
    }

    pub(super) fn gauss(&mut self) -> f64 {
        let mut u = self.uni();
        while u <= 1e-300 {
            u = self.uni();
        }
        (-2.0 * u.ln()).sqrt() * (2.0 * PI * self.uni()).cos()
    }

    pub(super) fn sub_block(&mut self) {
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

    pub(super) fn next_block(&mut self) {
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
