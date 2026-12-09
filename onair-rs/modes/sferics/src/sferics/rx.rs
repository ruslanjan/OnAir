// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for SfericsRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.det.feed(iq);
        for s in self.det.take_new() {
            out.decodes.push(
                Decode::new(
                    ID,
                    format!(
                        "strike {:.1} dB, {:.0} us, flash {}",
                        s.peak_db, s.width_us, s.flash
                    ),
                )
                .field("time_s", format!("{:.6}", s.time_s))
                .field("utc", utc_text(s.utc))
                .field("peak_db", format!("{:.1}", s.peak_db))
                .field("width_us", format!("{:.0}", s.width_us))
                .field("flash", s.flash),
            );
        }
        self.since_out += iq.len() as u64;
        if self.since_out as f64 >= self.rate {
            self.since_out = 0;
            self.report(out);
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.det.floor_db().is_some(),
            level_db: self.det.floor_db().unwrap_or(-200.0) as f32,
            snr_db: (self.det.strikes > 0).then_some(self.det.last_peak_db),
            text: self.state_text(),
            decodes: self.det.strikes,
        }
    }

    fn reset(&mut self) {
        let (t, m, mf) = (
            self.det.threshold_db,
            self.det.merge_s,
            self.det.mains_filter,
        );
        self.det = Detector::new(self.rate);
        self.det.threshold_db = t;
        self.det.merge_s = m;
        self.det.mains_filter = mf;
        self.since_out = 0;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(
                "threshold_db",
                "Threshold over the noise floor, dB",
                self.det.threshold_db,
                6.0,
                30.0,
            ),
            Param::bool(
                "mains_filter",
                "Ignore a 100 / 120 Hz impulse train",
                self.det.mains_filter,
            ),
            Param::float(
                "merge_ms",
                "Pulses closer than this are one strike, ms",
                self.det.merge_s * 1e3,
                0.1,
                5.0,
            ),
            Param::bool("clear", "Clear the counts", false),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        let f = || value.trim().parse::<f64>().unwrap_or(0.0);
        match key {
            "threshold_db" => self.det.threshold_db = f().clamp(6.0, 30.0),
            "mains_filter" => self.det.mains_filter = value == "true",
            "merge_ms" => self.det.merge_s = f().clamp(0.1, 5.0) * 1e-3,
            "clear" if value == "true" => self.det.clear_counts(),
            _ => {}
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

// ---------------------------------------------------------------------------------------------- generator
/// What the test signal holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scene {
    Storm,
    MainsOnly,
    StormAndMains,
    Quiet,
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    /// Peak SNR of the strongest strikes (each strike is 0 .. 8 dB below it).
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub scene: Scene,
    /// 60 Hz mains (120 impulses per second) instead of 50 Hz.
    pub mains60: bool,
    pub strikes_per_s: f64,
    pub seed: u64,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            snr_db: 30.0,
            cfo_hz: 0.0,
            scene: Scene::Storm,
            mains60: false,
            strikes_per_s: 1.5,
            seed: 11,
        }
    }
}

/// Test signal: complex noise (rms 0.03) plus sferics (damped oscillations, 40 us) at random times in flashes of
/// 1 to 3 strokes, optionally with a regular mains impulse train. Rendered one second at a time.
pub struct SfericsGen {
    pub(super) rate: f64,
    pub(super) c: GenConfig,
    pub(super) rng: Rng,
    pub(super) cur: Vec<Complex32>,
    pub(super) pos: usize,
    pub(super) sec: u64,
    pub(super) phase: f64,
    /// Every strike placed so far: (time in seconds from the first sample, SNR dB).
    pub truth: Vec<(f64, f64)>,
    pub mains_placed: u64,
}

pub(super) const NOISE_RMS: f64 = 0.03;

pub(super) fn add_sferic(
    out: &mut [Complex32],
    i0: usize,
    rate: f64,
    amp: f64,
    tau_us: f64,
    osc: f64,
    phase: f64,
) {
    let tau = tau_us * 1e-6 * rate;
    let len = (tau * 7.0) as usize + 2;
    for k in 0..len {
        let Some(o) = out.get_mut(i0 + k) else { break };
        let e = (-(k as f64) / tau).exp() * ((k + 1) as f64 / 2.0).min(1.0);
        let ph = 2.0 * std::f64::consts::PI * osc * k as f64 + phase;
        *o += Complex32::new((amp * e * ph.cos()) as f32, (amp * e * ph.sin()) as f32);
    }
}

impl SfericsGen {
    pub fn new(rate: f64, c: GenConfig) -> SfericsGen {
        let seed = c.seed;
        SfericsGen {
            rate: if rate.is_finite() && rate > 1000.0 {
                rate
            } else {
                RATE
            },
            c,
            rng: Rng::new(seed),
            cur: Vec::new(),
            pos: 0,
            sec: 0,
            phase: 0.0,
            truth: Vec::new(),
            mains_placed: 0,
        }
    }

    pub(super) fn next(&mut self) {
        let rate = self.rate;
        let n = rate.round() as usize;
        let mut out = vec![Complex32::default(); n];
        let snr = self.c.snr_db.clamp(0.0, 60.0);
        let amp_for = |db: f64| (NOISE_RMS * 10f64.powf(db / 20.0)).min(0.9);
        let t_base = self.sec as f64;
        if matches!(self.c.scene, Scene::Storm | Scene::StormAndMains) {
            let r = if self.c.strikes_per_s > 0.0 {
                self.c.strikes_per_s
            } else {
                1.5
            };
            let mut t = self.rng.exp(r / 1.7);
            while t < 0.9 {
                let mut ts = t;
                let strokes = 1 + (self.rng.uni() * 3.0) as usize;
                for _ in 0..strokes.min(3) {
                    if ts < 0.95 {
                        let db = snr - 8.0 * self.rng.uni();
                        let ph = self.rng.uni() * 2.0 * std::f64::consts::PI;
                        add_sferic(
                            &mut out,
                            (ts * rate).round() as usize,
                            rate,
                            amp_for(db),
                            40.0,
                            0.15,
                            ph,
                        );
                        self.truth.push((t_base + ts, db));
                    }
                    ts += 0.04 + 0.04 * self.rng.uni();
                }
                t += self.rng.exp(r / 1.7);
            }
        }
        if matches!(self.c.scene, Scene::MainsOnly | Scene::StormAndMains) {
            let mr = if self.c.mains60 { 120.0 } else { 100.0 };
            let mut t = 0.0037;
            while t < 1.0 {
                let ph = self.rng.uni() * 2.0 * std::f64::consts::PI;
                add_sferic(
                    &mut out,
                    (t * rate).round() as usize,
                    rate,
                    amp_for(20.0),
                    30.0,
                    0.2,
                    ph,
                );
                self.mains_placed += 1;
                t += 1.0 / mr;
            }
        }
        let w = 2.0 * std::f64::consts::PI * self.c.cfo_hz / rate;
        for v in out.iter_mut() {
            let mut s = *v + self.rng.cgauss(NOISE_RMS);
            if self.c.cfo_hz != 0.0 {
                self.phase = (self.phase + w).rem_euclid(2.0 * std::f64::consts::PI);
                s *= Complex32::new(self.phase.cos() as f32, self.phase.sin() as f32);
            }
            *v = s;
        }
        self.sec += 1;
        self.cur = out;
        self.pos = 0;
    }
}

impl Generator for SfericsGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            if self.pos >= self.cur.len() {
                self.next();
            }
            *o = self.cur[self.pos];
            self.pos += 1;
        }
    }
}
