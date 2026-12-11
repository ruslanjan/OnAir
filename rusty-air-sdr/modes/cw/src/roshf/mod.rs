// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ROS (HF) detector. ROS (José Alberto Nieto Ros, EA5HVK) is a proprietary weak-signal HF chat mode whose framing,
//! coding and FEC are not public, so nothing can be read from it. Every two seconds the last 16 s are measured with
//! the ROS identifier (one tone at a time on a ~15.6 Hz grid, about 2.25 kHz wide, 4 / 8 / 16 baud); a detection names
//! the sub-mode, the tone range and the grid. Port of core/src/roshf and core/src/ros. Text is not decoded (as in the
//! C++). Input: 12 kHz complex, the upper sideband audio at positive frequencies (centre 1550 Hz).

pub mod detect;

#[cfg(test)]
mod tests;

use crate::common::{RATE, Rng, add_noise, clean, db, sigma_for};
use detect::Detection;
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus};

pub const ID: ModeId = ModeId("ros_hf");
const MEASURE_SEC: f64 = 16.0;
const EVERY_SEC: f64 = 2.0;
const HOLD_SEC: f64 = 12.0;
const CENTRE: f64 = 1550.0;
const HALF_WIDTH: f64 = 1400.0;

pub struct RosReceiver {
    ring: Vec<Complex32>,
    n: u64,
    next_measure: u64,
    cur: Detection,
    cur_at: f64,
    last_event: Option<(String, f64)>,
    ok: u64,
    bad: u64,
    level: f32,
    decodes: u64,
}

impl Default for RosReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl RosReceiver {
    pub fn new() -> RosReceiver {
        RosReceiver {
            ring: vec![Complex32::default(); (MEASURE_SEC * RATE) as usize],
            n: 0,
            next_measure: (10.0 * RATE) as u64,
            cur: Detection::default(),
            cur_at: -1e9,
            last_event: None,
            ok: 0,
            bad: 0,
            level: -200.0,
            decodes: 0,
        }
    }

    fn now(&self) -> f64 {
        self.n as f64 / RATE
    }

    fn last(&self, n: usize) -> Vec<Complex32> {
        let len = self.ring.len() as u64;
        (0..n as u64)
            .map(|i| self.ring[((self.n - n as u64 + i) % len) as usize])
            .collect()
    }

    /// Measures the last 16 s now.
    pub fn measure(&mut self, out: &mut RxOutput) {
        let n = (self.n.min(self.ring.len() as u64)) as usize;
        if n < (8.0 * RATE) as usize {
            return;
        }
        let x = self.last(n);
        let mut d = detect::detect(&x, RATE, CENTRE, HALF_WIDTH);
        if !(d.valid && d.ros) && n > (10.0 * RATE) as usize {
            // a drifting radio smears the grid over a long stretch: the last 8 s alone often still fit it
            let m = (8.0 * RATE) as usize;
            let d2 = detect::detect(&x[n - m..], RATE, CENTRE, HALF_WIDTH);
            if d2.valid && d2.ros {
                d = d2;
            }
        }
        let t = self.now();
        if d.valid && d.ros {
            self.ok += 1;
            let lo = d.lo_hz + CENTRE;
            let hi = d.hi_hz + CENTRE;
            let fresh = match &self.last_event {
                Some((id, at)) => *id != d.sub_id || t - at >= 30.0,
                None => true,
            };
            if fresh {
                out.decodes.push(
                    Decode::new(
                        ID,
                        format!(
                            "{}{} detected",
                            d.name,
                            if d.weak { " (perhaps)" } else { "" }
                        ),
                    )
                    .field(
                        "sub_mode",
                        if d.sub_id.is_empty() {
                            "unknown"
                        } else {
                            d.sub_id.as_str()
                        },
                    )
                    .field("baud", format!("{:.2}", d.baud))
                    .field("grid_hz", format!("{:.2}", d.spacing_hz))
                    .field("low_hz", format!("{lo:.0}"))
                    .field("high_hz", format!("{hi:.0}"))
                    .field("score", format!("{:.2}", d.score))
                    .field("why", &d.why)
                    .field(
                        "text",
                        "not decoded: ROS framing, coding and FEC are not published",
                    ),
                );
                self.decodes += 1;
            }
            self.last_event = Some((d.sub_id.clone(), t));
            self.cur = d;
            self.cur_at = t;
        } else if d.valid {
            self.bad += 1;
        }
    }
}

impl Receiver for RosReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut p = 0f64;
        let len = self.ring.len() as u64;
        for v in iq {
            let v = clean(*v);
            p += v.norm_sqr() as f64;
            self.ring[(self.n % len) as usize] = v;
            self.n += 1;
            if self.n >= self.next_measure {
                self.next_measure += (EVERY_SEC * RATE) as u64;
                self.measure(out);
            }
        }
        self.level = db(p / iq.len() as f64) as f32;
    }
    fn status(&self) -> RxStatus {
        let det = self.now() - self.cur_at <= HOLD_SEC;
        RxStatus {
            locked: det,
            level_db: self.level,
            snr_db: None,
            text: if det {
                format!(
                    "{}: {:.0} .. {:.0} Hz, grid {:.2} Hz, {:.1} Bd; text not decoded (no public spec)",
                    self.cur.name,
                    self.cur.lo_hz + CENTRE,
                    self.cur.hi_hz + CENTRE,
                    self.cur.spacing_hz,
                    self.cur.baud
                )
            } else {
                format!(
                    "looking for ROS HF (4 / 8 / 16 baud); {} measurements did not fit",
                    self.bad
                )
            },
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        *self = RosReceiver::new();
    }
}

/// What the test signal sends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RosKind {
    /// random tones of 144 on the 15.625 Hz grid (the reported physical layer, NOT ROS encoding)
    Ros,
    Noise,
    /// two tones 170 Hz apart at 45.45 baud
    Rtty,
    Carrier,
}

pub struct RosGen {
    kind: RosKind,
    baud: f64,
    pub cfo_hz: f64,
    pub drift_hz_s: f64,
    rng: Rng,
    noise: Rng,
    sigma: f32,
    amp: f32,
    n: u64,
    next: f64,
    f: f64,
    ph: f64,
}

impl RosGen {
    /// SNR of the tone in 2.5 kHz.
    pub fn new(kind: RosKind, baud: f64, snr_db: f64, seed: u64) -> RosGen {
        let amp = 0.1f32;
        RosGen {
            kind,
            baud,
            cfo_hz: 0.0,
            drift_hz_s: 0.0,
            rng: Rng::new(seed),
            noise: Rng::new(seed ^ 0x5a5a),
            sigma: sigma_for((amp * amp) as f64, snr_db, 2500.0, RATE),
            amp,
            n: 0,
            next: 0.0,
            f: CENTRE,
            ph: 0.0,
        }
    }
}

impl Generator for RosGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let i = self.n as f64;
            self.n += 1;
            let t = i / RATE;
            let baud = if self.kind == RosKind::Rtty {
                45.45
            } else {
                self.baud
            };
            if i >= self.next {
                self.next += RATE / baud;
                self.f = match self.kind {
                    RosKind::Ros => CENTRE + (self.rng.below(144) as f64 - 71.5) * 15.625,
                    RosKind::Rtty => CENTRE + if self.rng.below(2) == 1 { 85.0 } else { -85.0 },
                    _ => CENTRE,
                };
            }
            let f = self.f + self.cfo_hz + self.drift_hz_s * t;
            self.ph =
                (self.ph + 2.0 * std::f64::consts::PI * f / RATE) % (2.0 * std::f64::consts::PI);
            *o = if self.kind == RosKind::Noise {
                Complex32::default()
            } else {
                Complex32::new(
                    self.amp * self.ph.cos() as f32,
                    self.amp * self.ph.sin() as f32,
                )
            };
        }
        add_noise(out, self.sigma, &mut self.noise);
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(RosReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(RosGen::new(RosKind::Ros, 16.0, 10.0, 1))
}
