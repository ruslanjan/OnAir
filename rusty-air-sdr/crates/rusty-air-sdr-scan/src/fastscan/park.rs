// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The scan stays on a step for a moment (C++ `FastScanner::run`, the
//! `identifyNew` and recorder parts):
//!
//! * "name new signals": a new hit that has no name yet keeps the scan on
//!   its step until as many samples are there as the identifier
//!   panel takes (2 s, less at high rates); they go out as a
//!   [`Capture`] for the signal identifier (the app runs it on its own
//!   thread) and the scan goes on. At most 5 s per signal.
//! * "record hits": a new hit keeps the scan on its step while the hit
//!   lasts (at most `max_park_s`); the channel of the hit is mixed to
//!   0 Hz, filtered and decimated to about `record_khz`, and goes out in
//!   [`Capture::RecordChunk`] pieces. The app writes them to an IQ file.
//!
//! The parts here are pure: the tap calls [`Park::after_step`] after each
//! step with the hit events of the step and its samples.

use super::hits::HitEvent;
use rusty_air_sdr_core::Complex32;

/// What the user asked for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParkConfig {
    pub identify: bool,
    pub record: bool,
    /// Width of a recorded channel, kHz.
    pub record_khz: f64,
    /// Longest stay on one step for recordings, s.
    pub max_park_s: f64,
}

impl Default for ParkConfig {
    fn default() -> Self {
        ParkConfig { identify: false, record: false, record_khz: 25.0, max_park_s: 30.0 }
    }
}

/// Samples for the signal identifier, or a piece of a recording.
#[derive(Debug, Clone, PartialEq)]
pub enum Capture {
    Identify {
        freq_hz: f64,
        bw_hz: f64,
        /// The centre and rate of `samples`.
        centre_hz: f64,
        rate_hz: f64,
        samples: Vec<Complex32>,
    },
    RecordStart {
        hit: u64,
        freq_hz: f64,
        /// The rate of the chunks.
        rate_hz: f64,
    },
    RecordChunk {
        hit: u64,
        iq: Vec<Complex32>,
    },
    RecordEnd {
        hit: u64,
    },
}

/// Most identify captures kept as "asked" (their frequencies).
const MAX_ASKED: usize = 2000;
/// A step is left after this long, identification or not.
const ID_TIMEOUT_S: f64 = 5.0;

/// Seconds of samples for one identification: as long as the identifier
/// panel takes (`rusty_air_sdr_wide::sigid::capture_seconds`: 2 s, at most
/// 4 M samples, at least 0.6 s). With 0.6 s the scan misread symbol rates
/// that the panel read right, and the decoders that prove a name had too
/// few frames.
fn id_seconds(rate_hz: f64) -> f64 {
    if rate_hz * 2.0 <= 4e6 { 2.0 } else { (4e6 / rate_hz).max(0.6) }
}

/// One channel being recorded: a mixer and a box-car decimator.
#[derive(Debug, Clone)]
struct Rec {
    hit: u64,
    phase: f64,
    step: f64,
    dec: usize,
    acc: Complex32,
    n: usize,
}

impl Rec {
    fn feed(&mut self, x: &[Complex32]) -> Vec<Complex32> {
        let mut out = Vec::with_capacity(x.len() / self.dec + 1);
        for s in x {
            let (sin, cos) = self.phase.sin_cos();
            self.acc += *s * Complex32::new(cos as f32, sin as f32);
            self.phase = (self.phase + self.step) % std::f64::consts::TAU;
            self.n += 1;
            if self.n == self.dec {
                out.push(self.acc / self.dec as f32);
                self.acc = Complex32::default();
                self.n = 0;
            }
        }
        out
    }
}

/// See the module text.
#[derive(Debug, Default)]
pub struct Park {
    pub cfg: ParkConfig,
    /// Frequencies already sent to the identifier.
    asked: Vec<f64>,
    /// Identification: the hit (freq, bw), since, the samples.
    id: Option<(f64, f64, f64, Vec<Complex32>)>,
    recs: Vec<Rec>,
    rec_since: f64,
}

impl Park {
    pub fn new(cfg: ParkConfig) -> Park {
        Park { cfg, ..Park::default() }
    }

    /// True while the scan stays on its step.
    pub fn parked(&self) -> bool {
        self.id.is_some() || !self.recs.is_empty()
    }

    /// After a step: start or go on with an identification or recordings.
    /// Returns the captures to send and true when the scan stays.
    pub fn after_step(&mut self, ev: &[HitEvent], x: &[Complex32], centre_hz: f64, rate_hz: f64, now: f64) -> (Vec<Capture>, bool) {
        let mut out = Vec::new();
        if rate_hz <= 0.0 {
            return (out, false);
        }
        if self.cfg.identify && self.id.is_none() && self.recs.is_empty() {
            for e in ev {
                let HitEvent::Start(h) = e else { continue };
                if self.asked.iter().any(|f| (f - h.freq_hz).abs() < 5000f64.max(0.5 * h.bw_hz)) {
                    continue;
                }
                self.id = Some((h.freq_hz, h.bw_hz, now, Vec::new()));
                break;
            }
        }
        if let Some((f, bw, since, buf)) = self.id.as_mut() {
            buf.extend_from_slice(x);
            let want = (id_seconds(rate_hz) * rate_hz) as usize;
            if buf.len() >= want || now - *since > ID_TIMEOUT_S {
                let (f, bw) = (*f, *bw);
                let samples = std::mem::take(buf);
                self.id = None;
                if self.asked.len() >= MAX_ASKED {
                    self.asked.remove(0);
                }
                self.asked.push(f);
                if samples.len() >= want / 2 {
                    out.push(Capture::Identify { freq_hz: f, bw_hz: bw, centre_hz, rate_hz, samples });
                }
            } else {
                return (out, true);
            }
        }
        if self.cfg.record {
            for e in ev {
                match e {
                    HitEvent::Start(h) if !self.recs.iter().any(|r| r.hit == h.id) => {
                        let dec = ((rate_hz / (self.cfg.record_khz.max(1.0) * 1e3 * 1.25)).floor() as usize).max(1);
                        if self.recs.is_empty() {
                            self.rec_since = now;
                        }
                        self.recs.push(Rec {
                            hit: h.id,
                            phase: 0.0,
                            step: -std::f64::consts::TAU * (h.freq_hz - centre_hz) / rate_hz,
                            dec,
                            acc: Complex32::default(),
                            n: 0,
                        });
                        out.push(Capture::RecordStart { hit: h.id, freq_hz: h.freq_hz, rate_hz: rate_hz / dec as f64 });
                    }
                    HitEvent::End(h) => {
                        if let Some(i) = self.recs.iter().position(|r| r.hit == h.id) {
                            self.recs.remove(i);
                            out.push(Capture::RecordEnd { hit: h.id });
                        }
                    }
                    _ => {}
                }
            }
            for r in &mut self.recs {
                let iq = r.feed(x);
                if !iq.is_empty() {
                    out.push(Capture::RecordChunk { hit: r.hit, iq });
                }
            }
            if !self.recs.is_empty() && now - self.rec_since > self.cfg.max_park_s {
                out.extend(self.recs.drain(..).map(|r| Capture::RecordEnd { hit: r.hit }));
            }
        }
        let stay = self.parked();
        (out, stay)
    }

    /// The scan stopped: end the recordings.
    pub fn stop(&mut self) -> Vec<Capture> {
        self.id = None;
        self.recs.drain(..).map(|r| Capture::RecordEnd { hit: r.hit }).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fastscan::Hit;

    fn hit(id: u64, f: f64) -> Hit {
        Hit { id, freq_hz: f, bw_hz: 12_500.0, ..Hit::default() }
    }

    #[test]
    fn a_new_hit_keeps_the_step_until_the_capture_is_there() {
        let mut p = Park::new(ParkConfig { identify: true, ..ParkConfig::default() });
        let rate = 100_000.0;
        let x = vec![Complex32::new(0.1, 0.0); 20_000];
        let (c, stay) = p.after_step(&[HitEvent::Start(hit(1, 446e6))], &x, 446.01e6, rate, 0.0);
        assert!(stay && c.is_empty());
        // 2 s at 100 kS/s, as long as the identifier panel's capture
        for i in 1..9 {
            let (c, stay) = p.after_step(&[], &x, 446.01e6, rate, i as f64 * 0.2);
            assert!(stay && c.is_empty());
        }
        let (c, stay) = p.after_step(&[], &x, 446.01e6, rate, 1.8);
        assert!(!stay);
        match &c[0] {
            Capture::Identify { freq_hz, samples, rate_hz, .. } => {
                assert_eq!(*freq_hz, 446e6);
                assert_eq!(samples.len(), 200_000);
                assert_eq!(*rate_hz, rate);
            }
            x => panic!("{x:?}"),
        }
        // the same signal again: no new identification
        let (c, stay) = p.after_step(&[HitEvent::Start(hit(2, 446.001e6))], &x, 446.01e6, rate, 2.0);
        assert!(!stay && c.is_empty());
    }

    #[test]
    fn a_hit_is_recorded_at_its_own_frequency_until_it_ends() {
        let mut p = Park::new(ParkConfig { record: true, record_khz: 8.0, ..ParkConfig::default() });
        let rate = 100_000.0;
        // a tone 20 kHz above the centre: after the mixer it is at 0 Hz
        let x: Vec<Complex32> = (0..10_000)
            .map(|i| {
                let ph = std::f64::consts::TAU * 20_000.0 * i as f64 / rate;
                Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        let (c, stay) = p.after_step(&[HitEvent::Start(hit(7, 100.02e6))], &x, 100e6, rate, 0.0);
        assert!(stay);
        assert_eq!(c[0], Capture::RecordStart { hit: 7, freq_hz: 100.02e6, rate_hz: 10_000.0 });
        let Capture::RecordChunk { iq, .. } = &c[1] else { panic!() };
        assert_eq!(iq.len(), 1000);
        assert!(iq[10..].iter().all(|s| (s.norm() - 1.0).abs() < 0.01), "the tone is at 0 Hz");
        let (c, stay) = p.after_step(&[HitEvent::End(hit(7, 100.02e6))], &x, 100e6, rate, 0.5);
        assert!(!stay);
        assert_eq!(c, vec![Capture::RecordEnd { hit: 7 }]);
        // the longest stay ends the recordings
        let mut p = Park::new(ParkConfig { record: true, max_park_s: 1.0, ..ParkConfig::default() });
        p.after_step(&[HitEvent::Start(hit(1, 100e6))], &x, 100e6, rate, 0.0);
        let (c, stay) = p.after_step(&[], &x, 100e6, rate, 2.0);
        assert!(!stay && c.contains(&Capture::RecordEnd { hit: 1 }));
        assert!(p.stop().is_empty());
    }
}
