// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test signals of the satellite detector modes (port of `core/src/satmisc/satdetect_gen.cpp`). Nothing is transmitted.
//!
//! Noise power is 0.0025 over the whole capture. `snr_db` is the signal over the noise in 1 kHz for the carrier and
//! channel methods, and over the whole capture for the frame methods.

use crate::common::Rng;
use crate::orbit::{IdOptions, Observer, Sat, predict_doppler};
use crate::systems::{Method, SatSystem};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

/// A carrier that follows a satellite's predicted Doppler instead of the default S curve.
#[derive(Clone, Debug)]
pub struct OrbitCarrier {
    pub sat: Sat,
    pub observer: Observer,
    /// Unix time of the first sample.
    pub start_unix: f64,
    /// The carrier's frequency, Hz (for the Doppler).
    pub ref_hz: f64,
}

pub struct SatDetectGen {
    sys: &'static SatSystem,
    pub rate: f64,
    pub snr_db: f64,
    /// Signal on (false: noise only).
    pub on: bool,
    /// The carrier's (or the channels') offset from the centre, Hz.
    pub offset_hz: f64,
    /// Sample clock error of the frame signals, ppm.
    pub clock_ppm: f64,
    pub orbit: Option<OrbitCarrier>,
    rng: Rng,
    n: u64,
    ph: f64,
    ph3: [f64; 3],
    // orbit Doppler, interpolated between points 0.1 s apart
    dop_t: f64,
    dop_a: f64,
    dop_b: f64,
    // frame signals
    frame_t: f64,
    sym: Vec<Complex32>,
    sym_pos: usize,
    seq: Vec<Complex32>,
    pos: u64,
}

impl SatDetectGen {
    pub fn new(sys: &'static SatSystem) -> SatDetectGen {
        let snr_db = match sys.method {
            Method::Carrier => 25.0,
            Method::Channel => 30.0,
            Method::FrameGap | Method::RepeatSeq => 3.0,
        };
        SatDetectGen {
            sys,
            rate: sys.rate,
            snr_db,
            on: true,
            offset_hz: if sys.method == Method::Carrier {
                20000.0
            } else {
                0.0
            },
            clock_ppm: 0.0,
            orbit: None,
            rng: Rng::new(77),
            n: 0,
            ph: 0.0,
            ph3: [0.0; 3],
            dop_t: -1.0,
            dop_a: 0.0,
            dop_b: 0.0,
            frame_t: 0.0,
            sym: Vec::new(),
            sym_pos: 0,
            seq: Vec::new(),
            pos: 0,
        }
    }

    fn amp(&self) -> f64 {
        let snr = 10f64.powf(self.snr_db / 10.0);
        match self.sys.method {
            Method::FrameGap | Method::RepeatSeq => snr.sqrt(),
            _ => (snr * 1e3 / self.rate).sqrt(),
        }
    }

    fn orbit_doppler(&mut self, t: f64) -> f64 {
        let Some(o) = self.orbit.as_ref() else {
            return 0.0;
        };
        const STEP: f64 = 0.1;
        if self.dop_t < 0.0 || t >= self.dop_t + STEP || t < self.dop_t {
            let t0 = (t / STEP).floor() * STEP;
            let opt = IdOptions {
                ref_hz: o.ref_hz,
                min_el_deg: -90.0,
                ..IdOptions::default()
            };
            let f = |tt: f64| {
                predict_doppler(&o.sat, &o.observer, o.start_unix + tt, &opt).map_or(0.0, |v| v.0)
            };
            self.dop_a = f(t0);
            self.dop_b = f(t0 + STEP);
            self.dop_t = t0;
        }
        self.dop_a + (self.dop_b - self.dop_a) * ((t - self.dop_t) / STEP)
    }

    fn carrier(&mut self, t: f64, amp: f64) -> Complex32 {
        let f = if self.orbit.is_some() {
            self.offset_hz + self.orbit_doppler(t)
        } else {
            // a satellite-like S curve: +-3 kHz over about 10 minutes
            self.offset_hz + 3000.0 * ((300.0 - t) / 120.0).tanh()
        };
        self.ph += 2.0 * PI * f / self.rate;
        if self.ph > PI {
            self.ph -= 2.0 * PI;
        } else if self.ph < -PI {
            self.ph += 2.0 * PI;
        }
        Complex32::new((amp * self.ph.cos()) as f32, (amp * self.ph.sin()) as f32)
    }

    fn channel(&mut self, t: f64, amp: f64) -> Complex32 {
        let ch = self.sys.channel_hz;
        let f = [3.0 * ch, -7.0 * ch, 12.0 * ch];
        let period = [4.0, 7.0, 3.0];
        let dur = [1.5, 2.0, 1.0];
        let wob = 800.0 * (2.0 * PI * 600.0 * t).sin();
        let mut x = Complex32::new(0.0, 0.0);
        for k in 0..3 {
            self.ph3[k] = (self.ph3[k] + 2.0 * PI * (f[k] + self.offset_hz + wob) / self.rate)
                .rem_euclid(2.0 * PI);
            if (t + k as f64).rem_euclid(period[k]) < dur[k] {
                x += Complex32::new(
                    (amp * self.ph3[k].cos()) as f32,
                    (amp * self.ph3[k].sin()) as f32,
                );
            }
        }
        x
    }

    fn qpsk(&mut self) -> Complex32 {
        let a = std::f32::consts::FRAC_1_SQRT_2;
        Complex32::new(
            if self.rng.bit() { a } else { -a },
            if self.rng.bit() { a } else { -a },
        )
    }

    /// A slice of an OFDM signal: 302 symbols and a guard per frame, random QPSK on the subcarriers inside the
    /// capture, nothing in the guard (public Starlink numbers).
    fn ofdm_gap(&mut self, amp: f64) -> Complex32 {
        let frame = self.rate / self.sys.frame_hz / (1.0 + self.clock_ppm * 1e-6);
        let pos = self.frame_t;
        self.frame_t += 1.0;
        if self.frame_t >= frame {
            self.frame_t -= frame;
        }
        if pos >= frame * (302.0 * 1056.0 / 320000.0) {
            return Complex32::new(0.0, 0.0);
        }
        if self.sym_pos >= self.sym.len() {
            self.make_symbol();
        }
        let v = self.sym.get(self.sym_pos).copied().unwrap_or_default();
        self.sym_pos += 1;
        v * amp as f32
    }

    fn make_symbol(&mut self) {
        let n = ((1056.0 / 240e6 * self.rate).round() as usize).max(4);
        let k = 32;
        let mut s = vec![Complex32::new(0.0, 0.0); n];
        for kk in 0..k {
            let d = self.qpsk();
            let w = 2.0 * PI * (kk as f64 - (k / 2) as f64) / n as f64;
            for (i, v) in s.iter_mut().enumerate() {
                let p = w * i as f64;
                *v += d * Complex32::new(p.cos() as f32, p.sin() as f32);
            }
        }
        let sc = 1.0 / (k as f32).sqrt();
        s.iter_mut().for_each(|v| *v *= sc);
        self.sym = s;
        self.sym_pos = 0;
    }

    /// Random QPSK with a 40 us sequence repeated every frame.
    fn repeat(&mut self, amp: f64) -> Complex32 {
        let period =
            ((self.rate / self.sys.frame_hz / (1.0 + self.clock_ppm * 1e-6)).round() as u64).max(2);
        let slen = ((40e-6 * self.rate) as usize).max(1);
        if self.seq.is_empty() {
            self.seq = (0..slen).map(|_| self.qpsk()).collect();
        }
        let p = (self.pos % period) as usize;
        self.pos += 1;
        let v = if p < slen { self.seq[p] } else { self.qpsk() };
        v * amp as f32
    }
}

impl Generator for SatDetectGen {
    fn mode(&self) -> ModeId {
        ModeId(self.sys.id)
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let amp = self.amp();
        let noise_amp = 0.05f32;
        let sigma = f64::from(noise_amp) / 2f64.sqrt();
        for o in out.iter_mut() {
            let t = self.n as f64 / self.rate;
            let x = if self.on {
                match self.sys.method {
                    Method::Carrier => self.carrier(t, amp),
                    Method::Channel => self.channel(t, amp),
                    Method::FrameGap => self.ofdm_gap(amp),
                    Method::RepeatSeq => self.repeat(amp),
                }
            } else {
                Complex32::new(0.0, 0.0)
            };
            self.n += 1;
            *o = x * noise_amp + self.rng.cgauss(sigma);
        }
    }
}
