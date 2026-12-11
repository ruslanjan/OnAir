// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Test signals of the HF beacon mode: keyed carriers at known frequencies, levels and times in complex Gaussian noise,
//! with slow fading. Port of core/src/hfbeacon/hfbeacon_gen.cpp. A source is a carrier at `freq_hz` (an RF frequency;
//! the generator is "tuned" to `centre`) whose amplitude follows the keying of its kind:
//!  - Letter: the Morse of the marker letter at `unit` seconds per dot, `gap_units` between repeats;
//!  - Dashes: 2.9 s dashes, one per 3 s step of the 27 s ladder (step `dash_idx`, the cycle starting at `cycle0`);
//!  - Ncdxf: the callsign at 22 wpm from 0.1 s into the 10 s slot, then four 1 s dashes from `t4` (0, -10, -20, -30 dB);
//!  - Carrier: steady.
//!
//! `snr100_db` is the SNR in 100 Hz of the key-down carrier (the 100 W dash of an NCDXF beacon) before fading.

use super::list::{NCDXF_BEACONS, NCDXF_CALL, NCDXF_CYCLE_SEC, NCDXF_SLOT_SEC};
use crate::common::{Rng, morse_pattern};
use rusty_air_sdr_core::Complex32;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SrcKind {
    #[default]
    Carrier,
    Letter,
    Dashes,
    Ncdxf,
}

#[derive(Debug, Clone)]
pub struct GenSrc {
    pub kind: SrcKind,
    pub freq_hz: f64,
    pub snr100_db: f64,
    pub letter: char,
    pub unit: f64,
    pub gap_units: f64,
    pub dash_idx: i32,
    pub cycle0: f64,
    pub ncdxf_idx: i32,
    pub band: i32,
    pub t4: f64,
    pub dash_gap: f64,
    pub fade_depth_db: f64,
    pub fade_period_sec: f64,
    /// Active window, UTC seconds.
    pub from: f64,
    pub to: f64,
}

impl Default for GenSrc {
    fn default() -> Self {
        GenSrc {
            kind: SrcKind::Carrier,
            freq_hz: 0.0,
            snr100_db: 20.0,
            letter: 'D',
            unit: 0.08,
            gap_units: 7.0,
            dash_idx: 0,
            cycle0: 0.0,
            ncdxf_idx: 0,
            band: 0,
            t4: 4.4,
            dash_gap: 0.0,
            fade_depth_db: 0.0,
            fade_period_sec: 20.0,
            from: -1e30,
            to: 1e30,
        }
    }
}

struct Src {
    s: GenSrc,
    ph: Complex32,
    rot: Complex32,
    amp: f64,
    pat: Vec<(bool, f64)>,
    pat_len: f64,
}

/// The generator.
pub struct Gen {
    rate: f64,
    centre: f64,
    t: f64,
    var: f64,
    rng: Rng,
    noise: bool,
    src: Vec<Src>,
}

impl Gen {
    pub fn new(rate: f64, centre: f64, start_utc: f64, noise_var: f64, seed: u64) -> Gen {
        Gen {
            rate: rate.max(1.0),
            centre,
            t: start_utc,
            var: noise_var.max(0.0),
            rng: Rng::new(seed),
            noise: true,
            src: Vec::new(),
        }
    }
    /// false: the beacons only; the levels stay as if the noise were there.
    pub fn set_noise(&mut self, on: bool) {
        self.noise = on;
    }
    pub fn utc(&self) -> f64 {
        self.t
    }

    pub fn add(&mut self, s: GenSrc) {
        let amp = (10f64.powf(s.snr100_db / 10.0) * self.var * 100.0 / self.rate).sqrt();
        let mut pat = Vec::new();
        let mut pat_len = 0.0;
        match s.kind {
            SrcKind::Letter => {
                morse_pattern(&s.letter.to_string(), s.unit, &mut pat);
                if let Some(l) = pat.last_mut() {
                    l.1 = s.gap_units * s.unit;
                }
            }
            SrcKind::Ncdxf => {
                let idx = s.ncdxf_idx.rem_euclid(NCDXF_BEACONS) as usize;
                morse_pattern(NCDXF_CALL[idx], 60.0 / (50.0 * 22.0), &mut pat);
            }
            _ => {}
        }
        for e in &pat {
            pat_len += e.1;
        }
        let w = std::f64::consts::TAU * (s.freq_hz - self.centre) / self.rate;
        self.src.push(Src {
            s,
            ph: Complex32::new(1.0, 0.0),
            rot: Complex32::new(w.cos() as f32, w.sin() as f32),
            amp,
            pat,
            pat_len,
        });
    }

    fn walk(pat: &[(bool, f64)], mut q: f64) -> f64 {
        for e in pat {
            if q < e.1 {
                return if e.0 { 1.0 } else { 0.0 };
            }
            q -= e.1;
        }
        0.0
    }

    fn envelope(x: &Src, t: f64) -> f64 {
        let s = &x.s;
        if t < s.from || t > s.to {
            return 0.0;
        }
        let mut a = 0.0;
        match s.kind {
            SrcKind::Carrier => a = 1.0,
            SrcKind::Letter => {
                if x.pat_len > 0.0 {
                    let tm = (t - if s.from > -1e29 { s.from } else { 0.0 }).rem_euclid(x.pat_len);
                    a = Self::walk(&x.pat, tm);
                }
            }
            SrcKind::Dashes => {
                let c = (t - s.cycle0).rem_euclid(27.0);
                let k = 3.0 * s.dash_idx as f64;
                let on0 = c >= k && c < k + 2.9;
                let on1 = s.dash_idx == 0 && (3.0..5.9).contains(&c);
                a = if on0 || on1 { 1.0 } else { 0.0 };
            }
            SrcKind::Ncdxf => {
                let m = t.rem_euclid(NCDXF_CYCLE_SEC);
                let slot = (m / NCDXF_SLOT_SEC) as i32;
                if slot == (s.ncdxf_idx + s.band).rem_euclid(NCDXF_BEACONS) {
                    let tau = m - slot as f64 * NCDXF_SLOT_SEC;
                    if tau >= s.t4 {
                        for k in 0..4 {
                            let k0 = s.t4 + k as f64;
                            if tau >= k0 && tau < k0 + 1.0 - s.dash_gap {
                                a = 10f64.powf(-(k as f64) * 10.0 / 20.0);
                            }
                        }
                    } else if tau >= 0.1 {
                        a = Self::walk(&x.pat, tau - 0.1);
                    }
                }
            }
        }
        if s.fade_depth_db > 0.0 && s.fade_period_sec > 0.0 {
            a *= 10f64.powf(
                -s.fade_depth_db / 20.0
                    * (0.5 - 0.5 * (std::f64::consts::TAU * t / s.fade_period_sec).cos()),
            );
        }
        a
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        let sg = (self.var / 2.0).sqrt();
        let dt = 1.0 / self.rate;
        if self.noise {
            for v in out.iter_mut() {
                let re = sg * self.rng.gauss();
                let im = sg * self.rng.gauss();
                *v = Complex32::new(re as f32, im as f32);
            }
        } else {
            out.fill(Complex32::default());
        }
        const BLK: usize = 64;
        let n = out.len();
        for x in &mut self.src {
            let mut t = self.t;
            let mut i = 0;
            while i < n {
                let m = BLK.min(n - i);
                let a = (x.amp * Self::envelope(x, t + 0.5 * BLK as f64 * dt)) as f32;
                let mut ph = x.ph;
                if a > 0.0 {
                    for v in &mut out[i..i + m] {
                        *v += ph * a;
                        ph *= x.rot;
                    }
                } else {
                    ph *= x.rot.powu(m as u32);
                }
                let r = ph.norm();
                x.ph = if r > 0.0 && r.is_finite() {
                    ph / r
                } else {
                    Complex32::new(1.0, 0.0)
                };
                t += m as f64 * dt;
                i += m;
            }
        }
        self.t += n as f64 * dt;
    }
}
