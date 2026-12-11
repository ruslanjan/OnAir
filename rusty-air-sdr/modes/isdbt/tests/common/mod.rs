// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test helpers: deterministic noise, carrier and clock offsets, and the bit-exact check of the counting packets.

#![allow(dead_code)]

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_isdbt::isdbt::demod::LayerPacket;
use rusty_air_sdr_mode_isdbt::isdbt::resample::TrackingResampler;
use rusty_air_sdr_mode_isdbt::isdbt::tx::{check_counting_packet, counting_packet};

/// xorshift64* with Box-Muller.
pub struct Noise {
    s: u64,
}

impl Noise {
    pub fn new(seed: u64) -> Noise {
        Noise {
            s: seed.wrapping_mul(0x9E3779B97F4A7C15) | 1,
        }
    }
    fn u(&mut self) -> f64 {
        self.s ^= self.s >> 12;
        self.s ^= self.s << 25;
        self.s ^= self.s >> 27;
        ((self.s.wrapping_mul(0x2545F4914F6CDD1D) >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> (f64, f64) {
        let r = (-2.0 * self.u().ln()).sqrt();
        let a = 2.0 * std::f64::consts::PI * self.u();
        (r * a.cos(), r * a.sin())
    }
}

/// Adds white noise for `snr_db` (signal of unit power over the whole band), a carrier offset `cfo_hz` at `rate`.
pub fn impair(
    x: &mut [Complex32],
    rate: f64,
    snr_db: f64,
    cfo_hz: f64,
    noise: &mut Noise,
    phase: &mut f64,
) {
    let sigma = (10f64.powf(-snr_db / 10.0) / 2.0).sqrt();
    let w = 2.0 * std::f64::consts::PI * cfo_hz / rate;
    for v in x.iter_mut() {
        let (c, s) = (phase.cos() as f32, phase.sin() as f32);
        *v *= Complex32::new(c, s);
        *phase = (*phase + w) % (2.0 * std::f64::consts::PI);
        if snr_db < 200.0 {
            let (a, b) = noise.gauss();
            *v += Complex32::new((a * sigma) as f32, (b * sigma) as f32);
        }
    }
}

/// A clock offset: the transmitter's clock runs `ppm` fast.
pub fn clock(rate: f64, ppm: f64) -> TrackingResampler {
    let mut r = TrackingResampler::default();
    r.configure(rate * (1.0 + ppm * 1e-6), rate);
    r
}

/// Per layer: (good packets, first counter, all good packets bit-exact and consecutive, failed after the first good).
#[derive(Debug, Default, Clone, Copy)]
pub struct Check {
    pub good: usize,
    pub bad_after: usize,
    pub exact: bool,
    pub first: Option<u32>,
}

pub fn check(pk: &[LayerPacket], seed: u32) -> [Check; 3] {
    let mut c = [Check {
        exact: true,
        ..Check::default()
    }; 3];
    let mut next = [None::<u32>; 3];
    for p in pk {
        let l = p.layer;
        if !p.ok {
            if next[l].is_some() {
                c[l].bad_after += 1;
                next[l] = next[l].map(|n| n + 1);
            }
            continue;
        }
        let Some((ll, cnt)) = check_counting_packet(&p.data) else {
            c[l].exact = false;
            continue;
        };
        let mut want = [0u8; 188];
        counting_packet(ll, cnt, seed, &mut want);
        if ll != l || want != p.data {
            c[l].exact = false;
        }
        if let Some(n) = next[l]
            && n != cnt
        {
            c[l].exact = false;
        }
        if c[l].first.is_none() {
            c[l].first = Some(cnt);
        }
        next[l] = Some(cnt + 1);
        c[l].good += 1;
    }
    c
}
