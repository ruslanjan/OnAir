// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! COSPAS-SARSAT test signal (port of `core/src/sarsat/sarsat_gen.cpp`). Nothing is transmitted; the beacons are made up.
//! An endless loop of bursts: the first-generation test beacons (160 ms carrier, then 400 bit/s Manchester, phase modulated
//! +-1.1 rad) and a second-generation burst (1 s DSSS O-QPSK at 406.050 MHz), with gaps, in white noise.

use super::{proto, sgb};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

/// One first-generation burst at `rate`: carrier, then the message, unit amplitude.
pub fn burst_samples(
    bits: &[u8],
    rate: f64,
    carrier_hz: f64,
    rate_pct: f64,
    inverted: bool,
) -> Vec<Complex32> {
    let bit_t = 1.0 / (proto::BIT_RATE * (1.0 + rate_pct / 100.0));
    let (pre, edge) = (0.160, 0.0003);
    let total = pre + bits.len() as f64 * bit_t;
    let n = ((total + 0.02) * rate).round() as usize;
    let dev = 1.1;
    let level = |half: i64| -> f64 {
        if half < 0 || half >= bits.len() as i64 * 2 {
            return 0.0;
        }
        let one = bits[(half / 2) as usize] != 0;
        let first = half % 2 == 0;
        (if one == first { 1.0 } else { -1.0 }) * if inverted { -1.0 } else { 1.0 } * dev
    };
    let mut ph = 0.0f64;
    (0..n)
        .map(|i| {
            let t = i as f64 / rate;
            let mut m = 0.0;
            let mut amp = 1.0;
            if t >= pre {
                let half_t = bit_t / 2.0;
                let u = (t - pre) / half_t;
                let h = u.floor() as i64;
                let f = (u - h as f64) * half_t;
                m = level(h);
                if f < edge / 2.0 {
                    m = level(h - 1) + (m - level(h - 1)) * (0.5 + 0.5 * (PI * f / edge).sin());
                } else if half_t - f < edge / 2.0 {
                    m += (level(h + 1) - m) * (0.5 - 0.5 * (PI * (half_t - f) / edge).sin());
                }
            }
            if t > total {
                amp = (1.0 - (t - total) / 0.0005).max(0.0);
            }
            if t < 0.0005 {
                amp = t / 0.0005;
            }
            let a = ph + m;
            ph += 2.0 * PI * carrier_hz / rate;
            if ph > PI {
                ph -= 2.0 * PI;
            } else if ph < -PI {
                ph += 2.0 * PI;
            }
            Complex32::new((amp * a.cos()) as f32, (amp * a.sin()) as f32)
        })
        .collect()
}

/// Options of the test signal.
#[derive(Clone, Debug)]
pub struct GenOptions {
    /// First-generation carrier from the dial (Hz).
    pub carrier_hz: f64,
    /// Carrier over the noise in 2.4 kHz (dB); >= 99: no noise.
    pub snr_db: f64,
    /// Bit rate error, percent.
    pub rate_pct: f64,
    pub gap_sec: f64,
    pub seed: u64,
    /// Which first-generation beacons (indices into `proto::test_beacons`), in order.
    pub first: Vec<usize>,
    /// Which second-generation beacons, played after the first-generation ones.
    pub second: Vec<usize>,
    pub inverted: bool,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            carrier_hz: 12_000.0,
            snr_db: 25.0,
            rate_pct: 0.0,
            gap_sec: 1.5,
            seed: 1,
            first: (0..5).collect(),
            second: vec![0],
            inverted: false,
        }
    }
}

pub struct SarsatGen {
    mode: ModeId,
    bursts: Vec<Vec<Complex32>>,
    gap: usize,
    pos: usize,
    idx: usize,
    amp: f32,
    sigma: f32,
    rng: Rng,
}

impl SarsatGen {
    pub fn new(mode: ModeId, rate: f64, o: &GenOptions) -> Self {
        let fg = proto::test_beacons();
        let sg = sgb::test_beacons();
        let mut bursts: Vec<Vec<Complex32>> = o
            .first
            .iter()
            .filter_map(|&i| fg.get(i))
            .map(|s| {
                burst_samples(
                    &proto::encode(s),
                    rate,
                    o.carrier_hz,
                    o.rate_pct,
                    o.inverted,
                )
            })
            .collect();
        for s in o.second.iter().filter_map(|&i| sg.get(i)) {
            bursts.push(sgb::burst_samples(
                &sgb::encode(s),
                rate,
                sgb::OFFSET_HZ,
                false,
                0.0,
            ));
        }
        if bursts.is_empty() {
            bursts.push(vec![Complex32::default(); 1]);
        }
        let (mut amp, mut sigma) = (0.45f32, 0.0f32);
        if o.snr_db < 99.0 {
            let sig_rel = (rate / (2.0 * 2400.0 * 10f64.powf(o.snr_db / 10.0))).sqrt();
            amp = (0.85 / (4.0 * sig_rel)).min(0.45) as f32;
            sigma = (sig_rel * amp as f64) as f32;
        }
        SarsatGen {
            mode,
            bursts,
            gap: (o.gap_sec.max(0.0) * rate) as usize,
            pos: 0,
            idx: 0,
            amp,
            sigma,
            rng: Rng::new(o.seed),
        }
    }
    /// Samples of one whole cycle.
    pub fn cycle_len(&self) -> usize {
        self.bursts.iter().map(|b| b.len() + self.gap).sum()
    }
}

impl Generator for SarsatGen {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for v in out.iter_mut() {
            let b = &self.bursts[self.idx];
            *v = if self.pos < b.len() {
                b[self.pos] * self.amp
            } else {
                Complex32::default()
            };
            self.pos += 1;
            if self.pos >= b.len() + self.gap {
                self.pos = 0;
                self.idx = (self.idx + 1) % self.bursts.len();
            }
        }
        self.rng.add_noise(out, self.sigma);
    }
}
