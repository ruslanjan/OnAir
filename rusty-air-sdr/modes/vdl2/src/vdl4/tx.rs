// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VDL Mode 4 test signal: aircraft on the channels of a list sending sync bursts (even and odd CPR positions, altitude) and DLS bursts
//! with a short text, GFSK BT 0.28 at 19.2 kbit/s (+-4.8 kHz), in Gaussian noise. SNR is the burst power over the noise in 25 kHz.

use super::proto::*;
use super::rx::{DEFAULT_CENTER, RATE, europe};
use crate::common::Rng;
use rusty_air_sdr_core::{Complex32, Generator};
use std::collections::VecDeque;
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct Options {
    pub aircraft: usize,
    pub seed: u64,
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub channels: Vec<f64>,
    pub center: f64,
    /// Seconds between the bursts of one aircraft.
    pub interval: f64,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            aircraft: 6,
            seed: 1,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            channels: europe(),
            center: DEFAULT_CENTER,
            interval: 0.3,
        }
    }
}

/// A burst sent: (time s, channel Hz, message id, address, true position and altitude for a sync burst).
pub type Sent = (f64, f64, u32, u32, Option<(f64, f64, i32)>);

struct Plane {
    addr: u32,
    lat: f64,
    lon: f64,
    vlat: f64,
    vlon: f64,
    alt: i32,
    ch: usize,
    car: f64,
    n: u64,
}

struct Ev {
    start: f64,
    bits: Vec<u8>,
    pre: Vec<f64>,
    car: f64,
}

pub struct Vdl4Gen {
    o: Options,
    rng: Rng,
    planes: Vec<Plane>,
    active: VecDeque<Ev>,
    horizon: f64,
    pos: u64,
    sigma: f32,
    pub sent: Vec<Sent>,
}

const AMP: f64 = 0.08;
const DEV: f64 = 4800.0;
const BT: f64 = 0.28;

/// erf, Abramowitz and Stegun 7.1.26 (error below 1.5e-7).
fn erf(x: f64) -> f64 {
    let s = x.signum();
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.327_591_1 * x);
    let y = 1.0
        - (((((1.061_405_429 * t - 1.453_152_027) * t) + 1.421_413_741) * t - 0.284_496_736) * t
            + 0.254_829_592)
            * t
            * (-x * x).exp();
    s * y
}

/// The integral of the Gaussian frequency pulse of one bit up to `tau` bits from its centre: 0 to 1.
fn g_int(tau: f64) -> f64 {
    let sg = (2f64.ln()).sqrt() / (2.0 * PI * BT);
    let k = 1.0 / (2f64.sqrt() * sg);
    let ierf = |x: f64| x * erf(x) + (-x * x).exp() / PI.sqrt();
    0.5 / k * (ierf((tau + 0.5) * k) - ierf((tau - 0.5) * k)) + 0.5
}

impl Vdl4Gen {
    pub fn new(o: Options) -> Vdl4Gen {
        let mut rng = Rng::new(o.seed.wrapping_mul(7919) ^ 0x4D4);
        let nch = o.channels.len().max(1);
        let planes = (0..o.aircraft.min(100))
            .map(|i| {
                let hdg = rng.range(0.0, 2.0 * PI);
                let kt = rng.range(250.0, 480.0);
                let lat = 51.4 + rng.range(-1.0, 1.0);
                Plane {
                    addr: 0x4CA2B1 + i as u32 * 0x111,
                    lat,
                    lon: -0.5 + rng.range(-1.5, 1.5),
                    vlat: kt / 3600.0 / 60.0 * hdg.cos(),
                    vlon: kt / 3600.0 / 60.0 * hdg.sin() / (lat * PI / 180.0).cos(),
                    alt: (rng.range(80.0, 400.0) as i32) * 100,
                    ch: i % nch,
                    car: rng.range(-150.0, 150.0),
                    n: 0,
                }
            })
            .collect();
        let sigma = (AMP * AMP / 10f64.powf(o.snr_db / 10.0) * RATE / 25_000.0 / 2.0).sqrt() as f32;
        Vdl4Gen {
            o,
            rng,
            planes,
            active: VecDeque::new(),
            horizon: 0.0,
            pos: 0,
            sigma,
            sent: Vec::new(),
        }
    }

    fn schedule(&mut self, until: f64) {
        let n = self.planes.len().max(1) as f64;
        while self.horizon < until {
            let slot = self.horizon;
            for i in 0..self.planes.len() {
                let t = slot + 0.05 + (i as f64 / n) * self.o.interval * 0.9;
                let p = &mut self.planes[i];
                let (lat, lon) = (p.lat + p.vlat * t, p.lon + p.vlon * t);
                let kind = p.n % 3;
                p.n += 1;
                let mut f = BurstFields {
                    autonomous: true,
                    src: 1 << 24 | p.addr,
                    burst_id: 1,
                    ..BurstFields::default()
                };
                let truth;
                if kind < 2 {
                    f.msg_id = 1;
                    f.info = sync_burst_info(lat, lon, Some(p.alt), kind == 1, 1);
                    truth = Some((lat, lon, p.alt));
                } else {
                    f.msg_id = 3;
                    f.info = dls_user_info("VDL4 TEST");
                    truth = None;
                }
                let bits = burst_line_bits(&hdlc_bits(&[pack_burst(&f)]));
                let mut pre = vec![0.0; bits.len() + 1];
                for k in 0..bits.len() {
                    pre[k + 1] = pre[k] + if bits[k] != 0 { 1.0 } else { -1.0 };
                }
                let freq = self.o.channels.get(p.ch).copied().unwrap_or(DEFAULT_CENTER);
                let car = freq - self.o.center + p.car + self.o.cfo_hz;
                self.sent.push((t, freq, f.msg_id, p.addr, truth));
                self.active.push_back(Ev {
                    start: t,
                    bits,
                    pre,
                    car,
                });
            }
            self.horizon += self.o.interval;
        }
    }

    /// The phase is the integral of the Gaussian-filtered frequency (modulation index 0.5).
    fn render(&self, e: &Ev, out: &mut [Complex32], t0: f64, dt: f64) {
        let tb = 1.0 / BIT_RATE * (1.0 + self.o.clock_ppm * 1e-6);
        let s0 = e.start - 2.0 * tb;
        let s1 = e.start + (e.bits.len() as f64 + 2.0) * tb;
        let a = ((s0 - t0) / dt).ceil().max(0.0) as usize;
        let b = (((s1 - t0) / dt).floor().max(0.0) as usize).min(out.len());
        let nb = e.bits.len() as i64;
        for (i, o) in out.iter_mut().enumerate().take(b).skip(a) {
            let t = t0 + i as f64 * dt;
            let u = (t - e.start) / tb;
            let k0 = u.floor() as i64;
            let lo = (k0 - 3).max(0);
            let hi = (k0 + 3).min(nb - 1);
            let mut sum = e.pre[(lo.max(0) as usize).min(e.bits.len())];
            for k in lo..=hi {
                sum += if e.bits[k as usize] != 0 { 1.0 } else { -1.0 } * g_int(u - k as f64 - 0.5);
            }
            let ph = 2.0 * PI * DEV / BIT_RATE * sum + 2.0 * PI * e.car * (t - e.start);
            *o += Complex32::new((AMP * ph.cos()) as f32, (AMP * ph.sin()) as f32);
        }
    }
}

impl Generator for Vdl4Gen {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        super::ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let dt = 1.0 / RATE;
        for c in out.chunks_mut(16384) {
            c.fill(Complex32::default());
            let t0 = self.pos as f64 * dt;
            let t1 = t0 + c.len() as f64 * dt;
            self.schedule(t1 + 0.05);
            let tb = 1.0 / BIT_RATE;
            for e in &self.active {
                if e.start - 2.0 * tb < t1 && e.start + (e.bits.len() as f64 + 3.0) * tb > t0 {
                    self.render(e, c, t0, dt);
                }
            }
            while self
                .active
                .front()
                .is_some_and(|e| e.start + (e.bits.len() as f64 + 3.0) * tb < t1)
            {
                self.active.pop_front();
            }
            crate::common::add_noise(c, self.sigma, &mut self.rng);
            self.pos += c.len() as u64;
        }
    }
}
