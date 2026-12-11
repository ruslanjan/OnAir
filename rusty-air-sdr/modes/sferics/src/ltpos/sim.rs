// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Lightning position simulation: strikes at known positions and times, rendered as the IQ each station's radio
//! would deliver (propagation delay in fractional samples, its sample clock error, its noise, optionally a
//! common-view MSK reference), and the mode's test signal (one station's view). Port of ltpos_gen.cpp.

use super::solve::{PropModel, geodesic_m, propagation_s};
use super::time::RefTx;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug)]
pub struct SimStrike {
    pub lat: f64,
    pub lon: f64,
    /// True time of the discharge, seconds from the scene's origin.
    pub t_s: f64,
    /// Peak amplitude at 100 km; it falls as 1 / distance.
    pub amp_at_100km: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct SimStation {
    pub lat: f64,
    pub lon: f64,
    /// True time of sample 0.
    pub start_s: f64,
    /// Sample clock error (+ = fast).
    pub ppm: f64,
    pub cfo_hz: f64,
    pub noise_rms: f64,
    /// Amplitude of the reference here (0: none).
    pub ref_amp: f64,
    pub ref_offset_hz: f64,
}

impl Default for SimStation {
    fn default() -> Self {
        SimStation {
            lat: 0.0,
            lon: 0.0,
            start_s: 0.0,
            ppm: 0.0,
            cfo_hz: 0.0,
            noise_rms: 0.01,
            ref_amp: 0.0,
            ref_offset_hz: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct MskState {
    k: i64,
    theta: f64,
    init: bool,
}

#[derive(Clone, Debug)]
pub struct SimScene {
    pub strikes: Vec<SimStrike>,
    pub pm: PropModel,
    pub tau_us: f64,
    pub rise_us: f64,
    pub osc_hz: f64,
    pub max_amp: f64,
    /// The reference transmitter (baud 0: none).
    pub reference: RefTx,
    /// Its symbol boundaries: ref_epoch_s + k T (true time).
    pub ref_epoch_s: f64,
    pub ref_seed: u32,
}

impl Default for SimScene {
    fn default() -> Self {
        SimScene {
            strikes: Vec::new(),
            pm: PropModel::default(),
            tau_us: 60.0,
            rise_us: 12.0,
            osc_hz: 25e3,
            max_amp: 0.9,
            reference: RefTx::default(),
            ref_epoch_s: 0.0011,
            ref_seed: 7,
        }
    }
}

fn bit_of(k: i64, seed: u32) -> i32 {
    let mut z = (k as u64)
        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
        .wrapping_add((seed as u64).wrapping_mul(0xBF58_476D_1CE4_E5B9));
    z ^= z >> 31;
    z = z.wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 29;
    if z & 1 == 1 { 1 } else { -1 }
}

pub fn sim_arrival_s(sc: &SimScene, k: &SimStrike, st: &SimStation) -> f64 {
    k.t_s + propagation_s(&sc.pm, geodesic_m(k.lat, k.lon, st.lat, st.lon).0)
}
pub fn sim_sample_time(st: &SimStation, true_s: f64) -> f64 {
    (true_s - st.start_s) * (1.0 + st.ppm * 1e-6)
}
pub fn sim_true_time(st: &SimStation, sample_s: f64) -> f64 {
    st.start_s + sample_s / (1.0 + st.ppm * 1e-6)
}

/// out.len() samples of the station's radio from sample index `first` (render a long scene in pieces; pass the
/// same MskState and Rng along).
pub fn sim_render(
    sc: &SimScene,
    st: &SimStation,
    rate: f64,
    first: u64,
    out: &mut [Complex32],
    msk: &mut MskState,
    rng: &mut Rng,
) {
    let n = out.len();
    for o in out.iter_mut() {
        *o = rng.cgauss(st.noise_rms);
    }
    let tau = sc.tau_us * 1e-6;
    let rise = sc.rise_us * 1e-6;
    for (si, k) in sc.strikes.iter().enumerate() {
        let d = geodesic_m(k.lat, k.lon, st.lat, st.lon).0.max(1e3);
        let amp = sc.max_amp.min(k.amp_at_100km * 100e3 / d);
        let ta = sim_arrival_s(sc, k, st);
        let s0 = sim_sample_time(st, ta) * rate;
        let len = (rise + 8.0 * tau) * rate * (1.0 + st.ppm * 1e-6) + 2.0;
        let ph0 = 2.0 * PI * (0.618_033_988_7 * (si + 1) as f64 * 7.0).fract();
        let a = (first as i64).max(s0.ceil() as i64);
        let b = ((first + n as u64) as i64).min((s0 + len).ceil() as i64);
        for m in a..b {
            let u = sim_true_time(st, m as f64 / rate) - ta;
            if u < 0.0 {
                continue;
            }
            let env = if u < rise {
                0.5 * (1.0 - (PI * u / rise).cos())
            } else {
                (-(u - rise) / tau).exp()
            };
            let ph = ph0 + 2.0 * PI * sc.osc_hz * u;
            out[(m - first as i64) as usize] +=
                Complex32::new((amp * env * ph.cos()) as f32, (amp * env * ph.sin()) as f32);
        }
    }
    if st.ref_amp > 0.0 && sc.reference.baud > 0.0 {
        let t_sym = 1.0 / sc.reference.baud;
        let delay = propagation_s(
            &sc.pm,
            geodesic_m(sc.reference.lat, sc.reference.lon, st.lat, st.lon).0,
        );
        for (i, o) in out.iter_mut().enumerate() {
            let t = sim_true_time(st, (first + i as u64) as f64 / rate);
            let tp = t - delay - sc.ref_epoch_s;
            let k = (tp / t_sym).floor() as i64;
            if !msk.init {
                msk.k = k;
                msk.theta = 0.0;
                msk.init = true;
            }
            while msk.k < k {
                msk.theta += bit_of(msk.k, sc.ref_seed) as f64 * PI / 2.0;
                msk.k += 1;
            }
            let u = tp - k as f64 * t_sym;
            let ph = msk.theta
                + bit_of(k, sc.ref_seed) as f64 * PI * u / (2.0 * t_sym)
                + 2.0 * PI * ((st.ref_offset_hz + st.cfo_hz) * t).fract();
            *o += Complex32::new(
                (st.ref_amp * ph.cos()) as f32,
                (st.ref_amp * ph.sin()) as f32,
            );
        }
        msk.theta %= 2.0 * PI;
    }
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    /// Signal to noise: the noise rms is 0.01 at 30 dB.
    pub snr_db: f64,
    pub ppm: f64,
    pub cfo_hz: f64,
    pub strikes_per_s: f64,
    /// An MSK reference at this offset (Hz from the centre); None: no reference.
    pub ref_offset_hz: Option<f64>,
    pub seed: u64,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            snr_db: 30.0,
            ppm: 0.0,
            cfo_hz: 0.0,
            strikes_per_s: 2.0,
            ref_offset_hz: None,
            seed: 23,
        }
    }
}

/// The mode's test signal: one station (52.5 N, 13.4 E) hearing strikes within a few hundred kilometres.
pub struct LtposGen {
    rate: f64,
    c: GenConfig,
    rng: Rng,
    noise: Rng,
    pub sc: SimScene,
    pub st: SimStation,
    msk: MskState,
    pos: u64,
    next_t: f64,
    buf: Vec<Complex32>,
    /// Every strike placed: (its arrival as this station's sample time, s; its peak SNR here, dB).
    pub truth: Vec<(f64, f64)>,
}

impl LtposGen {
    pub fn new(rate: f64, c: GenConfig) -> LtposGen {
        let rate = if rate.is_finite() && rate >= 10_000.0 {
            rate
        } else {
            super::RATE
        };
        let mut st = SimStation {
            lat: 52.5,
            lon: 13.4,
            noise_rms: 0.01 * 10f64.powf(-(c.snr_db.clamp(0.0, 60.0) - 30.0) / 20.0),
            ppm: c.ppm,
            cfo_hz: c.cfo_hz,
            ..Default::default()
        };
        if let Some(off) = c.ref_offset_hz {
            st.ref_amp = 0.05;
            st.ref_offset_hz = if off.abs() > rate / 2.5 {
                rate / 4.0
            } else {
                off
            };
        }
        let sc = SimScene {
            reference: RefTx {
                id: 250,
                name: "test reference".into(),
                freq_hz: 0.0,
                baud: 200.0,
                lat: 52.0,
                lon: 10.0,
            },
            osc_hz: (rate / 8.0).min(25e3),
            ..Default::default()
        };
        LtposGen {
            rate,
            rng: Rng::new(c.seed),
            noise: Rng::new(c.seed ^ 0x5555),
            c,
            sc,
            st,
            msk: MskState::default(),
            pos: 0,
            next_t: 0.3,
            buf: Vec::new(),
            truth: Vec::new(),
        }
    }

    fn plan(&mut self, until: f64) {
        let per_s = if self.c.strikes_per_s > 0.0 {
            self.c.strikes_per_s
        } else {
            2.0
        };
        while self.next_t < until {
            let k = SimStrike {
                t_s: self.next_t,
                lat: self.st.lat + (self.rng.uni() - 0.5) * 6.0,
                lon: self.st.lon + (self.rng.uni() - 0.5) * 8.0,
                amp_at_100km: 0.3 + 0.5 * self.rng.uni(),
            };
            let d = geodesic_m(k.lat, k.lon, self.st.lat, self.st.lon)
                .0
                .max(1e3);
            let amp = self.sc.max_amp.min(k.amp_at_100km * 100e3 / d);
            self.truth.push((
                sim_sample_time(&self.st, sim_arrival_s(&self.sc, &k, &self.st)),
                20.0 * (amp / self.st.noise_rms).log10(),
            ));
            self.sc.strikes.push(k);
            // at least 20 ms apart, so each is its own detection after the 1 ms merge
            self.next_t += self.rng.exp(per_s).max(0.02);
        }
    }
}

impl Generator for LtposGen {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        super::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut done = 0;
        let chunk_max = ((self.rate * 0.1) as usize).max(1);
        while done < out.len() {
            let chunk = chunk_max.min(out.len() - done);
            self.plan((self.pos + chunk as u64) as f64 / self.rate + 0.01);
            self.buf.resize(chunk, Complex32::default());
            sim_render(
                &self.sc,
                &self.st,
                self.rate,
                self.pos,
                &mut self.buf,
                &mut self.msk,
                &mut self.noise,
            );
            out[done..done + chunk].copy_from_slice(&self.buf);
            self.pos += chunk as u64;
            done += chunk;
            let now = self.pos as f64 / self.rate;
            self.sc.strikes.retain(|k| k.t_s >= now - 0.05);
        }
    }
}
