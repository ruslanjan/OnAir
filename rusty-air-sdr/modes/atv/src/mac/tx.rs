// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MAC television test signal (port of `mac_gen.cpp`): D2-MAC/packet or
//! D-MAC/packet over FM, as a satellite sends it.
//!
//! A loop of frames (two, 80 ms) is built once: the test card as
//! time-compressed components (3:2 luminance, 3:1 colour difference on
//! alternate lines), the duobinary data bursts with the packet multiplex
//! (companded 32 kHz sound with a tone, the service identification with the
//! channel name, dummy packets, ECM packets when scrambled), line 624
//! references and line 625 (frame sync, SDF, RDF). Pre-emphasis, 25 Hz
//! energy dispersal, FM at 13.5 MHz/V on a 40.5 Msps grid, then the radio's
//! band and the output rate. The loop plays with fresh noise, the carrier
//! offset and the FM phase carried on.
use super::proto::*;
use crate::atv::card::{Pattern, render_field};
use crate::util::{Iir1, Prng, kaiser, sinc};
use num_complex::Complex64;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

pub const SOUND_ADDRESS: u16 = 224;
pub const ECM_ADDRESS: u16 = 346;
const FM_RATE: f64 = 2.0 * CLOCK_HZ;
const PACKETS_PER_FRAME: usize = 82;

#[derive(Clone, Debug)]
pub struct MacGenConfig {
    pub variant: Variant,
    pub rate: f64,
    /// Carrier to noise in 27 MHz; >= 99: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub amp: f64,
    pub scrambled: bool,
    pub wide: bool,
    pub pattern: Pattern,
    pub name: String,
    pub network: String,
    pub country: String,
    pub tone_hz: f64,
    pub tone_dbfs: f64,
    pub loop_frames: usize,
    pub chid: u16,
    pub seed: u64,
}

impl Default for MacGenConfig {
    fn default() -> Self {
        MacGenConfig {
            variant: Variant::D2,
            rate: 20e6,
            snr_db: 30.0,
            cfo_hz: 0.0,
            amp: 0.3,
            scrambled: false,
            wide: false,
            pattern: Pattern::Card,
            name: "ONAIR TV".into(),
            network: "ONAIR SATELLITE".into(),
            country: "LITHUANIA".into(),
            tone_hz: 1000.0,
            tone_dbfs: -10.0,
            loop_frames: 2,
            chid: 0x1A2B,
            seed: 1,
        }
    }
}

fn rc(i: usize, n: usize) -> f32 {
    0.5 - 0.5 * (PI * (i as f64 + 0.5) / n as f64).cos() as f32
}

#[derive(Default)]
struct Counters {
    sound: u8,
    si: u8,
    ecm: u8,
    dummy: u8,
    dg: [u8; 2],
}

pub struct MacGen {
    pub c: MacGenConfig,
    /// The loop at 20.25 MHz, 0..1 V.
    pub bb: Vec<f32>,
    loop_: Vec<Complex32>,
    loop_rot: Complex64,
    pos: usize,
    rot: Complex64,
    rng: Prng,
    sigma: f32,
    tone: Vec<i16>,
    tone_at: usize,
}

impl MacGen {
    fn build_rf(&mut self) {
        let n = self.bb.len();
        let mut x = vec![0f32; n];
        let mut pre = pre_emphasis(CLOCK_HZ);
        for pass in 0..2 {
            for i in 0..n {
                let y = pre.run(self.bb[i] - 0.5);
                if pass == 1 {
                    x[i] = y;
                }
            }
        }
        let a = 0.5 * DISPERSAL_HZ_PP / DEV_HZ_PER_V;
        let fr = LINE_SAMPLES * LINES;
        for (i, v) in x.iter_mut().enumerate() {
            let ph = (i % fr) as f64 / fr as f64;
            *v += (a * if ph < 0.5 {
                4.0 * ph - 1.0
            } else {
                3.0 - 4.0 * ph
            }) as f32;
        }
        // x2 to 40.5 Msps, FM
        let h_n = 16;
        let mut h: Vec<f64> = (0..h_n)
            .map(|k| {
                let tau = k as f64 + 0.5;
                sinc(tau * 0.92) * 0.92 * kaiser(tau / (h_n as f64 + 0.5), 6.0)
            })
            .collect();
        let s: f64 = h.iter().map(|v| 2.0 * v).sum();
        h.iter_mut().for_each(|v| *v /= s);
        let n2 = 2 * n;
        let mut fm = vec![Complex32::new(0.0, 0.0); n2];
        let mut ph = 0f64;
        let kph = 2.0 * PI * DEV_HZ_PER_V / FM_RATE;
        for i in 0..n {
            for half in 0..2 {
                let v = if half == 0 {
                    x[i] as f64
                } else {
                    (0..h_n)
                        .map(|k| h[k] * (x[(i + n - k) % n] + x[(i + 1 + k) % n]) as f64)
                        .sum()
                };
                fm[2 * i + half] = Complex32::new(ph.cos() as f32, ph.sin() as f32);
                ph += kph * v;
            }
            if ph.abs() > 1e4 {
                ph -= (ph / (2.0 * PI)).floor() * 2.0 * PI;
            }
        }
        self.loop_rot = Complex64::from_polar(1.0, ph);
        // the radio's filter and the output rate (cyclic, the phase carried over the wrap)
        let bw = (0.96 * self.c.rate).min(36e6);
        let fcn = 0.5 * bw / FM_RATE;
        let (l, p_n) = (24usize, 256usize);
        let mut tab = vec![0f32; p_n * 2 * l];
        for p in 0..p_n {
            let frc = p as f64 / p_n as f64;
            let mut s = 0.0;
            let mut row = vec![0f64; 2 * l];
            for (t, r) in row.iter_mut().enumerate() {
                let tau = (t as f64 - (l as f64 - 1.0)) - frc;
                *r = 2.0 * fcn * sinc(2.0 * fcn * tau) * kaiser(tau / l as f64, 7.0);
                s += *r;
            }
            for t in 0..2 * l {
                tab[p * 2 * l + t] = (row[t] / s) as f32;
            }
        }
        let loop_sec = n as f64 / CLOCK_HZ;
        let m_n = (loop_sec * self.c.rate).round() as usize;
        let ratio = FM_RATE / self.c.rate;
        let rf = Complex32::new(self.loop_rot.re as f32, self.loop_rot.im as f32);
        let rb = rf.conj();
        let mut out = vec![Complex32::new(0.0, 0.0); m_n];
        let mut pw = 0f64;
        for (m, o) in out.iter_mut().enumerate() {
            let u = m as f64 * ratio;
            let j0 = u.floor() as i64;
            let p = (((u - j0 as f64) * p_n as f64 + 0.5) as usize).min(p_n - 1);
            let w = &tab[p * 2 * l..(p + 1) * 2 * l];
            let mut acc = Complex32::new(0.0, 0.0);
            for (t, wt) in w.iter().enumerate() {
                let j = j0 - (l as i64 - 1) + t as i64;
                let z = if j < 0 {
                    fm[(j + n2 as i64) as usize] * rb
                } else if j >= n2 as i64 {
                    fm[((j - n2 as i64) as usize).min(n2 - 1)] * rf
                } else {
                    fm[j as usize]
                };
                acc += z * *wt;
            }
            *o = acc;
            pw += acc.norm_sqr() as f64;
        }
        let g = (1.0 / (pw / m_n as f64 + 1e-20).sqrt()) as f32;
        out.iter_mut().for_each(|z| *z *= g);
        self.loop_ = out;
    }
}

impl Generator for MacGen {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        if self.loop_.is_empty() {
            out.iter_mut().for_each(|z| *z = Complex32::new(0.0, 0.0));
            return;
        }
        let w = Complex64::from_polar(1.0, 2.0 * PI * self.c.cfo_hz / self.c.rate);
        let a = self.c.amp as f32;
        for o in out.iter_mut() {
            let r = Complex32::new(self.rot.re as f32, self.rot.im as f32);
            *o = self.loop_[self.pos] * r * a;
            self.rot *= w;
            self.pos += 1;
            if self.pos == self.loop_.len() {
                self.pos = 0;
                self.rot *= self.loop_rot;
                self.rot /= self.rot.norm();
            }
        }
        self.rot /= self.rot.norm().max(1e-12);
        self.rng.add_noise(out, self.sigma);
    }
}

mod build_baseband;
