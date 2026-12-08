// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Orbcomm test transmitter (port of `core/src/orbcomm/orbcomm_gen.cpp`): one or two subscriber downlinks (SDPSK,
//! RRC 0.4) with Doppler (fixed or a ramp), symbol clock offset, noise and packets with a broken checksum.

use super::*;
use crate::common::Rng;
use onair_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

const SPAN: i64 = 6; // pulse half length, symbols
const TAB: usize = 512; // table points per symbol

fn rrc(t: f64) -> f64 {
    let a = ROLL_OFF;
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    if (t.abs() - 1.0 / (4.0 * a)).abs() < 1e-9 {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos());
    }
    ((PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos())
        / (PI * t * (1.0 - 16.0 * a * a * t * t))
}

pub(crate) fn rrc_at(t: f64) -> f64 {
    rrc(t)
}

/// One downlink of the test signal.
#[derive(Clone, Debug)]
pub struct GenChannel {
    /// Nominal carrier against the centre, Hz.
    pub offset_hz: f64,
    pub sat_id: u8,
    /// Fixed Doppler, or the start of the ramp.
    pub doppler_hz: f64,
    /// Ramp end (when `ramp_sec` > 0): a triangle start -> end -> start, one leg per `ramp_sec`.
    pub doppler_end_hz: f64,
    pub ramp_sec: f64,
    /// The satellite's orbit (circular, 775 km, 45 degrees).
    pub raan_deg: f64,
    pub phase_deg: f64,
}

#[derive(Clone, Debug)]
pub struct SignalConfig {
    pub sample_rate: f64,
    pub ch: [GenChannel; 2],
    pub channels: usize,
    /// Es/N0 of each downlink.
    pub snr_db: f64,
    pub clock_ppm: f64,
    /// Share of the packets sent with a broken checksum.
    pub bad_fraction: f64,
    /// Rms of the whole output.
    pub amplitude: f64,
    pub seed: u64,
    /// Signal time of the first sample (orbit and ephemeris clock).
    pub start_sec: f64,
}

impl Default for SignalConfig {
    /// The built-in test signal: two downlinks 50 kHz apart with a fixed Doppler.
    fn default() -> Self {
        SignalConfig {
            sample_rate: 1e6,
            ch: [
                GenChannel {
                    offset_hz: -25e3,
                    sat_id: 23,
                    doppler_hz: 1200.0,
                    doppler_end_hz: 4000.0,
                    ramp_sec: 0.0,
                    raan_deg: 20.0,
                    phase_deg: 40.0,
                },
                GenChannel {
                    offset_hz: 25e3,
                    sat_id: 41,
                    doppler_hz: -2100.0,
                    doppler_end_hz: -3000.0,
                    ramp_sec: 0.0,
                    raan_deg: 80.0,
                    phase_deg: 200.0,
                },
            ],
            channels: 2,
            snr_db: 20.0,
            clock_ppm: 0.0,
            bad_fraction: 0.0,
            amplitude: 0.2,
            seed: 1,
            start_sec: 600.0,
        }
    }
}

/// The satellite's earth fixed position (km) and argument of latitude (degrees) at time `t` (s) for the generator's orbit.
pub fn gen_orbit(c: &GenChannel, t: f64) -> (f64, f64, f64, f64) {
    let r = 6378.137 + 775.0;
    let mu: f64 = 398_600.441_8;
    let we = 7.292_115_9e-5;
    let inc = 45f64.to_radians();
    let period = 2.0 * PI * (r * r * r / mu).sqrt();
    let u = c.phase_deg.to_radians() + 2.0 * PI * t / period;
    let o = c.raan_deg.to_radians();
    let xi = r * (u.cos() * o.cos() - u.sin() * inc.cos() * o.sin());
    let yi = r * (u.cos() * o.sin() + u.sin() * inc.cos() * o.cos());
    let zi = r * u.sin() * inc.sin();
    let th = we * t;
    (
        th.cos() * xi + th.sin() * yi,
        -th.sin() * xi + th.cos() * yi,
        zi,
        u.to_degrees().rem_euclid(360.0),
    )
}

#[derive(Default)]
struct Ch {
    sym: VecDeque<Complex32>,
    base: i64,
    next: i64,
    phase: f64,
    carrier: f64,
    bits: VecDeque<u8>,
    frame: u32,
    msg_id: u32,
    sent: u64,
    broken: u64,
}

pub struct OrbcommGen {
    c: SignalConfig,
    ch: [Ch; 2],
    tab: Vec<f32>,
    rs: f64,
    gain: f64,
    sigma: f64,
    n: u64,
    rng: Rng,
}

impl OrbcommGen {
    pub fn new(c: SignalConfig) -> OrbcommGen {
        let mut c = c;
        c.channels = c.channels.clamp(1, 2);
        if !(c.sample_rate.is_finite() && c.sample_rate >= 20e3) {
            c.sample_rate = 1e6;
        }
        let tab: Vec<f32> = (0..(2 * SPAN as usize * TAB + 2))
            .map(|i| rrc(i as f64 / TAB as f64 - SPAN as f64) as f32)
            .collect();
        let sps = c.sample_rate / SYMBOL_RATE;
        let sigma = (sps / 10f64.powf(c.snr_db / 10.0) / 2.0).sqrt();
        let gain = c.amplitude / (c.channels as f64 + 2.0 * sigma * sigma).sqrt();
        let mut ch: [Ch; 2] = Default::default();
        for (i, h) in ch.iter_mut().enumerate() {
            h.frame = ((c.seed * 17 + i as u64 * 101) & 255) as u32;
            h.msg_id = ((c.seed * 7 + i as u64 * 50) & 255) as u32;
        }
        OrbcommGen {
            rs: SYMBOL_RATE * (1.0 + c.clock_ppm * 1e-6),
            rng: Rng::new(c.seed),
            c,
            ch,
            tab,
            gain,
            sigma,
            n: 0,
        }
    }

    pub fn config(&self) -> &SignalConfig {
        &self.c
    }
    pub fn packets_sent(&self, ch: usize) -> u64 {
        self.ch[ch & 1].sent
    }
    pub fn packets_broken(&self, ch: usize) -> u64 {
        self.ch[ch & 1].broken
    }
    /// The Doppler channel `ch` carries at signal time `t` (s since the first sample).
    pub fn doppler_at(&self, ch: usize, t: f64) -> f64 {
        let g = &self.c.ch[ch & 1];
        if g.ramp_sec <= 0.0 {
            return g.doppler_hz;
        }
        let ph = t.rem_euclid(2.0 * g.ramp_sec);
        let k = if ph < g.ramp_sec {
            ph / g.ramp_sec
        } else {
            2.0 - ph / g.ramp_sec
        };
        g.doppler_hz + (g.doppler_end_hz - g.doppler_hz) * k
    }

    fn frame_bits(&mut self, k: usize, t_sig: f64) {
        let g = self.c.ch[k].clone();
        let t = self.c.start_sec + t_sig;
        let (x, y, z, al) = gen_orbit(&g, t);
        let c = &mut self.ch[k];
        let msg = format!("TEST {:04} FROM SAT {} HELLO", c.msg_id & 0xFFFF, g.sat_id);
        let mb = msg.as_bytes();
        let parts = mb.len().div_ceil(7);
        let mut f = [[0u8; PKT_BYTES]; FRAME_PKTS];
        for (kk, p) in f.iter_mut().enumerate() {
            match kk {
                0 => {
                    p[..3].copy_from_slice(&SYNC);
                    p[3] = g.sat_id;
                    p[4] = c.frame as u8;
                }
                1 => {
                    p[0] = 0x1F;
                    pack_ephemeris(p, x, y, z, t.rem_euclid(3600.0) as u32);
                }
                2 => {
                    p[0] = 0x1C;
                    p[1] = 2;
                    put_u16(p, 2, 100 + u32::from(g.sat_id));
                    put_u16(p, 4, 115 + u32::from(g.sat_id));
                }
                3 => {
                    p[0] = 0x1B;
                    p[1] = 3;
                    put_u16(p, 2, 200 + u32::from(g.sat_id));
                    put_u16(p, 4, 210 + u32::from(g.sat_id));
                    put_u16(p, 6, 220 + u32::from(g.sat_id));
                }
                4 => {
                    p[0] = 0x1D;
                    p[1] = 7;
                    p[2] = 0x81;
                }
                5 if c.frame.is_multiple_of(4) => {
                    p[0] = 0x22;
                    p[1] = g.sat_id;
                    let r = 6378.137 + 775.0;
                    let period = 2.0 * PI * (r * r * r / 398_600.441_8f64).sqrt() / 60.0;
                    put_u16(p, 2, 4500);
                    put_u16(p, 4, (g.raan_deg.rem_euclid(360.0) * 100.0).round() as u32);
                    put_u16(p, 6, (al.rem_euclid(360.0) * 100.0).round() as u32);
                    put_u16(p, 8, (period * 100.0).round() as u32);
                }
                _ if kk >= 6 && kk < 6 + parts => {
                    let part = kk - 6;
                    p[0] = 0x1A;
                    p[1] = c.msg_id as u8;
                    p[2] = part as u8 | if part == parts - 1 { 0x80 } else { 0 };
                    for i in 0..7 {
                        p[3 + i] = mb.get(part * 7 + i).copied().unwrap_or(b' ');
                    }
                }
                _ => {
                    p[0] = 0x1E;
                    for i in 1..10 {
                        p[i] = 0x55 ^ i as u8;
                    }
                }
            }
            fletcher_set(p);
            c.sent += 1;
            if kk > 0 && self.c.bad_fraction > 0.0 && self.rng.uniform() < self.c.bad_fraction {
                let byte = 1 + (self.rng.uniform() * 11.0) as usize % 11;
                let bit = (self.rng.uniform() * 8.0) as u32 & 7;
                p[byte] ^= 1 << bit;
                c.broken += 1;
            }
        }
        for p in &f {
            for &b in p {
                for i in 0..8 {
                    c.bits.push_back((b >> i) & 1);
                }
            }
        }
        c.frame = (c.frame + 1) & 255;
        c.msg_id = (c.msg_id + 1) & 255;
    }

    fn symbol(&mut self, k: usize) -> Complex32 {
        if self.ch[k].bits.is_empty() {
            let t = self.ch[k].next as f64 / self.rs;
            self.frame_bits(k, t);
        }
        let c = &mut self.ch[k];
        let b = c.bits.pop_front().unwrap_or(0);
        c.phase += if b != 0 { PI / 2.0 } else { -PI / 2.0 };
        c.phase = c.phase.rem_euclid(2.0 * PI);
        c.next += 1;
        Complex32::new(c.phase.cos() as f32, c.phase.sin() as f32)
    }
}

impl Generator for OrbcommGen {
    fn mode(&self) -> ModeId {
        ModeId("orbcomm")
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let fs = self.c.sample_rate;
        for o in out.iter_mut() {
            let t = self.n as f64 / fs;
            let mut acc = Complex32::new(0.0, 0.0);
            for k in 0..self.c.channels {
                let u = t * self.rs;
                let lo = u.floor() as i64 - SPAN + 1;
                let hi = u.floor() as i64 + SPAN;
                while self.ch[k].next <= hi {
                    let s = self.symbol(k);
                    self.ch[k].sym.push_back(s);
                }
                let c = &mut self.ch[k];
                while c.base < lo - 1 && !c.sym.is_empty() {
                    c.sym.pop_front();
                    c.base += 1;
                }
                let mut v = Complex32::new(0.0, 0.0);
                for m in lo.max(c.base)..=hi {
                    let d = (u - m as f64 + SPAN as f64) * TAB as f64;
                    let j = d as usize;
                    if d < 0.0 || j + 1 >= self.tab.len() {
                        continue;
                    }
                    let fr = (d - j as f64) as f32;
                    if let Some(s) = c.sym.get((m - c.base) as usize) {
                        v += s * (self.tab[j] + fr * (self.tab[j + 1] - self.tab[j]));
                    }
                }
                let dop = self.doppler_at(k, t);
                let c = &mut self.ch[k];
                c.carrier += 2.0 * PI * (self.c.ch[k].offset_hz + dop) / fs;
                c.carrier = (c.carrier + PI).rem_euclid(2.0 * PI) - PI;
                acc += v * Complex32::new(c.carrier.cos() as f32, c.carrier.sin() as f32);
            }
            acc += Complex32::new(self.rng.gauss() as f32, self.rng.gauss() as f32)
                * self.sigma as f32;
            *o = acc * self.gain as f32;
            self.n += 1;
        }
    }
}
