// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ADS-L test signal (a port of the C++ scene): four aircraft circling the reference point, sending Traffic on the M-band (and one on the
//! O-band LDR channel), a Status packet every 5 s and a Reed-Solomon coded ground uplink on the O-band HDR channel every 3 s.
//!
//! SNR is the power of a burst over the noise power in 200 kHz.

use super::proto::*;
use super::rx::{DEFAULT_CENTER, RATE};
use crate::common::Rng;
use rusty_air_sdr_core::{Complex32, Generator};
use std::collections::VecDeque;
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct Options {
    pub seed: u64,
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    /// What the capture is tuned to.
    pub center: f64,
    pub lat0: f64,
    pub lon0: f64,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            seed: 9,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            center: DEFAULT_CENTER,
            lat0: 54.70,
            lon0: 25.30,
        }
    }
}

/// A packet sent: (time s, band, payload type, address).
pub type Sent = (f64, Band, u8, u32);

struct Burst {
    start: i64,
    band: Band,
    s: Vec<Complex32>,
}

pub struct AdslGen {
    o: Options,
    rng: Rng,
    amp: f32,
    sigma: f32,
    pos: i64,
    scheduled_to: i64,
    bursts: VecDeque<Burst>,
    pub sent: Vec<Sent>,
}

/// One GFSK burst at `rate` (the C++ adslBurst): Gaussian-filtered NRZ chips, integrated to phase, 4 us ramps.
pub fn burst(band: Band, net: &[u8], rate: f64, clock_ppm: f64, cfo_hz: f64) -> Vec<Complex32> {
    let chips = frame_chips(band, net, None);
    let tchip = (1.0 + clock_ppm * 1e-6) / band.chip_rate();
    let sigma = 0.1325 / band.bt() * tchip;
    let n = ((chips.len() + 6) as f64 * tchip * rate) as usize;
    let lead = 3.0;
    let fr: Vec<f32> = (0..n)
        .map(|i| {
            let t = i as f64 / rate / tchip - lead;
            let c = (t.floor() as i64).clamp(0, chips.len() as i64 - 1) as usize;
            if chips[c] != 0 { 1.0 } else { -1.0 }
        })
        .collect();
    let half = (3.0 * sigma * rate).ceil() as i64;
    let mut g: Vec<f64> = (-half..=half)
        .map(|k| {
            let x = k as f64 / rate / sigma;
            (-0.5 * x * x).exp()
        })
        .collect();
    let gs: f64 = g.iter().sum();
    g.iter_mut().for_each(|v| *v /= gs);
    let mut out = Vec::with_capacity(n);
    let mut ph = 0.0f64;
    for i in 0..n as i64 {
        let mut s = 0.0;
        for k in -half..=half {
            let j = (i + k).clamp(0, n as i64 - 1) as usize;
            s += g[(k + half) as usize] * fr[j] as f64;
        }
        ph += 2.0 * PI * (band.deviation() * s + cfo_hz) / rate;
        out.push(Complex32::new(ph.cos() as f32, ph.sin() as f32));
    }
    let ramp = (n / 2).min((rate * 4e-6) as usize + 1);
    for i in 0..ramp {
        let a = i as f32 / ramp as f32;
        out[i] *= a;
        out[n - 1 - i] *= a;
    }
    out
}

impl AdslGen {
    pub fn new(o: Options) -> AdslGen {
        let amp = 0.25f32;
        let sigma = amp * (RATE / 200_000.0 / 10f64.powf(o.snr_db / 10.0) / 2.0).sqrt() as f32;
        AdslGen {
            rng: Rng::new(o.seed),
            o,
            amp,
            sigma,
            pos: 0,
            scheduled_to: 0,
            bursts: VecDeque::new(),
            sent: Vec::new(),
        }
    }

    pub fn craft(&self, i: usize, t: f64) -> Traffic {
        const AC: [(u32, u8, u32); 4] = [
            (0xA12345, AMT_ICAO, 1),
            (0xDD4711, AMT_FLARM, 4),
            (0x7B0042, AMT_OGN, 7),
            (0x5C3901, AMT_RANDOM, 3),
        ];
        let (id, amt, cat) = AC[i];
        let r = 3000.0 + 1800.0 * i as f64;
        let v = 26.0 + 14.0 * i as f64;
        let th = v / r * t + i as f64;
        let lat0 = self.o.lat0;
        Traffic {
            amt,
            addr: id,
            category: cat,
            flight_state: 2,
            emergency: 1,
            time_q: ((t * 4.0) as u32) % 60,
            pos: Some((
                lat0 + r * th.cos() / 111_320.0,
                self.o.lon0 + r * th.sin() / (111_320.0 * (lat0 * PI / 180.0).cos()),
            )),
            alt_m: Some(800 + 150 * i as i32),
            speed_ms: Some(v),
            climb_ms: Some(-1.5 + i as f64),
            track_deg: Some(((th + PI / 2.0) * 180.0 / PI).rem_euclid(360.0)),
            h_acc: 6,
            v_acc: 2,
            vel_acc: 2,
            ..Traffic::default()
        }
    }

    fn add(&mut self, t: f64, band: Band, net: Vec<u8>, typ: u8, addr: u32) {
        let s = burst(band, &net, RATE, self.o.clock_ppm, self.o.cfo_hz);
        self.bursts.push_back(Burst {
            start: (t * RATE) as i64,
            band,
            s,
        });
        self.sent.push((t, band, typ, addr));
    }

    fn schedule_second(&mut self) {
        let sec0 = self.scheduled_to as f64 / RATE;
        let s = sec0 as i64;
        for i in 0..4 {
            let t = sec0 + 0.05 + 0.20 * i as f64 + 0.03 * self.rng.below(16) as f64 / 16.0;
            let band = if i == 2 {
                Band::Ldr
            } else if (s + i as i64) & 1 != 0 {
                Band::M1
            } else {
                Band::M0
            };
            let c = self.craft(i, t);
            self.add(t, band, traffic_net(&c, 1, 0, false), TYPE_TRAFFIC, c.addr);
        }
        if s % 5 == 0 {
            let st = Status {
                max_version: 1,
                m_rx: 3,
                ..Status::default()
            };
            let net = make_network(
                &make_data(TYPE_STATUS, AMT_FLARM, 0xDD4711, false, &pack_status(&st)),
                1,
                0,
                false,
            );
            self.add(sec0 + 0.9, Band::M0, net, TYPE_STATUS, 0xDD4711);
        }
        if s % 3 == 0 {
            let mut pay = Vec::new();
            for i in 0..2 {
                let o = self.craft(i, sec0);
                let w = (o.amt as u32 & 63) | (o.addr & 0xFFFFFF) << 6;
                pay.extend_from_slice(&w.to_le_bytes());
                pay.extend_from_slice(&pack_traffic(&o));
            }
            while !(pay.len() + 5).is_multiple_of(4) {
                pay.push(0);
            }
            let net = make_network(
                &make_data(TYPE_UPLINK, AMT_OGN, 0xF00001, false, &pay),
                1,
                0,
                true,
            );
            self.add(sec0 + 0.35, Band::Hdr, net, TYPE_UPLINK, 0xF00001);
        }
        self.scheduled_to += RATE as i64;
    }
}

impl Generator for AdslGen {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        super::ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let end = self.pos + out.len() as i64;
        while self.scheduled_to < end + (RATE * 0.5) as i64 {
            self.schedule_second();
        }
        out.fill(Complex32::default());
        self.bursts
            .retain(|b| b.start + b.s.len() as i64 > self.pos);
        for b in &self.bursts {
            let (s0, s1) = (b.start, b.start + b.s.len() as i64);
            let (a, e) = (s0.max(self.pos), s1.min(end));
            let w = 2.0 * PI * (b.band.freq() - self.o.center) / RATE;
            for k in a..e {
                let ph = (w * k as f64).rem_euclid(2.0 * PI);
                let r = Complex32::new(ph.cos() as f32, ph.sin() as f32);
                out[(k - self.pos) as usize] += b.s[(k - s0) as usize] * self.amp * r;
            }
        }
        crate::common::add_noise(out, self.sigma, &mut self.rng);
        self.pos = end;
    }
}
