// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ANT+ sensors (heart rate straps, power meters, speed and cadence, footpods, environment) on the ANT+ channel, 2457 MHz,
//! 1 Mbit/s GFSK. Receive only. Port of core/src/ant.

pub mod proto;
pub mod rx;

#[cfg(test)]
mod tests;

use crate::util::{Rng, gfsk_pulse};
use rusty_air_sdr_core::{Complex32, Generator, ModeId, Receiver};
use proto::Frame;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("ant_sensors");
pub const RATE: f64 = 4e6;

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::AntReceiver::new(ID, RATE))
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(AntGen::new(GenConfig::default()))
}

/// One sensor of the test signal.
#[derive(Clone, Debug)]
pub struct GenSensor {
    pub device_number: u16,
    pub typ: u8,
    pub trans_type: u8,
    pub marker: u16,
    pub period_sec: f64,
    /// This sensor's own carrier error.
    pub cfo_hz: f64,
    pub amp_scale: f64,
    pub heart_rate: f64,
    /// The heart rate walks between 60 and 99.
    pub sweep: bool,
    pub power_w: i32,
    pub cadence_rpm: i32,
    pub speed_kmh: f64,
    /// Every n-th frame gets a bad CRC (0: never).
    pub bad_crc_every: u64,
}

impl Default for GenSensor {
    fn default() -> Self {
        GenSensor {
            device_number: 0x6941,
            typ: proto::HEART_RATE,
            trans_type: 1,
            marker: proto::ANT_PLUS_MARKER,
            period_sec: proto::HRM_PERIOD_SEC,
            cfo_hz: 0.0,
            amp_scale: 1.0,
            heart_rate: 72.0,
            sweep: true,
            power_w: 180,
            cadence_rpm: 85,
            speed_kmh: 25.0,
            bad_crc_every: 0,
        }
    }
}

/// The C++ test sensors: a heart rate strap, and with `all` a power meter (+12 kHz, -3 dB) and a speed / cadence sensor
/// (-20 kHz, -6 dB).
pub fn test_sensors(all: bool) -> Vec<GenSensor> {
    let mut v = vec![GenSensor::default()];
    if all {
        v.push(GenSensor {
            device_number: 12345,
            typ: proto::BIKE_POWER,
            trans_type: 5,
            period_sec: 8182.0 / 32768.0,
            cfo_hz: 12e3,
            amp_scale: 0.7,
            ..GenSensor::default()
        });
        v.push(GenSensor {
            device_number: 777,
            typ: proto::BIKE_SPEED_CADENCE,
            trans_type: 1,
            period_sec: 8086.0 / 32768.0,
            cfo_hz: -20e3,
            amp_scale: 0.5,
            ..GenSensor::default()
        });
    }
    v
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    /// Carrier to noise in 100 kHz (the crate's convention; the C++ counted in 1 MHz, 10 dB less).
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// Bit clock error, ppm.
    pub clock_ppm: f64,
    pub amp: f64,
    pub seed: u64,
    pub noise_only: bool,
    pub lead_sec: f64,
    pub sensors: Vec<GenSensor>,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            rate: RATE,
            snr_db: 40.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            amp: 0.5,
            seed: 1,
            noise_only: false,
            lead_sec: 0.05,
            sensors: test_sensors(true),
        }
    }
}

#[derive(Clone, Debug)]
struct SensorState {
    s: GenSensor,
    next: f64,
    count: u64,
    beat_time: f64,
    beats: u8,
    hr: f64,
    hr_phase: f64,
    prev_beat_time: f64,
    power_events: u8,
    accum_power: u16,
    wheel_time: f64,
    crank_time: f64,
    wheel_revs: u16,
    crank_revs: u16,
    op_sec: u64,
}

fn time1024(t: f64) -> u16 {
    ((t % 64.0) * 1024.0).round() as i64 as u16
}

impl SensorState {
    fn hrm_payload(&mut self, p: &mut [u8; 8]) {
        // the real strap's page cycle: page 0, and pages 1, 2, 3 and 7 as background pages, four of every 65 messages
        let n = self.count;
        let mut page = match n % 65 {
            61 => 1,
            62 => 2,
            63 => 3,
            64 => 7,
            _ => 0,
        };
        if n % 3 == 1 && page == 0 && n > 10 {
            page = 4; // the previous-beat page now and then
        }
        let toggle = (n / 4) & 1 == 1;
        *p = [0xFF; 8];
        p[0] = page | if toggle { 0x80 } else { 0 };
        let dt = 60.0 / self.hr.max(30.0);
        while self.beat_time + dt <= self.next {
            self.prev_beat_time = self.beat_time;
            self.beat_time += dt;
            self.beats = self.beats.wrapping_add(1);
        }
        let bt = time1024(self.beat_time);
        let pbt = time1024(self.prev_beat_time);
        match page {
            1 => {
                let ot = (self.op_sec / 2) as u32;
                p[1] = ot as u8;
                p[2] = (ot >> 8) as u8;
                p[3] = (ot >> 16) as u8;
            }
            2 => {
                p[1] = 1; // Garmin, serial 12345
                p[2] = 0x39;
                p[3] = 0x30;
            }
            3 => {
                p[1] = 2;
                p[2] = 11;
                p[3] = 7;
            }
            4 => {
                p[1] = 0xFF;
                p[2] = pbt as u8;
                p[3] = (pbt >> 8) as u8;
            }
            7 => {
                p[1] = 85; // 85 %, 2.5 V, good
                p[2] = 0x80;
                p[3] = 2 << 4 | 2;
            }
            _ => {}
        }
        p[4] = bt as u8;
        p[5] = (bt >> 8) as u8;
        p[6] = self.beats;
        p[7] = self.hr.round() as u8;
        if self.s.sweep {
            self.hr_phase += 0.02;
            self.hr = 79.5 + 19.5 * self.hr_phase.sin();
        }
        self.op_sec += 1;
    }

    fn power_payload(&mut self, p: &mut [u8; 8]) {
        *p = match self.count % 121 {
            118 => [80, 0xFF, 0xFF, 1, 32, 0, 0x0B, 0], // manufacturer Wahoo, model 11
            119 => [81, 0xFF, 0xFF, 3, 0xD2, 0x04, 0, 0], // sw 3, serial 1234
            120 => [82, 0xFF, 0x40, 3 << 4 | 3, 0, 0, 0, 0],
            _ => {
                let w = self.s.power_w + (15.0 * (self.count as f64 * 0.07).sin()).round() as i32;
                self.power_events = self.power_events.wrapping_add(1);
                self.accum_power = self.accum_power.wrapping_add(w as u16);
                [
                    0x10,
                    self.power_events,
                    0x80 | 52,
                    self.s.cadence_rpm as u8,
                    self.accum_power as u8,
                    (self.accum_power >> 8) as u8,
                    w as u8,
                    (w >> 8) as u8,
                ]
            }
        };
    }

    fn sc_payload(&mut self, p: &mut [u8; 8]) {
        let rev_per_sec = self.s.speed_kmh / 3.6 / 2.096;
        while self.wheel_time + 1.0 / rev_per_sec <= self.next {
            self.wheel_time += 1.0 / rev_per_sec;
            self.wheel_revs = self.wheel_revs.wrapping_add(1);
        }
        let crank_per_sec = self.s.cadence_rpm as f64 / 60.0;
        while self.crank_time + 1.0 / crank_per_sec <= self.next {
            self.crank_time += 1.0 / crank_per_sec;
            self.crank_revs = self.crank_revs.wrapping_add(1);
        }
        let (ct, wt) = (time1024(self.crank_time), time1024(self.wheel_time));
        p[..2].copy_from_slice(&ct.to_le_bytes());
        p[2..4].copy_from_slice(&self.crank_revs.to_le_bytes());
        p[4..6].copy_from_slice(&wt.to_le_bytes());
        p[6..8].copy_from_slice(&self.wheel_revs.to_le_bytes());
    }

    fn frame_bits(&mut self) -> Vec<u8> {
        let mut f = Frame {
            marker: self.s.marker,
            device_number: self.s.device_number,
            device_type: self.s.typ,
            trans_type: self.s.trans_type,
            ..Frame::default()
        };
        match self.s.typ {
            proto::HEART_RATE => self.hrm_payload(&mut f.payload),
            proto::BIKE_POWER => self.power_payload(&mut f.payload),
            proto::BIKE_SPEED_CADENCE => self.sc_payload(&mut f.payload),
            _ => {
                f.payload = [1, 0, 0, 0, 0, 0, 0, self.count as u8];
            }
        }
        let mut bits = proto::frame_bits(&f);
        let e = self.s.bad_crc_every;
        if e > 0
            && self.count % e == e - 1
            && let Some(b) = bits.last_mut()
        {
            *b ^= 1;
        }
        self.count += 1;
        bits
    }
}

/// The test signal: each sensor's frames at its period, GFSK BT 0.5 with +-160 kHz deviation, in white noise.
pub struct AntGen {
    c: GenConfig,
    rng: Rng,
    sigma: f64,
    st: Vec<SensorState>,
    n: u64,
    ph: f64,
    active: Vec<(Vec<Complex32>, usize)>,
    /// Frames sent: (device number, time in seconds).
    pub sent: Vec<(u16, f64)>,
}

impl AntGen {
    pub fn new(c: GenConfig) -> AntGen {
        let sigma = if c.snr_db < 99.0 {
            (c.amp * c.amp * c.rate / (2.0 * 1e5 * 10f64.powf(c.snr_db / 10.0))).sqrt()
        } else {
            0.0
        };
        let mut lead = c.lead_sec;
        let st = c
            .sensors
            .iter()
            .map(|s| {
                let x = SensorState {
                    s: s.clone(),
                    next: lead,
                    count: 0,
                    beat_time: 0.0,
                    beats: 0,
                    hr: s.heart_rate,
                    hr_phase: 0.0,
                    prev_beat_time: 0.0,
                    power_events: 0,
                    accum_power: 0,
                    wheel_time: 0.0,
                    crank_time: 0.0,
                    wheel_revs: 0,
                    crank_revs: 0,
                    op_sec: 3600 * 5,
                };
                lead += 0.013;
                x
            })
            .collect();
        AntGen {
            rng: Rng::new(c.seed),
            sigma,
            st,
            n: 0,
            ph: 0.0,
            active: Vec::new(),
            sent: Vec::new(),
            c,
        }
    }

    fn modulate(&mut self, bits: &[u8], off: f64, amp: f64) -> Vec<Complex32> {
        let nb = bits.len() as i64;
        let pad = 4.0; // bits of plain carrier before and after
        let bps = 1e6 * (1.0 + self.c.clock_ppm * 1e-6) / self.c.rate;
        let ns = ((nb as f64 + 2.0 * pad) / bps).ceil() as usize;
        let mut out = Vec::with_capacity(ns);
        for i in 0..ns {
            let u = i as f64 * bps - pad;
            let k0 = u.floor() as i64;
            let mut f = 0.0;
            for k in k0 - 2..=k0 + 2 {
                if k < 0 || k >= nb {
                    continue;
                }
                let s = if bits[k as usize] != 0 { 1.0 } else { -1.0 };
                f += s * gfsk_pulse(u - k as f64 - 0.5, 0.5);
            }
            self.ph = (self.ph + 2.0 * PI * (f * proto::DEV_HZ + off) / self.c.rate) % (2.0 * PI);
            out.push(Complex32::new(
                (amp * self.ph.cos()) as f32,
                (amp * self.ph.sin()) as f32,
            ));
        }
        out
    }
}

impl Generator for AntGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let t = self.n as f64 / self.c.rate;
            if !self.c.noise_only {
                for i in 0..self.st.len() {
                    if (self.st[i].next * self.c.rate).round() as u64 <= self.n {
                        let bits = self.st[i].frame_bits();
                        let off = self.c.cfo_hz + self.st[i].s.cfo_hz;
                        let amp = self.c.amp * self.st[i].s.amp_scale;
                        let w = self.modulate(&bits, off, amp);
                        self.active.push((w, 0));
                        self.sent.push((self.st[i].s.device_number, t));
                        self.st[i].next += self.st[i].s.period_sec;
                    }
                }
            }
            let mut v = Complex32::default();
            for (w, pos) in self.active.iter_mut() {
                if let Some(&s) = w.get(*pos) {
                    v += s;
                }
                *pos += 1;
            }
            self.active.retain(|(w, pos)| *pos < w.len());
            if self.sigma > 0.0 {
                v += self.rng.noise(self.sigma);
            }
            *o = v;
            self.n += 1;
        }
    }
}
