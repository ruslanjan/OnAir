// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Bluetooth LE test signal: a schedule of packets, each GFSK modulated (BT 0.5, h 0.5, 1 Msym/s) from its air bits, separated by
//! silence, over complex white noise. Port of core/src/ble/ble_gen.cpp (the schedule: `test_schedule`). Nothing is transmitted.

use super::proto::*;
use crate::util::{Noise, gfsk_pulse};
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

/// One packet of the schedule.
#[derive(Clone, Debug)]
pub struct GenPacket {
    /// The bits on the air (preamble, access address, whitened PDU and CRC), first sent first.
    pub bits: Vec<u8>,
    pub gap_sec: f64,
    pub amp_scale: f64,
    /// This device's own carrier offset, on top of the config's.
    pub cfo_hz: f64,
    /// Where the channel sits relative to the centre (a wide capture).
    pub off_hz: f64,
}

impl GenPacket {
    /// An advertising PDU on its whitening channel.
    pub fn adv(pdu: &[u8], channel: i32, gap_sec: f64, cfo_hz: f64) -> Self {
        GenPacket {
            bits: packet_bits(pdu, channel),
            gap_sec,
            amp_scale: 1.0,
            cfo_hz,
            off_hz: 0.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    /// Carrier to noise in 1 MHz; >= 99: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub amp: f64,
    pub lead_sec: f64,
    pub looped: bool,
    pub seed: u32,
    pub pkts: Vec<GenPacket>,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            rate: 4e6,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            amp: 0.3,
            lead_sec: 0.002,
            looped: true,
            seed: 1,
            pkts: Vec::new(),
        }
    }
}

const PULSE_SPAN: usize = 6;
const PULSE_RES: usize = 512;

pub struct GfskGen {
    cfg: GenConfig,
    noise: Noise,
    q: Vec<Complex32>,
    q_pos: usize,
    idx: usize,
    done: bool,
    ph: f64,
    pulse: Vec<f64>,
    /// Packets started so far (index into the schedule of each, in order).
    pub sent: u64,
    /// Modulation index: 0.5 for LE (250 kHz deviation).
    pub dev_hz: f64,
}

impl GfskGen {
    pub fn new(cfg: GenConfig) -> Self {
        let pulse = (0..PULSE_SPAN * PULSE_RES + 2)
            .map(|j| gfsk_pulse(j as f64 / PULSE_RES as f64 - PULSE_SPAN as f64 / 2.0, 0.5))
            .collect();
        let mut g = GfskGen {
            noise: Noise::new(cfg.seed),
            cfg,
            q: Vec::new(),
            q_pos: 0,
            idx: 0,
            done: false,
            ph: 0.0,
            pulse,
            sent: 0,
            dev_hz: DEV_HZ,
        };
        g.silence(g.cfg.lead_sec);
        g
    }

    pub fn config(&self) -> &GenConfig {
        &self.cfg
    }

    /// Noise power per complex sample.
    pub fn noise_power(&self) -> f64 {
        let c = &self.cfg;
        if c.snr_db >= 99.0 {
            return 0.0;
        }
        c.amp * c.amp / 10f64.powf(c.snr_db / 10.0) * c.rate / 1e6
    }

    fn silence(&mut self, sec: f64) {
        let n = (sec.max(0.0) * self.cfg.rate).round() as usize;
        self.q.resize(self.q.len() + n, Complex32::default());
    }

    fn g(&self, tau: f64) -> f64 {
        let x = (tau + PULSE_SPAN as f64 / 2.0) * PULSE_RES as f64;
        if x < 0.0 {
            return 0.0;
        }
        let j = x as usize;
        if j + 1 >= self.pulse.len() {
            return 0.0;
        }
        self.pulse[j] + (self.pulse[j + 1] - self.pulse[j]) * (x - j as f64)
    }

    fn refill(&mut self) {
        if self.q_pos > 0 {
            self.q.drain(..self.q_pos);
            self.q_pos = 0;
        }
        if self.done || self.cfg.pkts.is_empty() {
            self.silence(0.001);
            return;
        }
        let p = self.cfg.pkts[self.idx].clone();
        self.sent += 1;
        let nb = p.bits.len() as i64;
        let pad = 3.0;
        let bits_per_sample = 1e6 * (1.0 + self.cfg.clock_ppm * 1e-6) / self.cfg.rate;
        let ns = ((nb as f64 + 2.0 * pad) / bits_per_sample).ceil() as usize;
        let off = self.cfg.cfo_hz + p.cfo_hz + p.off_hz;
        let amp = self.cfg.amp * p.amp_scale;
        let ramp = 2.0;
        self.q.reserve(ns);
        for i in 0..ns {
            let u = i as f64 * bits_per_sample - pad;
            let k0 = u.floor() as i64;
            let mut f = 0.0;
            for k in k0 - 2..=k0 + 2 {
                if k < 0 || k >= nb {
                    continue;
                }
                let a = if p.bits[k as usize] != 0 { 1.0 } else { -1.0 };
                f += a * self.g(u - k as f64 - 0.5);
            }
            self.ph += 2.0 * PI * (f * self.dev_hz + off) / self.cfg.rate;
            self.ph = self.ph.rem_euclid(2.0 * PI);
            let edge = (u + pad).min(nb as f64 + pad - u) / ramp;
            let a = if edge >= 1.0 {
                amp
            } else if edge <= 0.0 {
                0.0
            } else {
                amp * (0.5 - 0.5 * (PI * edge).cos())
            };
            self.q.push(Complex32::new(
                (a * self.ph.cos()) as f32,
                (a * self.ph.sin()) as f32,
            ));
        }
        self.silence(p.gap_sec);
        self.idx += 1;
        if self.idx >= self.cfg.pkts.len() {
            self.idx = 0;
            if !self.cfg.looped {
                self.done = true;
            }
        }
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.q_pos >= self.q.len() {
                self.refill();
                continue;
            }
            let k = (out.len() - i).min(self.q.len() - self.q_pos);
            out[i..i + k].copy_from_slice(&self.q[self.q_pos..self.q_pos + k]);
            self.q_pos += k;
            i += k;
        }
        let p = self.noise_power();
        self.noise.add(out, p);
    }
}

/// Phones, beacons, a scanner and an initiator: names, manufacturer data, iBeacon, Eddystone UID / URL / TLM, exposure notification,
/// SCAN_REQ / SCAN_RSP, CONNECT_IND and ADV_EXT_IND. channel 0: the packets go round 37, 38, 39. Returns the PDUs with their
/// channels, gaps and offsets.
pub fn test_schedule(channel: i32) -> Vec<(Vec<u8>, i32, f64, f64)> {
    let mut v = Vec::new();
    let mut rr = 0;
    let mut add = |pdu: Vec<u8>, gap: f64, cfo: f64| {
        let ch = if channel != 0 { channel } else { 37 + rr % 3 };
        rr += 1;
        v.push((pdu, ch, gap, cfo));
    };
    let phone = [0x56, 0x34, 0x12, 0xEE, 0xFF, 0xC0];
    let beacon = [0x01, 0x00, 0x5E, 0xA1, 0x0B, 0x00];
    let eddy = [0x02, 0x22, 0x33, 0x44, 0x55, 0x3A];
    let rpa = [0x9A, 0x78, 0x56, 0x34, 0x12, 0x5B];
    let scanner = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
    let uuid = [
        0xE2, 0xC5, 0x6D, 0xB5, 0xDF, 0xFB, 0x48, 0xD2, 0xB0, 0x60, 0xD0, 0xF5, 0xA7, 0x10, 0x96,
        0xE0,
    ];
    let ns = [0xED, 0xD1, 0xEB, 0xEA, 0xC0, 0x4E, 0x5D, 0xEF, 0xA0, 0x17];
    let inst = [0, 0, 0, 0, 0, 1];
    let rpi = [
        0x3C, 0x1A, 0x09, 0x77, 0x5E, 0x42, 0x81, 0x0D, 0xC6, 0x2B, 0x94, 0xF0, 0x6E, 0x13, 0xA5,
        0x58,
    ];
    let meta = [0x40, 0x08, 0x00, 0x00];
    add(
        make_pdu(
            ADV_IND,
            true,
            &adv_payload(
                &phone,
                &AdBuilder::new()
                    .flags(0x06)
                    .name("RustyAirSDR")
                    .tx_power(4)
                    .uuid16(&[0x180F, 0x180D])
                    .mfr(0xFFFF, &[1, 2, 3, 4])
                    .b,
            ),
            false,
        ),
        0.003,
        0.0,
    );
    add(
        make_pdu(
            ADV_NONCONN_IND,
            false,
            &adv_payload(
                &beacon,
                &AdBuilder::new().flags(0x04).ibeacon(&uuid, 100, 7, -59).b,
            ),
            false,
        ),
        0.004,
        20e3,
    );
    let mut sr = scanner.to_vec();
    sr.extend_from_slice(&phone);
    add(make_pdu(SCAN_REQ, true, &sr, true), 0.0002, -15e3);
    add(
        make_pdu(
            SCAN_RSP,
            true,
            &adv_payload(&phone, &AdBuilder::new().name("RustyAirSDR test phone").b),
            false,
        ),
        0.003,
        0.0,
    );
    add(
        make_pdu(
            ADV_NONCONN_IND,
            true,
            &adv_payload(
                &eddy,
                &AdBuilder::new()
                    .flags(0x06)
                    .eddystone_url(-20, 3, b"example\x07")
                    .b,
            ),
            false,
        ),
        0.003,
        -30e3,
    );
    add(
        make_pdu(
            ADV_NONCONN_IND,
            true,
            &adv_payload(
                &eddy,
                &AdBuilder::new().eddystone_tlm(3000, 21.5, 1234, 56789).b,
            ),
            false,
        ),
        0.003,
        -30e3,
    );
    add(
        make_pdu(
            ADV_NONCONN_IND,
            true,
            &adv_payload(&eddy, &AdBuilder::new().eddystone_uid(-20, &ns, &inst).b),
            false,
        ),
        0.003,
        -30e3,
    );
    add(
        make_pdu(
            ADV_NONCONN_IND,
            true,
            &adv_payload(&rpa, &AdBuilder::new().exposure(&rpi, &meta).b),
            false,
        ),
        0.004,
        10e3,
    );
    add(
        make_pdu(
            ADV_SCAN_IND,
            true,
            &adv_payload(
                &rpa,
                &AdBuilder::new()
                    .flags(0x1A)
                    .mfr(0x004C, &[0x10, 0x05, 0x01, 0x18, 0x44, 0x22, 0x11])
                    .b,
            ),
            false,
        ),
        0.003,
        10e3,
    );
    {
        let mut p = scanner.to_vec();
        p.extend_from_slice(&phone);
        p.extend_from_slice(&[
            0x71, 0x2A, 0x3B, 0x50, 0x12, 0x34, 0x56, 0x02, 0x00, 0x00, 0x18, 0x00, 0x00, 0x00,
            0x48, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x1F, 0x05,
        ]);
        add(make_pdu(CONNECT_IND, true, &p, true), 0.004, -15e3);
    }
    {
        let adi: u16 = 2 << 12 | 0x123;
        let aux: u16 = 100 | 1 << 13;
        let p = [
            6,
            0x18,
            adi as u8,
            (adi >> 8) as u8,
            12,
            aux as u8,
            (aux >> 8) as u8,
        ];
        add(make_pdu(ADV_EXT_IND, false, &p, false), 0.005, 0.0);
    }
    v
}

/// The test generator of the Bluetooth LE mode.
pub fn ble_config(rate: f64, channel: i32) -> GenConfig {
    GenConfig {
        rate,
        pkts: test_schedule(channel)
            .into_iter()
            .map(|(pdu, ch, gap, cfo)| GenPacket::adv(&pdu, ch, gap, cfo))
            .collect(),
        ..GenConfig::default()
    }
}
