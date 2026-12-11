// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test signal: a balloon sending Horus Binary (4FSK, 100 baud, 270 Hz spacing) or RTTY, phase continuous, with noise in 3 kHz,
//! a frequency offset and a symbol clock error.

use std::f64::consts::PI;

use rusty_air_sdr_core::{Complex32, Generator, ModeId};

use super::proto::*;
use super::{ID, RATE};
use crate::util::Noise;

#[derive(Clone, Debug)]
pub struct HorusGenCfg {
    /// 2 Horus Binary v2, 1 v1, 0 RTTY.
    pub kind: u8,
    pub baud: u32,
    /// RTTY data bits (7 or 8).
    pub bits: u32,
    /// Tone spacing, Hz (4FSK 270, RTTY shift 500 by default).
    pub spacing: f64,
    pub offset_hz: f64,
    /// Tones in reverse order (a radio in the other sideband).
    pub mirror: bool,
    /// The transmitter's symbol clock is fast by this much.
    pub clock_ppm: f64,
    /// Signal to noise in 3 kHz, dB (above 99: no noise).
    pub snr_db: f64,
    pub seed: u64,
}

impl HorusGenCfg {
    pub fn binary(version: u8) -> HorusGenCfg {
        HorusGenCfg {
            kind: version,
            baud: 100,
            bits: 0,
            spacing: 270.0,
            offset_hz: 0.0,
            mirror: false,
            clock_ppm: 0.0,
            snr_db: 100.0,
            seed: 1,
        }
    }
    pub fn rtty(baud: u32, bits: u32) -> HorusGenCfg {
        HorusGenCfg {
            kind: 0,
            baud,
            bits,
            spacing: 500.0,
            ..HorusGenCfg::binary(2)
        }
    }
}

/// The k-th test packet, sent `t` seconds after the first: climbing 5 m/s.
pub fn sim_packet(kind: u8, k: u32, t: f64) -> Packet {
    let mut p = Packet {
        kind,
        ..Packet::default()
    };
    p.payload_id = match kind {
        2 => 256,
        1 => 0,
        _ => -1,
    };
    p.callsign = match kind {
        2 => "4FSKTEST-V2".into(),
        1 => "ID 0".into(),
        _ => "ONAIR1".into(),
    };
    p.seq = 100 + k;
    let s = 12 * 3600 + t as u32;
    p.hour = (s / 3600) % 24;
    p.minute = (s / 60) % 60;
    p.second = s % 60;
    p.lat = 54.8985 + 0.00003 * t;
    p.lon = 23.9036 + 0.00016 * t;
    p.alt_m = (250.0 + 5.0 * t).min(33000.0);
    p.speed_kmh = 38;
    p.sats = 9;
    p.temp_c = (15.0 - p.alt_m * 0.0065).max(-60.0).round() as i32;
    p.batt_v = 3.0;
    p
}

/// The bits on the air: the preamble, then the layer 2 frame, MSB first.
pub fn air_bits(payload: &[u8]) -> Vec<u8> {
    let mut bytes = vec![PREAMBLE; 8];
    bytes.extend(encode_frame(payload));
    bytes
        .iter()
        .flat_map(|&b| (0..8).rev().map(move |k| (b >> k) & 1))
        .collect()
}

/// RS41ng default custom bytes: ascent 5.00 m/s, -12.3 C, 45 %, 850.0 hPa.
pub const CUSTOM: [u8; 9] = [0xF4, 0x01, 0x85, 0xFF, 45, 0x34, 0x21, 0, 0];

pub struct HorusGen {
    c: HorusGenCfg,
    amp: f64,
    sym_len: f64,
    pos: f64,
    ph: f64,
    k: u32,
    /// transmit seconds of the packets queued so far
    sent_s: f64,
    q: Vec<i8>,
    idx: usize,
    noise: Noise,
    noise_var: f64,
}

impl HorusGen {
    pub fn new(c: HorusGenCfg) -> HorusGen {
        let amp = 0.3;
        let noise_var = if c.snr_db < 99.0 {
            amp * amp * RATE / (3000.0 * 10f64.powf(c.snr_db / 10.0))
        } else {
            0.0
        };
        let sym_len = RATE / (f64::from(c.baud.max(1)) * (1.0 + c.clock_ppm * 1e-6));
        let noise = Noise::new(c.seed);
        HorusGen {
            c,
            amp,
            sym_len,
            pos: 0.0,
            ph: 0.0,
            k: 0,
            sent_s: 0.0,
            q: Vec::new(),
            idx: 0,
            noise,
            noise_var,
        }
    }

    /// The seconds from one packet's start to the next.
    pub fn period(&self) -> f64 {
        if self.c.kind >= 1 {
            (8 + frame_bytes(if self.c.kind == 2 { V2_BYTES } else { V1_BYTES })) as f64 * 4.0
                / f64::from(self.c.baud)
                + 1.0
        } else {
            75.0 * f64::from(self.c.bits + 3) / f64::from(self.c.baud) + 0.8
        }
    }

    fn refill(&mut self) {
        self.q.clear();
        self.idx = 0;
        let p = sim_packet(self.c.kind, self.k, self.sent_s);
        self.k += 1;
        if self.c.kind >= 1 {
            let bits = air_bits(&build_binary(
                &p,
                self.c.kind,
                (self.c.kind == 2).then_some(&CUSTOM),
            ));
            self.q
                .extend(bits.chunks(2).map(|b| (b[0] * 2 + b[1]) as i8));
            self.q.extend(std::iter::repeat_n(-1, self.c.baud as usize)); // a second off between packets
        } else {
            let s = build_sentence(&p) + "\n";
            self.q
                .extend(std::iter::repeat_n(1, (self.c.baud / 2) as usize));
            for c in s.bytes() {
                self.q.push(0);
                self.q
                    .extend((0..self.c.bits).map(|b| ((c >> b) & 1) as i8));
                self.q.extend([1, 1]);
            }
            self.q
                .extend(std::iter::repeat_n(-1, (self.c.baud * 3 / 10) as usize));
        }
        self.sent_s += self.q.len() as f64 / f64::from(self.c.baud.max(1));
    }

    fn next(&mut self) -> Complex32 {
        if self.idx >= self.q.len() {
            self.refill();
        }
        while self.pos >= self.sym_len {
            self.pos -= self.sym_len;
            self.idx += 1;
            if self.idx >= self.q.len() {
                self.refill();
            }
        }
        self.pos += 1.0;
        let tone = self.q[self.idx];
        if tone < 0 {
            return Complex32::new(0.0, 0.0);
        }
        let m = if self.c.kind >= 1 { 4 } else { 2 };
        let ti = if self.c.mirror {
            m - 1 - i32::from(tone)
        } else {
            i32::from(tone)
        };
        let f = self.c.offset_hz + (f64::from(ti) - f64::from(m - 1) / 2.0) * self.c.spacing;
        self.ph = (self.ph + 2.0 * PI * f / RATE) % (2.0 * PI);
        Complex32::new(
            (self.amp * self.ph.cos()) as f32,
            (self.amp * self.ph.sin()) as f32,
        )
    }
}

impl Generator for HorusGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for x in out.iter_mut() {
            *x = self.next();
        }
        let v = self.noise_var;
        self.noise.add(out, v);
    }
}
