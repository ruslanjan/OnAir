// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Z-Wave (ITU-T G.9959): R1 9.6 kbit/s Manchester FSK, R2 40 kbit/s NRZ FSK, R3 100 kbit/s GFSK. Receive only. Port of
//! core/src/zwave.

pub mod proto;
pub mod rx;

#[cfg(test)]
mod tests;

use crate::util::{Rng, gfsk_pulse};
use rusty_air_sdr_core::{Complex32, Generator, ModeId, Receiver};
use proto::{Frame, HDR_ACK, HDR_MULTICAST};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("z_wave");
pub const RATE: f64 = 2e6;
/// The middle of the European channels: 868.42 / 868.40 and 869.85 MHz fit in 2 MS/s.
pub const DEFAULT_HZ: f64 = 869.13e6;

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::ZwaveReceiver::new(ID, RATE))
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(ZwaveGen::new(GenConfig::default()))
}

/// One frame of the test signal.
#[derive(Clone, Debug)]
pub struct GenFrame {
    pub rate: i32,
    pub mhz: f64,
    pub mpdu: Vec<u8>,
    pub gap_sec: f64,
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    pub centre_mhz: f64,
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// Transmitter clock error, ppm (positive: slower chips).
    pub clock_ppm: f64,
    pub amp: f64,
    pub seed: u64,
    pub frames: Vec<GenFrame>,
    pub looped: bool,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            rate: RATE,
            centre_mhz: DEFAULT_HZ / 1e6,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            amp: 0.1,
            seed: 1,
            frames: test_schedule("EU"),
            looped: true,
        }
    }
}

/// Preamble, start of frame and the MPDU, as bits.
pub fn ppdu_bits(f: &GenFrame) -> Vec<u8> {
    let mut bytes = vec![0x55u8; if f.rate == 3 { 24 } else { 10 }];
    bytes.push(proto::sof_byte(f.rate));
    bytes.extend_from_slice(&f.mpdu);
    let mut bits = Vec::new();
    crate::util::put_bytes(&mut bits, &bytes);
    bits
}

/// The test frames of the C++ (a switch, its acks, a dimmer on R1, a sensor, battery, wake up, node info, multicast, S0 and S2
/// encapsulations, R3 basic set, a notification).
pub fn test_schedule(region_id: &str) -> Vec<GenFrame> {
    let reg = proto::region(region_id).unwrap_or(&proto::REGIONS[0]);
    let chan = |rate: i32| {
        reg.chans
            .iter()
            .find(|c| c.1 == rate)
            .map_or(reg.chans[0].0, |c| c.0)
    };
    let mut rng: u32 = 12345;
    let mut rnd = move || {
        rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
        (rng >> 24) as u8
    };
    let home = 0xC0FFEE01u32;
    let mut v = Vec::new();
    let mut add = |rate: i32,
                   src: u8,
                   dst: i32,
                   pl: Vec<u8>,
                   ty: u8,
                   ack_req: bool,
                   seq: u8,
                   grp: Vec<i32>| {
        let f = Frame {
            home_id: home,
            src,
            dst,
            header_type: ty,
            ack_req,
            seq,
            payload: pl,
            group: grp,
            ..Frame::default()
        };
        v.push(GenFrame {
            rate,
            mhz: chan(rate),
            mpdu: proto::build(&f, rate),
            gap_sec: 0.04,
        });
    };
    add(2, 1, 2, vec![0x25, 0x01, 0xFF], 1, true, 1, vec![]);
    add(2, 2, 1, vec![], HDR_ACK, false, 1, vec![]);
    add(2, 1, 2, vec![0x25, 0x02], 1, true, 2, vec![]);
    add(2, 2, 1, vec![0x25, 0x03, 0xFF], 1, false, 3, vec![]);
    add(1, 1, 3, vec![0x26, 0x01, 0x32], 1, true, 4, vec![]);
    add(1, 3, 1, vec![], HDR_ACK, false, 4, vec![]);
    add(
        2,
        4,
        1,
        vec![0x31, 0x05, 0x01, 0x22, 0x00, 0xDC],
        1,
        false,
        5,
        vec![],
    );
    add(1, 5, 1, vec![0x80, 0x03, 0x5A], 1, false, 6, vec![]);
    add(2, 5, 1, vec![0x84, 0x07], 1, false, 7, vec![]);
    add(
        2,
        6,
        255,
        vec![0x01, 0x01, 0xD3, 0x9C, 0x00, 0x04, 0x10, 0x01],
        1,
        false,
        8,
        vec![],
    );
    add(2, 1, 2, vec![0x00], 1, true, 9, vec![]);
    add(
        2,
        1,
        0,
        vec![0x25, 0x01, 0x00],
        HDR_MULTICAST,
        false,
        10,
        vec![2, 3, 5],
    );
    let mut p = vec![0x98, 0x81];
    let r: Vec<u8> = (0..20).map(|_| rnd()).collect();
    p.extend(r);
    add(2, 1, 2, p, 1, true, 11, vec![]);
    let mut p = vec![0x9F, 0x03];
    let r: Vec<u8> = (0..16).map(|_| rnd()).collect();
    p.extend(r);
    add(2, 3, 1, p, 1, false, 12, vec![]);
    add(3, 1, 2, vec![0x20, 0x01, 0xFF], 1, true, 13, vec![]);
    add(3, 2, 1, vec![], HDR_ACK, false, 13, vec![]);
    add(
        1,
        2,
        1,
        vec![0x71, 0x05, 0x00, 0x00, 0x00, 0xFF, 0x06, 0x16],
        1,
        false,
        14,
        vec![],
    );
    v
}

/// The Z-Wave test signal: the frames one after another, 2-FSK (GFSK BT 0.6 for R3), in white noise.
pub struct ZwaveGen {
    c: GenConfig,
    noise: Rng,
    sigma: f64,
    idx: usize,
    buf: Vec<Complex32>,
    pos: usize,
    gap: usize,
    phase: f64,
}

impl ZwaveGen {
    pub fn new(c: GenConfig) -> ZwaveGen {
        let sigma = if c.snr_db < 99.0 {
            (c.amp * c.amp * c.rate / (1e5 * 10f64.powf(c.snr_db / 10.0)) / 2.0).sqrt()
        } else {
            0.0
        };
        // 20 ms of noise first: the receiver learns its noise floor
        let gap = (0.02 * c.rate) as usize;
        ZwaveGen {
            noise: Rng::new(c.seed),
            sigma,
            c,
            idx: 0,
            buf: Vec::new(),
            pos: 0,
            gap,
            phase: 0.0,
        }
    }

    fn render(&mut self, f: &GenFrame) {
        let r = f.rate;
        let bits = ppdu_bits(f);
        let mut chips: Vec<u8> = if r == 1 {
            bits.iter().flat_map(|&b| [b, 1 - b]).collect()
        } else {
            bits
        };
        let last = *chips.last().unwrap_or(&0);
        chips.extend_from_slice(&[last, last]);
        let spc = self.c.rate / (proto::chip_rate(r) * (1.0 + self.c.clock_ppm * 1e-6));
        let dev = if r == 3 { 29e3 } else { 20e3 };
        let n = (chips.len() as f64 * spc) as usize;
        self.buf.clear();
        let off = (f.mhz - self.c.centre_mhz) * 1e6 + self.c.cfo_hz;
        let a = self.c.amp as f32;
        for i in 0..n {
            let t = i as f64 / spc;
            let s = if r == 3 {
                let k0 = t.floor() as i64;
                (k0 - 2..=k0 + 2)
                    .filter(|&k| k >= 0 && (k as usize) < chips.len())
                    .map(|k| if chips[k as usize] != 0 { 1.0 } else { -1.0 } * gfsk_pulse(t - k as f64 - 0.5, 0.6))
                    .sum()
            } else if chips[(t as usize).min(chips.len() - 1)] != 0 {
                1.0
            } else {
                -1.0
            };
            self.phase += 2.0 * PI * (off + dev * s) / self.c.rate;
            if self.phase > PI {
                self.phase -= 2.0 * PI;
            } else if self.phase < -PI {
                self.phase += 2.0 * PI;
            }
            self.buf.push(Complex32::new(
                a * self.phase.cos() as f32,
                a * self.phase.sin() as f32,
            ));
        }
        self.gap = (f.gap_sec * self.c.rate) as usize;
        self.pos = 0;
    }
}

impl Generator for ZwaveGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let n = out.len();
        let mut i = 0;
        while i < n {
            if self.pos < self.buf.len() {
                let m = (n - i).min(self.buf.len() - self.pos);
                out[i..i + m].copy_from_slice(&self.buf[self.pos..self.pos + m]);
                self.pos += m;
                i += m;
            } else if self.gap > 0 {
                let m = (n - i).min(self.gap);
                out[i..i + m].fill(Complex32::default());
                self.gap -= m;
                i += m;
            } else if self.c.frames.is_empty()
                || (self.idx >= self.c.frames.len() && !self.c.looped)
            {
                out[i..].fill(Complex32::default());
                i = n;
            } else {
                if self.idx >= self.c.frames.len() {
                    self.idx = 0;
                }
                let f = self.c.frames[self.idx].clone();
                self.idx += 1;
                self.render(&f);
            }
        }
        if self.sigma > 0.0 {
            for o in out.iter_mut() {
                *o += self.noise.noise(self.sigma);
            }
        }
    }
}
