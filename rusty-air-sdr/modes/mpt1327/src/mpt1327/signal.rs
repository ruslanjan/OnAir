// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MPT 1327 test signal (a port of `mpt1327_gen.cpp`): a control channel transmission (start-up preamble, SYNC, address
//! codewords with a control channel system codeword between them) as 1200 bit/s FFSK (bit 1 = 1200 Hz, bit 0 = 1800 Hz,
//! continuous phase) on FM with 1.5 kHz peak deviation, after 0.3 s of plain carrier; the transmission repeats.

use super::proto::*;
use crate::common::{FmMod, Rng, add_noise, noise_var};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

pub const RATE: f64 = 24_000.0;
pub const SYS: u32 = 20001;
/// The gap of plain carrier before each transmission, bits.
const GAP_BITS: usize = 360;

/// The address codewords of the test signal (the C++ test set).
pub fn sample_messages() -> Vec<u64> {
    vec![
        make_gtc(5, 1234, 0, 17, 2003, 0),
        make_aloha(5, 0, 0, 3, 2, 8, 1),
        make_ack(5, 77, 0, 4321, 0, 0),
        make_ahy(9, 100, 0, 0),
        make_bcast_channel(0, SYS, 3, 0),
        make_bcast_channel(4, SYS, 9, 2),
        make_gtc(100, 8000, 1, 1023, 8100, 0),
        make_ack(127, 8191, 3, 1, 1, 0),
    ]
}

/// One loop of the signal: 2 = no modulation, else the bit.
pub fn loop_bits() -> Vec<u8> {
    let mut b = vec![2u8; GAP_BITS];
    b.extend(control_channel_bits(SYS, &sample_messages(), 16));
    b
}

pub struct MptGen {
    id: ModeId,
    bits: Vec<u8>,
    pos: f64,
    step: f64,
    scale: f64,
    tone_ph: f64,
    off: f64,
    fm: FmMod,
    rng: Rng,
    nvar: f32,
}

impl MptGen {
    /// `snr_db` in 12.5 kHz, `cfo_hz` carrier offset, `ppm` transmitter clock error (bit rate and tones).
    pub fn new(id: ModeId, snr_db: f64, cfo_hz: f64, ppm: f64) -> MptGen {
        let amp = 0.3f32;
        let scale = 1.0 + ppm * 1e-6;
        MptGen {
            id,
            bits: loop_bits(),
            pos: 0.0,
            step: 1200.0 * scale / RATE,
            scale,
            tone_ph: 0.0,
            off: cfo_hz,
            fm: FmMod::new(RATE, amp),
            rng: Rng::new(11),
            nvar: noise_var(f64::from(amp * amp), snr_db, RATE, 12_500.0),
        }
    }
}

impl Generator for MptGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let n = self.bits.len();
        for o in out.iter_mut() {
            let b = self.bits[(self.pos as usize).min(n - 1)];
            let audio = if b == 2 {
                0.0
            } else {
                let f = if b == 1 { 1200.0 } else { 1800.0 } * self.scale;
                self.tone_ph = (self.tone_ph + 2.0 * PI * f / RATE) % (2.0 * PI);
                0.5 * self.tone_ph.sin()
            };
            *o = self.fm.push(audio * 3000.0 + self.off);
            self.pos += self.step;
            if self.pos >= n as f64 {
                self.pos -= n as f64;
            }
        }
        add_noise(&mut self.rng, out, self.nvar);
    }
}
