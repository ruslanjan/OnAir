// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LTR test signal (a port of `ltr::modulate` and the C++ test stream): six words with their check bits, 12 filler bits
//! between them, a 40-bit lead-in, as 300 bit/s NRZ smoothed to 150 Hz, 600 Hz deviation, with a 1 kHz voice tone at
//! 1500 Hz deviation riding on top; FM. The stream repeats.

use super::proto::*;
use crate::common::{FmMod, Rng, add_noise, noise_var};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

pub const RATE: f64 = 24_000.0;

/// The words of the test signal (the C++ test set).
pub fn sent_words() -> Vec<Word> {
    let w = |area, goto_ch, home, id, free_ch| {
        let mut x = Word {
            area,
            goto_ch,
            home,
            id,
            free_ch,
            chk: 0,
        };
        x.chk = x.checksum();
        x
    };
    vec![
        w(0, 3, 3, 17, 5),
        w(0, 5, 1, 101, 7),
        w(1, 12, 12, 254, 2),
        w(0, 0, 8, 255, 9),
        w(0, 7, 2, 33, 20),
        w(0, 19, 19, 200, 1),
    ]
}

/// The bits of `repeats` passes over the words.
pub fn stream(words: &[Word], repeats: usize) -> Vec<u8> {
    let mut b: Vec<u8> = (0..40).map(|i| (i & 1) as u8).collect();
    for r in 0..repeats {
        for x in words {
            crate::common::push_bits(&mut b, x.encode(), WORD_BITS as u32);
            b.extend((0..12).map(|i| ((i * 7 + r) & 1) as u8));
        }
    }
    b
}

pub struct LtrGen {
    id: ModeId,
    bits: Vec<u8>,
    pos: f64,
    step: f64,
    lev: f64,
    a: f64,
    vph: f64,
    vstep: f64,
    off: f64,
    invert: bool,
    fm: FmMod,
    rng: Rng,
    nvar: f32,
}

impl LtrGen {
    /// `snr_db` in 12.5 kHz; `cfo_hz` carrier offset; `ppm` clock error of the data; `invert` the data polarity.
    pub fn new(id: ModeId, snr_db: f64, cfo_hz: f64, ppm: f64, invert: bool) -> LtrGen {
        let amp = 0.3f32;
        LtrGen {
            id,
            bits: stream(&sent_words(), 2),
            pos: 0.0,
            step: BAUD * (1.0 + ppm * 1e-6) / RATE,
            lev: 0.0,
            a: 1.0 - (-2.0 * PI * 150.0 / RATE).exp(),
            vph: 0.0,
            vstep: 2.0 * PI * 1000.0 / RATE,
            off: cfo_hz,
            invert,
            fm: FmMod::new(RATE, amp),
            rng: Rng::new(21),
            nvar: noise_var(f64::from(amp * amp), snr_db, RATE, 12_500.0),
        }
    }
}

impl Generator for LtrGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let n = self.bits.len();
        for o in out.iter_mut() {
            let b = self.bits[(self.pos as usize).min(n - 1)];
            let target = if (b == 1) != self.invert { 1.0 } else { -1.0 };
            self.lev += self.a * (target - self.lev);
            self.vph = (self.vph + self.vstep) % (2.0 * PI);
            *o = self
                .fm
                .push(self.lev * 600.0 + 1500.0 * self.vph.sin() + self.off);
            self.pos += self.step;
            if self.pos >= n as f64 {
                self.pos -= n as f64;
            }
        }
        add_noise(&mut self.rng, out, self.nvar);
    }
}
