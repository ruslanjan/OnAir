// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Multitone paging test signal (after core/src/multitone/multitone_gen.cpp). Not a Multitone signal (the format is not public): a 10 s
//! cycle with a tone sequence (238.3, 474.6 and 1000 Hz) and a two-level FSK data burst (a 288-bit preamble, an invented header word and
//! BCH(31,21) code words, 4 kHz deviation, shaped by a one-pole low-pass), or a burst of audio FFSK (585.3 Hz / 292.65 Hz, the 0x605A
//! words of the recordings).

use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_pager::bch::encode_word;
use std::f64::consts::TAU;

const TAB_RATE: f64 = 48_000.0;
const CYCLE_S: f64 = 10.0;
const AMP: f32 = 0.5;

/// What the cycle holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Content {
    /// The tone sequence at 1 s and FSK data at 4.5 s.
    TonesAndData,
    /// Nothing (no carrier).
    Nothing,
    /// The tone sequence only.
    Tones,
    /// FSK data only.
    Data,
    /// Audio FFSK only.
    Ffsk,
}

/// The data burst's words: an invented header (not BCH protected), then `count - 1` BCH(31,21) code words.
pub fn test_words(count: usize) -> Vec<u32> {
    let mut w = vec![0xB5A3_C961u32];
    let mut x: u32 = 0x1F2E3D;
    for _ in 1..count {
        x = x.wrapping_mul(1_103_515_245).wrapping_add(12345);
        w.push(encode_word((x >> 8) & 0x1F_FFFF));
    }
    w
}

/// The 16-bit words of the audio FFSK burst.
pub const FFSK_WORDS: [u16; 6] = [0x605A, 0x605A, 0x7B91, 0x310E, 0xC47F, 0xFFFF];

#[derive(Debug, Clone)]
pub struct GenOptions {
    pub content: Content,
    pub baud: f64,
    pub dev_data: f64,
    pub dev_tone: f64,
    /// Carrier offset, Hz.
    pub cfo_hz: f64,
    /// Clock error of the data, parts per million.
    pub ppm: f64,
    pub invert: bool,
    /// Code words of the data burst.
    pub words: usize,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            content: Content::TonesAndData,
            baud: 1200.0,
            dev_data: 4000.0,
            dev_tone: 2500.0,
            cfo_hz: 0.0,
            ppm: 0.0,
            invert: false,
            words: 12,
        }
    }
}

pub struct MultitoneGen {
    id: ModeId,
    aud: Vec<f32>,
    on: Vec<bool>,
    cfo: f64,
    n: u64,
    phase: f64,
}

impl MultitoneGen {
    pub fn new(id: ModeId, c: GenOptions) -> Self {
        let n = (CYCLE_S * TAB_RATE) as usize;
        let mut aud = vec![0f32; n];
        let mut on = vec![false; n];
        let at = |s: f64| ((s.max(0.0) * TAB_RATE) as usize).min(n);
        if matches!(c.content, Content::TonesAndData | Content::Tones) {
            let base = if c.content == Content::TonesAndData {
                1.0
            } else {
                0.3
            };
            let mut t = base;
            for o in &mut on[at(base - 0.2)..at(base + 2.1)] {
                *o = true;
            }
            for (hz, dur) in [(238.3, 0.5), (474.6, 0.5), (1000.0, 0.4)] {
                for (i, a) in aud.iter_mut().enumerate().take(at(t + dur)).skip(at(t)) {
                    *a = (c.dev_tone * (TAU * hz * (i as f64 / TAB_RATE)).sin()) as f32;
                }
                t += dur + 0.1;
            }
        }
        if matches!(c.content, Content::TonesAndData | Content::Data) {
            let mut bits: Vec<u8> = (0..288).map(|i| u8::from(i & 1 == 0)).collect();
            for w in test_words(c.words) {
                for k in (0..32).rev() {
                    bits.push(((w >> k) & 1) as u8);
                }
            }
            let start = if c.content == Content::TonesAndData {
                4.5
            } else {
                0.5
            };
            let bit = TAB_RATE / (c.baud * (1.0 + c.ppm * 1e-6));
            let i0 = at(start);
            let i1 = n.min(i0 + (bits.len() as f64 * bit) as usize + (0.1 * TAB_RATE) as usize);
            for i in i0..i1 {
                on[i] = true;
                let k = ((i - i0) as f64 / bit) as usize;
                let b = bits.get(k).copied().unwrap_or(0) ^ u8::from(c.invert);
                aud[i] = (if b != 0 { c.dev_data } else { -c.dev_data }) as f32;
            }
            // pulse shaping: a one-pole low-pass at 1.6 baud, two passes
            let a = (1.0 - (-TAU * 1.6 * c.baud / TAB_RATE).exp()) as f32;
            let end = n.min(i1 + (0.02 * TAB_RATE) as usize);
            for _ in 0..2 {
                let mut y = aud[i0.min(n - 1)];
                for v in &mut aud[i0..end] {
                    y += a * (*v - y);
                    *v = y;
                }
            }
        }
        if c.content == Content::Ffsk {
            // a symbol lasts 1.7084 ms (585.3 baud): a 1 is one cycle of 585.3 Hz, a 0 half a cycle of 292.65 Hz; phase continuous
            let mut bits = vec![1u8; 24];
            for w in FFSK_WORDS {
                for k in (0..16).rev() {
                    bits.push(((w >> k) & 1) as u8);
                }
            }
            bits.extend([1u8; 16]);
            let tsym = 2.0 / 1170.6 / (1.0 + c.ppm * 1e-6);
            let i0 = at(0.5);
            let i1 = n.min(
                i0 + (bits.len() as f64 * tsym * TAB_RATE) as usize + (0.05 * TAB_RATE) as usize,
            );
            let mut ph = 0.0f64;
            for i in i0..i1 {
                let k = (((i - i0) as f64 / (tsym * TAB_RATE)) as usize).min(bits.len() - 1);
                let f = if bits[k] != 0 { 585.3 } else { 292.65 };
                ph += TAU * f / TAB_RATE;
                aud[i] = (c.dev_data * 0.28 * ph.sin()) as f32;
                on[i] = true;
            }
        }
        MultitoneGen {
            id,
            aud,
            on,
            cfo: c.cfo_hz,
            n: 0,
            phase: 0.0,
        }
    }
    /// Signal power while the carrier is on.
    pub fn power() -> f64 {
        f64::from(AMP * AMP)
    }
}

impl Generator for MultitoneGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let n = self.aud.len();
        for o in out.iter_mut() {
            let k = (self.n % n as u64) as usize;
            self.n += 1;
            *o = Complex32::default();
            if self.on[k] {
                self.phase =
                    (self.phase + TAU * (f64::from(self.aud[k]) + self.cfo) / TAB_RATE) % TAU;
                *o = Complex32::new(AMP * self.phase.cos() as f32, AMP * self.phase.sin() as f32);
            }
        }
    }
}
