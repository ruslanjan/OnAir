// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CIS-14 (AMOR, AMOR96): 2-FSK 96 Bd; the 14-bit frame (2 state bits, two bit-interleaved 5-bit code words, 2 parity bits)
//! is found from its period; the fields are shown raw (the parity rule and the state codes are not published, so they are
//! not checked). Port of Cis14Decoder in core/src/cishf/cishf_dsp.cpp.

use crate::dsp::{Decoder, Sink, Status, kv};
use crate::fsk::FskFront;
use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;

pub struct Cis14Decoder {
    front: FskFront,
    bits: VecDeque<u8>,
    total: u64,
    frames: u64,
    phase: i32,
    since_check: u32,
    state_str: String,
}

impl Cis14Decoder {
    pub fn new() -> Self {
        Cis14Decoder {
            front: FskFront::new(&[96.0]),
            bits: VecDeque::with_capacity(14 * 64 + 1),
            total: 0,
            frames: 0,
            phase: -1,
            since_check: 0,
            state_str: String::new(),
        }
    }

    fn bit(&mut self, b: u8, s: &mut Sink) {
        self.bits.push_back(b);
        if self.bits.len() > 14 * 64 {
            self.bits.pop_front();
        }
        self.total += 1;
        self.since_check += 1;
        if self.since_check >= 14 && self.bits.len() >= 14 * 24 {
            self.since_check = 0;
            self.align(s);
        }
        if self.phase >= 0
            && (self.total + 14 - self.phase as u64).is_multiple_of(14)
            && self.bits.len() >= 14
        {
            self.frame(s);
        }
    }

    fn align(&mut self, s: &mut Sink) {
        let nf = self.bits.len() / 14;
        let start = self.bits.len() - nf * 14;
        let mut m = [0f64; 14];
        for f in 0..nf {
            for (p, mp) in m.iter_mut().enumerate() {
                *mp += if self.bits[start + f * 14 + p] != 0 {
                    1.0
                } else {
                    -1.0
                };
            }
        }
        let a: Vec<f64> = m.iter().map(|v| v.abs() / nf as f64).collect();
        let (mut best, mut bv) = (usize::MAX, 0.0);
        for p in 0..14 {
            let v = a[p].min(a[(p + 1) % 14]);
            if v > bv {
                bv = v;
                best = p;
            }
        }
        if best == usize::MAX {
            if self.phase >= 0 {
                self.phase = -1;
                s.event("14-bit frame lost");
            }
            return;
        }
        let mut rest: Vec<f64> = (0..14)
            .filter(|&p| p != best && p != (best + 1) % 14)
            .map(|p| a[p])
            .collect();
        let r6 = *rest.select_nth_unstable_by(6, |x, y| x.total_cmp(y)).1;
        if bv >= 0.85 && r6 <= 0.5 {
            // the absolute bit count at which a frame starts, modulo 14
            let first = self.total - (self.bits.len() - start) as u64;
            let ph = ((first + best as u64) % 14) as i32;
            if ph != self.phase {
                self.phase = ph;
                s.event(format!(
                    "14-bit frame found (state bits constant over {nf} frames)"
                ));
            }
        } else if bv < 0.6 && self.phase >= 0 {
            self.phase = -1;
            s.event("14-bit frame lost");
        }
    }

    fn frame(&mut self, s: &mut Sink) {
        let o = self.bits.len() - 14;
        let b = &self.bits;
        let st = (b[o] << 1) | b[o + 1];
        let (mut a, mut c) = (0u8, 0u8);
        for i in 0..5 {
            a = (a << 1) | b[o + 2 + 2 * i];
            c = (c << 1) | b[o + 3 + 2 * i];
        }
        let p = (b[o + 12] << 1) | b[o + 13];
        s.text(&format!(
            "{}{} {a:02X} {c:02X} {}{}\n",
            st >> 1,
            st & 1,
            p >> 1,
            p & 1
        ));
        self.state_str = format!("{}{}", st >> 1, st & 1);
        self.frames += 1;
    }
}

impl Default for Cis14Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl Decoder for Cis14Decoder {
    fn reset(&mut self) {
        self.front.reset();
        self.bits.clear();
        self.total = 0;
        self.phase = -1;
        self.frames = 0;
        self.since_check = 0;
    }
    fn set_forced(&mut self, baud: f64, shift: f64) {
        self.front.set_forced(baud, shift);
        self.bits.clear();
        self.total = 0;
        self.phase = -1;
    }
    fn push(&mut self, x: &[Complex32], s: &mut Sink) {
        let mut bits = Vec::new();
        self.front.push(x, |_, b| bits.push(b));
        for b in bits {
            self.bit(b, s);
        }
    }
    fn status(&self) -> Status {
        let mut s = Status {
            snr_db: self.front.snr_db(),
            ..Default::default()
        };
        if !self.front.locked() {
            s.mode = "searching for a 2-FSK signal".into();
            return s;
        }
        let baud = self.front.demods().first().map(|d| d.baud).unwrap_or(0.0);
        let shift = self.front.shift();
        let found = self.phase >= 0;
        s.state = if found { 2 } else { 1 };
        s.mode = if found {
            format!("{baud:.0} Bd, {shift:.0} Hz shift: 14-bit frames")
        } else {
            format!("{baud:.0} Bd, {shift:.0} Hz shift: looking for the 14-bit frame")
        };
        s.good = self.frames;
        s.params = vec![
            kv("speed", format!("{baud:.0} Bd")),
            kv("shift", format!("{shift:.0} Hz")),
            kv("centre", format!("{:.0} Hz", self.front.centre())),
            kv("frame period", if found { "14 bits (found)" } else { "-" }),
            kv(
                "state bits",
                if found {
                    self.state_str.clone()
                } else {
                    "-".into()
                },
            ),
            kv("frames", self.frames.to_string()),
            kv("SNR", format!("{:.1} dB", self.front.snr_db())),
        ];
        s
    }
}
