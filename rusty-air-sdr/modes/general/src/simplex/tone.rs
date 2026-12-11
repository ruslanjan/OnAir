// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The CTCSS tone reader.

use super::*;

/// Reads the CTCSS tone of discriminator audio (Hz, 48 kHz): averaged down to 1 kHz, a Goertzel detector per tone over 1 s blocks.
pub(super) struct ToneReader {
    pub(super) acc: f32,
    pub(super) n: usize,
    pub(super) det: Vec<Goertzel>,
    pub(super) amps: Vec<f32>,
    pub(super) pow: f64,
    pub(super) pn: usize,
    /// The tone heard in the last block (index into CTCSS), and how many blocks in a row.
    pub(super) tone: Option<usize>,
    pub(super) run: u32,
}

impl ToneReader {
    pub(super) fn new() -> ToneReader {
        ToneReader {
            acc: 0.0,
            n: 0,
            det: CTCSS
                .iter()
                .map(|&f| Goertzel::new(1000.0, f, 1000))
                .collect(),
            amps: vec![0.0; CTCSS.len()],
            pow: 0.0,
            pn: 0,
            tone: None,
            run: 0,
        }
    }
    pub(super) fn reset(&mut self) {
        *self = ToneReader::new();
    }
    /// One discriminator sample (Hz) at 48 kHz.
    pub(super) fn push(&mut self, f: f32) {
        self.acc += f;
        self.n += 1;
        if self.n < 48 {
            return;
        }
        let x = self.acc / 48.0;
        self.acc = 0.0;
        self.n = 0;
        self.pow += f64::from(x) * f64::from(x);
        self.pn += 1;
        let mut done = false;
        for (k, d) in self.det.iter_mut().enumerate() {
            if let Some(a) = d.push(x) {
                self.amps[k] = a;
                done = true;
            }
        }
        if !done {
            return;
        }
        // the strongest tone must hold most of the low-band power and stand well over the next one (the neighbours leak a little)
        let mut best = 0;
        for k in 1..self.amps.len() {
            if self.amps[k] > self.amps[best] {
                best = k;
            }
        }
        let a = self.amps[best];
        let second = (0..self.amps.len())
            .filter(|&k| k + 1 < best || k > best + 1)
            .map(|k| self.amps[k])
            .fold(0.0f32, f32::max);
        let p = self.pow / self.pn.max(1) as f64;
        let tone_p = f64::from(a) * f64::from(a) / 2.0;
        let found = a > 30.0 && tone_p > 0.05 * p && a > 3.0 * second;
        let t = if found { Some(best) } else { None };
        if t == self.tone {
            self.run = self.run.saturating_add(1);
        } else {
            self.tone = t;
            self.run = 1;
        }
        self.pow = 0.0;
        self.pn = 0;
    }
}
