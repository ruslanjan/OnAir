// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Two plain payloads: samples made before ([`BufPayload`]) and a mode generator cut to a length
//! ([`GenPayload`]).

use crate::payload::Payload;
use rusty_air_sdr_core::{Complex32, Generator};
use std::sync::Arc;

/// Samples made before (a message, a TX studio signal), played once or again and again.
pub struct BufPayload {
    buf: Arc<Vec<Complex32>>,
    rate: f64,
    looped: bool,
    pos: usize,
    lead: usize,
    label: String,
}

impl BufPayload {
    pub fn new(buf: Arc<Vec<Complex32>>, rate: f64, looped: bool, label: &str) -> BufPayload {
        BufPayload {
            buf,
            rate,
            looped,
            pos: 0,
            lead: 0,
            label: label.to_owned(),
        }
    }

    /// Silence of `n` samples before the first pass (to wait for a time slot).
    pub fn with_lead(mut self, n: usize) -> BufPayload {
        self.lead = n;
        self
    }
}

impl Payload for BufPayload {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn fill(&mut self, out: &mut [Complex32]) -> usize {
        let mut i = self.lead.min(out.len());
        out[..i].fill(Complex32::default());
        self.lead -= i;
        while i < out.len() {
            if self.pos >= self.buf.len() {
                if !self.looped || self.buf.is_empty() {
                    break;
                }
                self.pos = 0;
            }
            let n = (self.buf.len() - self.pos).min(out.len() - i);
            out[i..i + n].copy_from_slice(&self.buf[self.pos..self.pos + n]);
            self.pos += n;
            i += n;
        }
        i
    }
    fn describe(&self) -> String {
        self.label.clone()
    }
}

/// A mode generator, scaled, and cut after `len` samples (None: endless).
pub struct GenPayload {
    generator: Box<dyn Generator>,
    rate: f64,
    left: Option<u64>,
    gain: f32,
    label: String,
}

impl GenPayload {
    pub fn new(
        generator: Box<dyn Generator>,
        rate: f64,
        len: Option<u64>,
        gain: f32,
        label: &str,
    ) -> GenPayload {
        GenPayload {
            generator,
            rate,
            left: len,
            gain,
            label: label.to_owned(),
        }
    }
}

impl Payload for GenPayload {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn fill(&mut self, out: &mut [Complex32]) -> usize {
        let n = match self.left {
            Some(l) => (l.min(out.len() as u64)) as usize,
            None => out.len(),
        };
        if n == 0 {
            return 0;
        }
        self.generator.generate(&mut out[..n]);
        if self.gain != 1.0 {
            out[..n].iter_mut().for_each(|x| *x *= self.gain);
        }
        if let Some(l) = &mut self.left {
            *l -= n as u64;
        }
        n
    }
    fn describe(&self) -> String {
        self.label.clone()
    }
}
