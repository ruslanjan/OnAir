// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The search and the tracking channels of a set of PRNs (SBAS or NavIC).
//! Everything happens at fixed sample counts, never per call, so the input
//! may come in blocks of any size with the same result.

use crate::dsss::{AcqHit, Acquirer, CHIPS, Channel, code_spectrum};
use crate::util::clean;
use rusty_air_sdr_core::Complex32;

pub struct Prn {
    pub prn: u8,
    pub code: [u8; CHIPS],
    spec: Vec<Complex32>,
}

pub struct Front {
    prns: Vec<Prn>,
    acq: Acquirer,
    buf: Vec<Complex32>,
    next: usize,
    /// Search blocks left to skip after a whole sweep.
    pause: u32,
    pause_blocks: u32,
    max_channels: usize,
    carrier_hz: f64,
    pub channels: Vec<Channel>,
    pub noise_var: f64,
    pub level_db: f32,
    /// PRN being searched.
    pub search_prn: u8,
    pub samples: u64,
    seg: Vec<Complex32>,
}

impl Front {
    /// `codes`: the PRNs and their codes; `ms`: milliseconds per search;
    /// `pause_blocks`: search blocks to wait after a sweep.
    pub fn new(
        codes: Vec<(u8, [u8; CHIPS])>,
        ms: usize,
        range_hz: f64,
        threshold: f32,
        max_channels: usize,
        pause_blocks: u32,
        carrier_hz: f64,
    ) -> Self {
        let prns: Vec<Prn> = codes
            .into_iter()
            .map(|(prn, code)| Prn {
                prn,
                spec: code_spectrum(&code),
                code,
            })
            .collect();
        let acq = Acquirer::new(ms, range_hz, threshold);
        Front {
            search_prn: prns.first().map_or(0, |p| p.prn),
            prns,
            buf: Vec::with_capacity(acq.block_len()),
            acq,
            next: 0,
            pause: 0,
            pause_blocks,
            max_channels,
            carrier_hz,
            channels: Vec::new(),
            noise_var: 0.0,
            level_db: -200.0,
            samples: 0,
            seg: Vec::new(),
        }
    }

    pub fn reset(&mut self) {
        self.channels.clear();
        self.buf.clear();
        self.next = 0;
        self.pause = 0;
        self.noise_var = 0.0;
        self.samples = 0;
    }

    pub fn range_hz(&self) -> f64 {
        self.acq.range_hz
    }

    pub fn set_range_hz(&mut self, hz: f64) {
        self.acq.range_hz = hz;
    }

    /// Feeds samples; the channels' prompts collect in `Channel::prompts`.
    pub fn process(&mut self, iq: &[Complex32]) {
        let need = self.acq.block_len();
        let mut i = 0;
        let mut seg = std::mem::take(&mut self.seg);
        while i < iq.len() {
            let n = (need - self.buf.len()).min(iq.len() - i);
            seg.clear();
            seg.extend(iq[i..i + n].iter().map(|&x| clean(x)));
            for c in self.channels.iter_mut() {
                c.process(&seg);
            }
            self.buf.extend_from_slice(&seg);
            self.samples += n as u64;
            i += n;
            if self.buf.len() == need {
                self.block();
                self.buf.clear();
            }
        }
        self.seg = seg;
    }

    fn block(&mut self) {
        let p = self
            .buf
            .iter()
            .map(|z| f64::from(z.norm_sqr()))
            .sum::<f64>()
            / self.buf.len().max(1) as f64;
        self.level_db = (10.0 * p.max(1e-20).log10()) as f32;
        self.noise_var = if self.noise_var > 0.0 {
            0.9 * self.noise_var + 0.1 * p
        } else {
            p
        };
        for c in self.channels.iter_mut() {
            c.noise_var = self.noise_var;
        }
        self.channels.retain(|c| !c.dead);
        if self.prns.is_empty() || self.channels.len() >= self.max_channels.min(self.prns.len()) {
            return;
        }
        if self.pause > 0 {
            self.pause -= 1;
            return;
        }
        // the next PRN that is not tracked
        let mut tries = 0;
        while tries < self.prns.len()
            && self
                .channels
                .iter()
                .any(|c| c.prn == self.prns[self.next].prn)
        {
            self.advance();
            tries += 1;
        }
        if tries == self.prns.len() {
            return;
        }
        let p = &self.prns[self.next];
        self.search_prn = p.prn;
        self.acq.prepare(&self.buf);
        let hit: Option<AcqHit> = self.acq.search(p.prn, &p.spec);
        if let Some(h) = hit {
            let mut c = Channel::new(&h, &p.code, self.buf.len() as u64, self.carrier_hz);
            c.noise_var = self.noise_var;
            self.channels.push(c);
        }
        self.advance();
    }

    fn advance(&mut self) {
        self.next += 1;
        if self.next >= self.prns.len() {
            self.next = 0;
            self.pause = self.pause_blocks;
        }
    }
}
