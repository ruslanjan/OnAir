// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Sigfox test signal: an endless sequence of uplinks from made-up devices (the IDs are not registered ones, the
//! authentication bytes are made up), each sent as three frames (ranks 1, 2, 3) one after the other on different frequencies
//! within +-80 kHz of the dial (0 Hz), D-BPSK with short raised-cosine phase transitions, plus white noise. The SNR is the carrier
//! power over the noise power in 100 Hz. Port of core/src/sigfox/sigfox_gen.cpp and sigfoxAddBurst of ism_sigfox.cpp.

use super::proto::{self, PREAMBLE_BITS};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct TestDevice {
    pub id: u32,
    pub payload: Vec<u8>,
    pub single_bit: bool,
    pub bit_value: bool,
    pub downlink_request: bool,
}

/// The messages of the test signal, in the order it plays them.
pub fn test_devices() -> Vec<TestDevice> {
    let d = |id, payload: &[u8], single_bit, bit_value, downlink_request| TestDevice {
        id,
        payload: payload.to_vec(),
        single_bit,
        bit_value,
        downlink_request,
    };
    vec![
        d(0x00C0_FFEE, &[0x1F, 0x3A, 0x00, 0x7C], false, false, false),
        d(0x0BAD_F00D, &[], true, true, false),
        d(0x00AB_CDEF, b"HELLO ONAIR!", false, false, false),
        d(0x0123_4567, &[0x0A, 0x0B, 0x0C], false, false, true),
    ]
}

#[derive(Clone, Debug)]
pub struct SigfoxGenConfig {
    pub rate: f64,
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// 100 or 600 bit/s.
    pub baud: u32,
    /// 3 repetitions (ranks 1 - 3) or 1.
    pub reps: u8,
    /// Carrier drift during each frame, Hz per second.
    pub drift: f64,
    /// Silence between messages.
    pub gap_sec: f64,
    pub seed: u64,
}

impl SigfoxGenConfig {
    pub fn new(rate: f64) -> Self {
        SigfoxGenConfig {
            rate,
            snr_db: 30.0,
            cfo_hz: 0.0,
            baud: 100,
            reps: 3,
            drift: 0.0,
            gap_sec: 1.0,
            seed: 1,
        }
    }
}

#[derive(Clone, Debug)]
struct Tx {
    offset_hz: f64,
    start: f64,
    sym: Vec<i8>,
    baud: f64,
    drift: f64,
}

impl Tx {
    fn dur(&self) -> f64 {
        self.sym.len() as f64 / self.baud
    }
}

pub struct SigfoxGen {
    id: ModeId,
    cfg: SigfoxGenConfig,
    rate: f64,
    devs: Vec<TestDevice>,
    live: VecDeque<Tx>,
    pos: i64,
    idx: usize,
    counter: u32,
    next_sec: f64,
    amp: f64,
    sigma: f64,
    rng: Rng,
    noise: Rng,
}

impl SigfoxGen {
    pub fn new(id: ModeId, cfg: SigfoxGenConfig) -> Self {
        let rate = if cfg.rate.is_finite() && cfg.rate > 0.0 {
            cfg.rate
        } else {
            1.0
        };
        let (mut amp, mut sigma) = (0.3, 0.0);
        if cfg.snr_db.is_finite() && cfg.snr_db < 99.0 {
            let snr = 10f64.powf(cfg.snr_db / 10.0);
            let k = (2.0 * snr * 100.0 / rate).sqrt();
            sigma = amp / k;
            if sigma > 0.2 {
                sigma = 0.2;
                amp = sigma * k;
            }
        }
        SigfoxGen {
            id,
            rate,
            devs: test_devices(),
            live: VecDeque::new(),
            pos: 0,
            idx: 0,
            counter: 0x123,
            next_sec: 0.3,
            amp,
            sigma,
            rng: Rng::new(cfg.seed),
            noise: Rng::new(cfg.seed ^ 0x5157),
            cfg,
        }
    }

    fn schedule(&mut self) {
        let d = self.devs[self.idx % self.devs.len()].clone();
        let mut start = self.next_sec;
        let mut prev = 1e9;
        let baud = if self.cfg.baud == 600 { 600.0 } else { 100.0 };
        for r in 1..=self.cfg.reps.clamp(1, 3) {
            let bits = proto::build_frame(
                d.id,
                self.counter & 0xFFF,
                &d.payload,
                r,
                d.downlink_request,
                d.single_bit,
                d.bit_value,
            );
            // one reference symbol, then a phase inversion for each 0 bit
            let mut sym = vec![1i8; bits.len() + 1];
            for i in 0..bits.len() {
                sym[i + 1] = if bits[i] != 0 { sym[i] } else { -sym[i] };
            }
            let mut off;
            loop {
                off = ((self.rng.uniform() * 160e3 - 80e3) / 100.0).round() * 100.0;
                if (off - prev).abs() >= 6e3 {
                    break;
                }
            }
            prev = off;
            let t = Tx {
                offset_hz: off,
                start,
                sym,
                baud,
                drift: self.cfg.drift,
            };
            start += t.dur() + 0.5;
            self.live.push_back(t);
        }
        self.next_sec = start
            + if self.cfg.gap_sec > 0.0 {
                self.cfg.gap_sec
            } else {
                1.0
            };
        self.idx += 1;
        if self.idx.is_multiple_of(self.devs.len()) {
            self.counter += 1;
        }
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        out.fill(Complex32::new(0.0, 0.0));
        let n = out.len() as i64;
        let rate = self.rate;
        let t_end = (self.pos + n) as f64 / rate;
        while self.next_sec < t_end + 0.5 {
            self.schedule();
        }
        for t in &self.live {
            let i0 = (t.start * rate).round() as i64;
            let cnt = (t.sym.len() as f64 / t.baud * rate) as i64;
            let k0 = (self.pos - i0).max(0);
            let k1 = cnt.min(self.pos + n - i0);
            let f = self.cfg.cfo_hz + t.offset_hz;
            for k in k0..k1 {
                let tt = k as f64 / rate;
                let p = tt * t.baud;
                let sy = (p as usize).min(t.sym.len() - 1);
                let fr = p - sy as f64;
                let mut a = t.sym[sy] as f64;
                if sy > 0 && fr < 0.1 {
                    let q = 0.5 - 0.5 * (PI * fr / 0.1).cos();
                    a = t.sym[sy - 1] as f64 * (1.0 - q) + t.sym[sy] as f64 * q;
                }
                let ph = 2.0 * PI * (f * ((i0 + k) as f64 / rate) + 0.5 * t.drift * tt * tt);
                out[(i0 + k - self.pos) as usize] += Complex32::new(
                    (self.amp * a * ph.cos()) as f32,
                    (self.amp * a * ph.sin()) as f32,
                );
            }
        }
        self.pos += n;
        let now = self.pos as f64 / rate;
        while self
            .live
            .front()
            .is_some_and(|t| t.start + t.dur() < now - 0.1)
        {
            self.live.pop_front();
        }
        if self.sigma > 0.0 {
            for o in out.iter_mut() {
                *o += self.noise.noise(self.sigma);
            }
        }
    }

    /// Seconds one full cycle of the four devices takes.
    pub fn cycle_sec(cfg: &SigfoxGenConfig) -> f64 {
        let baud = if cfg.baud == 600 { 600.0 } else { 100.0 };
        let gap = if cfg.gap_sec > 0.0 { cfg.gap_sec } else { 1.0 };
        test_devices()
            .iter()
            .map(|d| {
                let (c, _) =
                    proto::layout_for(d.payload.len(), d.single_bit, d.bit_value).unwrap_or((8, 0));
                let f = (PREAMBLE_BITS + proto::frame_bits_after_preamble(c) + 1) as f64 / baud;
                cfg.reps.clamp(1, 3) as f64 * (f + 0.5) + gap
            })
            .sum()
    }
}

impl Generator for SigfoxGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
