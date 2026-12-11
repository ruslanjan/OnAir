// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Argos test signal (port of `core/src/argos/argos_gen.cpp`). Nothing is transmitted; the platforms are made up.
//!
//! Uplink: PTT-A2 bursts of the test platforms (and optionally a burst of another modulation) with gaps, the frequency of each
//! platform stepping from one round to the next like a Doppler curve. Downlink: a continuous 400 bit/s Manchester phase modulated
//! carrier with HDLC frames between flags, with a Doppler curve.

use super::proto;
use crate::sarsat::tx::burst_samples;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct GenOptions {
    pub downlink: bool,
    /// Carrier over the noise in 2.4 kHz (dB); >= 99: no noise.
    pub snr_db: f64,
    pub seed: u64,
    /// Uplink: offset of all platforms from the dial (Hz).
    pub offset_hz: f64,
    /// Uplink: gap between bursts (s).
    pub gap_sec: f64,
    /// Uplink: frequency step of each platform from one round to the next (Hz).
    pub step_hz: f64,
    /// Uplink: add a burst of another modulation (QPSK) to each round.
    pub other: bool,
    /// Uplink: bit rate error, percent.
    pub rate_pct: f64,
    /// Downlink: +-pi/2 instead of +-1.1 rad.
    pub bpsk: bool,
    /// Downlink: NRZI coding of the HDLC bits.
    pub nrzi: bool,
    /// Downlink: Doppler curve, maximum (Hz), time constant (s) and time of closest approach (s).
    pub doppler_hz: f64,
    pub tau: f64,
    pub tca: f64,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            downlink: false,
            snr_db: 25.0,
            seed: 1,
            offset_hz: 0.0,
            gap_sec: 2.0,
            step_hz: 0.0,
            other: false,
            rate_pct: 0.0,
            bpsk: false,
            nrzi: false,
            doppler_hz: 0.0,
            tau: 60.0,
            tca: 40.0,
        }
    }
}

pub struct ArgosGen {
    mode: ModeId,
    o: GenOptions,
    rate: f64,
    amp: f32,
    sigma: f32,
    rng: Rng,
    pos: u64,
    // uplink
    bursts: VecDeque<(u64, Vec<Complex32>)>,
    next: u64,
    idx: usize,
    // downlink
    ph: f64,
    bits: VecDeque<u8>,
    bit_base: u64,
    lvl: u8,
    fidx: usize,
}

impl ArgosGen {
    pub fn new(mode: ModeId, rate: f64, o: &GenOptions) -> Self {
        let (mut amp, mut sigma) = (0.45f32, 0.0f32);
        if o.snr_db < 99.0 {
            let sig_rel = (rate / (2.0 * 2400.0 * 10f64.powf(o.snr_db / 10.0))).sqrt();
            amp = (0.85 / (4.0 * sig_rel)).min(0.45) as f32;
            sigma = (sig_rel * amp as f64) as f32;
        }
        ArgosGen {
            mode,
            o: o.clone(),
            rate,
            amp,
            sigma,
            rng: Rng::new(o.seed),
            pos: 0,
            bursts: VecDeque::new(),
            next: (1.0 * rate) as u64,
            idx: 0,
            ph: 0.0,
            bits: VecDeque::new(),
            bit_base: 0,
            lvl: 0,
            fidx: 0,
        }
    }

    fn schedule(&mut self) {
        let ptts = proto::test_ptts();
        let np = ptts.len() + self.o.other as usize;
        let i = self.idx % np;
        let round = (self.idx / np) as f64;
        let s = if let Some((id, data, nb, off)) = ptts.get(i) {
            let bits = proto::build_a2(proto::TEST_SYNC, ((nb - 24) / 32) as u32, *id, data, *nb);
            let f = self.o.offset_hz + off + self.o.step_hz * round;
            burst_samples(&bits, self.rate, f, self.o.rate_pct, false)
        } else {
            let f = self.o.offset_hz - 20_000.0;
            let sym: Vec<u64> = (0..200).map(|_| self.rng.next_u64() & 3).collect();
            let ns = ((proto::CARRIER_SEC + 0.4) * self.rate) as usize;
            (0..ns)
                .map(|j| {
                    let t = j as f64 / self.rate;
                    let m = if t < proto::CARRIER_SEC {
                        0.0
                    } else {
                        PI / 4.0
                            + PI / 2.0
                                * sym[((t - proto::CARRIER_SEC) * 400.0) as usize % sym.len()]
                                    as f64
                    };
                    let a = 2.0 * PI * f * t + m;
                    Complex32::new(a.cos() as f32, a.sin() as f32)
                })
                .collect()
        };
        let start = self.next;
        self.next = start + s.len() as u64 + (self.o.gap_sec.max(0.0) * self.rate) as u64;
        self.idx += 1;
        self.bursts.push_back((start, s));
    }

    fn uplink(&mut self, out: &mut [Complex32]) {
        out.fill(Complex32::default());
        let n = out.len() as u64;
        while self.next < self.pos + n {
            self.schedule();
        }
        for (start, s) in &self.bursts {
            let k0 = start.saturating_sub(self.pos);
            let k1 = (start + s.len() as u64).saturating_sub(self.pos).min(n);
            for k in k0..k1 {
                out[k as usize] += s[(self.pos + k - start) as usize] * self.amp;
            }
        }
        self.pos += n;
        while self
            .bursts
            .front()
            .is_some_and(|(s, b)| s + (b.len() as u64) < self.pos)
        {
            self.bursts.pop_front();
        }
    }

    fn refill(&mut self) {
        let fr = proto::test_downlink_frames();
        let mut v = Vec::new();
        for _ in 0..6 {
            for i in 0..8 {
                v.push((0x7E >> i & 1) as u8);
            }
        }
        v.extend(proto::hdlc_frame_bits(&fr[self.fidx % fr.len()]));
        self.fidx += 1;
        for b in v {
            if self.o.nrzi {
                if b == 0 {
                    self.lvl ^= 1;
                }
                self.bits.push_back(self.lvl);
            } else {
                self.bits.push_back(b);
            }
        }
    }

    fn downlink(&mut self, out: &mut [Complex32]) {
        let dev = if self.o.bpsk {
            PI / 2.0
        } else {
            proto::PHASE_DEV_RAD
        };
        for (i, v) in out.iter_mut().enumerate() {
            let t = (self.pos + i as u64) as f64 / self.rate;
            let d = t - self.o.tca;
            let dop = if self.o.doppler_hz == 0.0 {
                0.0
            } else {
                -self.o.doppler_hz * d / (d * d + self.o.tau * self.o.tau).sqrt()
            };
            self.ph += 2.0 * PI * (self.o.offset_hz + dop) / self.rate;
            if self.ph > PI {
                self.ph -= 2.0 * PI;
            } else if self.ph < -PI {
                self.ph += 2.0 * PI;
            }
            let h = (t * 2.0 * proto::BIT_RATE) as u64;
            let idx = (h / 2).saturating_sub(self.bit_base) as usize;
            while self.bits.len() <= idx {
                self.refill();
            }
            let b = self.bits[idx];
            let m = if (b != 0) == h.is_multiple_of(2) {
                dev
            } else {
                -dev
            };
            let a = self.ph + m;
            *v = Complex32::new(
                (self.amp as f64 * a.cos()) as f32,
                (self.amp as f64 * a.sin()) as f32,
            );
        }
        self.pos += out.len() as u64;
        let done = (self.pos as f64 / self.rate * proto::BIT_RATE) as u64;
        while self.bit_base + 1 < done && !self.bits.is_empty() {
            self.bits.pop_front();
            self.bit_base += 1;
        }
    }
}

impl Generator for ArgosGen {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        if self.o.downlink {
            self.downlink(out);
        } else {
            self.uplink(out);
        }
        self.rng.add_noise(out, self.sigma);
    }
}
