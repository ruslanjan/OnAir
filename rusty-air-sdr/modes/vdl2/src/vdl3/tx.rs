// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VDL Mode 3 test signal: D8PSK bursts in the formats of ICAO Annex 10 Vol III 6.4.4 (training sequences S1, S1*, S2, S2*, Golay
//! coded management bursts, V/D bursts with a Reed-Solomon (72,62) data word or stand-in voice bits). Synthetic content: the slot timing
//! (an M burst then a V/D burst in each 30 ms slot, 4 slots per 120 ms frame) and the values of the system data and header bits are
//! made up, because their definitions are in ICAO Doc 9805, which is not public. Voice bursts carry random bits in place of vocoder
//! frames. SNR is Es/N0 of the ground station's bursts (signal power over the noise in 10.5 kHz).

use super::proto::*;
use super::rx::RATE;
use crate::common::Rng;
use crate::d8psk::{PulseTable, SYMBOL_RATE, Wave};
use rusty_air_sdr_core::{Complex32, Generator};
use std::collections::VecDeque;
use std::f64::consts::PI;

const SLOT_SEC: f64 = 0.030;
/// Quiet symbols between the end of the M burst and the V/D training (made up).
const GAP_SYMS: usize = 12;
const AMP: f64 = 0.1;

#[derive(Clone, Debug)]
pub struct Options {
    pub seed: u64,
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// Carrier drift, Hz per second.
    pub drift_hz_s: f64,
    pub clock_ppm: f64,
    /// Each aircraft's own carrier offset, up to this.
    pub aircraft_spread_hz: f64,
    /// Aircraft bursts this much (and up to 6 dB more) below the ground station.
    pub aircraft_level_db: f64,
    /// A second ground station 25 kHz above, overlapping in time.
    pub adjacent: bool,
    /// Data bursts carry this text, then a counter.
    pub text: String,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            seed: 1,
            snr_db: 30.0,
            cfo_hz: 0.0,
            drift_hz_s: 0.0,
            clock_ppm: 0.0,
            aircraft_spread_hz: 300.0,
            aircraft_level_db: -6.0,
            adjacent: false,
            text: "VDL3 TEST".into(),
        }
    }
}

/// A burst sent.
#[derive(Clone, Debug)]
pub struct Sent {
    /// Seconds: the centre of the first training symbol.
    pub t: f64,
    pub kind: Kind,
    pub info: Vec<u32>,
    pub data: Vec<u8>,
    pub voice: Vec<u8>,
    /// Relative to the ground station.
    pub level_db: f64,
    pub car_off_hz: f64,
    /// Relative to the receiver's channel.
    pub chan_hz: f64,
}

pub struct Vdl3Gen {
    o: Options,
    rng: Rng,
    noise: Rng,
    table: PulseTable,
    slot: u64,
    phase: u8,
    vd_at: f64,
    counter: u32,
    next: Option<Sent>,
    active: VecDeque<Wave>,
    pos: u64,
    fs_eff: f64,
    sigma: f32,
    /// Every burst made so far (for the tests), at most the last 10 000.
    pub sent: VecDeque<Sent>,
}

impl Vdl3Gen {
    pub fn new(o: Options) -> Vdl3Gen {
        let sigma = if o.snr_db < 90.0 {
            let n = AMP * AMP / 10f64.powf(o.snr_db / 10.0);
            (n * RATE / SYMBOL_RATE / 2.0).sqrt() as f32
        } else {
            0.0
        };
        Vdl3Gen {
            rng: Rng::new(o.seed.wrapping_mul(2654435761).wrapping_add(12345)),
            noise: Rng::new(o.seed ^ 0xA5A5),
            table: PulseTable::new(),
            slot: 0,
            phase: 0,
            vd_at: 0.0,
            counter: 0,
            next: None,
            active: VecDeque::new(),
            pos: 0,
            fs_eff: RATE * (1.0 + o.clock_ppm * 1e-6),
            sigma,
            sent: VecDeque::new(),
            o,
        }
    }

    fn aircraft(&mut self, b: &mut Sent) {
        b.level_db = self.o.aircraft_level_db - self.rng.below(60) as f64 / 10.0;
        b.car_off_hz = self.rng.range(-1.0, 1.0) * self.o.aircraft_spread_hz;
    }

    fn traffic(&mut self) -> Sent {
        let t0 = self.slot as f64 * SLOT_SEC + 0.002;
        let mut b = Sent {
            t: t0,
            kind: Kind::MUplink,
            info: Vec::new(),
            data: Vec::new(),
            voice: Vec::new(),
            level_db: 0.0,
            car_off_hz: 0.0,
            chan_hz: 0.0,
        };
        if self.phase == 0 {
            const PATTERN: [Kind; 12] = [
                Kind::MUplink,
                Kind::MUplink,
                Kind::MUplink,
                Kind::MDownlink,
                Kind::MUplink,
                Kind::PollResponse,
                Kind::MUplink,
                Kind::NetEntry,
                Kind::MUplink3T,
                Kind::MUplink,
                Kind::Handoff,
                Kind::MDownlink,
            ];
            b.kind = PATTERN[(self.slot % 12) as usize];
            b.info = (0..b.kind.golay_words())
                .map(|_| self.rng.below(4096) as u32)
                .collect();
            if !b.kind.is_uplink() {
                self.aircraft(&mut b);
            }
            if b.kind == Kind::MUplink3T {
                // a 3T M burst fills most of the slot: no V/D after it
                self.slot += 1;
                return b;
            }
            self.vd_at =
                t0 + (SYNC_SYMS + b.kind.payload_symbols() + GAP_SYMS) as f64 / SYMBOL_RATE;
            self.phase = 1;
            return b;
        }
        if self.phase == 1 {
            b.t = self.vd_at;
            let data = self.slot % 3 != 2;
            b.kind = if data { Kind::VdData } else { Kind::VdVoice };
            b.info = vec![self.rng.below(4096) as u32];
            if data {
                self.counter += 1;
                let mut s = format!("{} {:06}", self.o.text, self.counter).into_bytes();
                s.truncate(RS_K);
                b.data = s;
            } else {
                b.voice = (0..VD_BITS).map(|_| self.rng.below(2) as u8).collect();
            }
            if self.slot & 1 == 1 {
                self.aircraft(&mut b);
            }
            if self.o.adjacent {
                self.phase = 2;
            } else {
                self.phase = 0;
                self.slot += 1;
            }
            return b;
        }
        // the adjacent ground station: a data burst that overlaps this slot in time, 25 kHz above
        b.t = t0 + 0.001;
        b.kind = Kind::VdData;
        b.info = vec![self.rng.below(4096) as u32];
        b.data = b"ADJACENT".to_vec();
        b.chan_hz = 25_000.0;
        self.phase = 0;
        self.slot += 1;
        b
    }

    fn schedule(&mut self, until_s: f64) {
        loop {
            let b = match self.next.take() {
                Some(b) => b,
                None => self.traffic(),
            };
            if b.t * self.fs_eff >= until_s {
                self.next = Some(b);
                return;
            }
            let mut w = Wave::new(&[], &burst_bits(b.kind, &b.info, &b.data, &b.voice));
            w.start = b.t * self.fs_eff;
            w.car_hz = b.chan_hz + b.car_off_hz + self.o.cfo_hz + self.o.drift_hz_s * b.t;
            w.amp = AMP * 10f64.powf(b.level_db / 20.0);
            w.phase = 2.0 * PI * self.rng.uni();
            self.active.push_back(w);
            self.sent.push_back(b);
            if self.sent.len() > 10_000 {
                self.sent.pop_front();
            }
        }
    }
}

impl Generator for Vdl3Gen {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        super::ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        for c in out.chunks_mut(16384) {
            c.fill(Complex32::default());
            let s0 = self.pos as f64;
            let s1 = s0 + c.len() as f64;
            self.schedule(s1 + 0.05 * self.fs_eff);
            for w in &self.active {
                if w.start - 10.0 * self.fs_eff / SYMBOL_RATE < s1 && w.end_sample(self.fs_eff) > s0
                {
                    w.render(&self.table, c, self.pos as i64, self.fs_eff);
                }
            }
            let fs = self.fs_eff;
            self.active.retain(|w| w.end_sample(fs) >= s1);
            crate::common::add_noise(c, self.sigma, &mut self.noise);
            self.pos += c.len() as u64;
        }
    }
}
