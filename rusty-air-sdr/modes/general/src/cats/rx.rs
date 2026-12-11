// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CATS receiver (port of `core/src/cats/cats_rx.cpp`): a channel filter, the last 1.5 s searched every 0.5 s for packets (hard
//! decision first, then the LDPC soft decoders), repeats in the overlapping windows dropped, one decode per packet with the
//! identification, time, position, altitude, speed, heading and comment. The test signal sends a balloon packet and a packet with a
//! long comment (a TM2048 chunk) every 2 s.

use super::proto::{self as p, Builder, Packet};
use crate::common::{Level, Rng, add_noise, noise_var};
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus};
use rusty_air_sdr_dsp::ComplexFir;
use rusty_air_sdr_dsp::fir::lowpass_taps;

pub const ID: ModeId = ModeId("cats");
/// 8 samples per symbol.
pub const FS: f64 = 76_800.0;
const BUF: usize = (FS * 1.5) as usize;
const HOP: usize = (FS * 0.5) as usize;

pub struct CatsRx {
    fir: ComplexFir,
    ring: Vec<Complex32>,
    wr: usize,
    n_out: u64,
    /// Packets found: the key and the absolute sample index of their start (the windows overlap: each is seen up to three times).
    seen: Vec<(String, u64)>,
    level: Level,
    pending: Vec<Decode>,
    decodes: u64,
    last: String,
    tmp: Vec<Complex32>,
}

impl Default for CatsRx {
    fn default() -> Self {
        CatsRx::new()
    }
}

impl CatsRx {
    pub fn new() -> CatsRx {
        CatsRx {
            // +-4.8 kHz tones at 9600 bd: the signal sits within about +-10 kHz (the C++ receiver had no channel filter)
            fir: ComplexFir::new(lowpass_taps((11_500.0 / FS) as f32, (4_000.0 / FS) as f32)),
            ring: vec![Complex32::default(); BUF],
            wr: 0,
            n_out: 0,
            seen: Vec::new(),
            level: Level::default(),
            pending: Vec::new(),
            decodes: 0,
            last: String::new(),
            tmp: Vec::new(),
        }
    }

    fn search(&mut self) {
        let w: Vec<Complex32> = (0..BUF).map(|i| self.ring[(self.wr + i) % BUF]).collect();
        let start = self.n_out - BUF as u64;
        self.seen.retain(|s| s.1 + 2 * BUF as u64 > start);
        for (at, pk) in p::demodulate(&w, FS) {
            let at = start + at as u64;
            let key = format!(
                "{}-{}|{}|{:.6}|{:.6}|{}|{}",
                pk.callsign, pk.ssid, pk.unix_time, pk.lat, pk.lon, pk.comment, pk.whiskers
            );
            // the same packet again: the same start within 10 ms (an identical packet sent later is a new one)
            if self
                .seen
                .iter()
                .any(|s| s.0 == key && s.1.abs_diff(at) < (FS * 0.01) as u64)
            {
                continue;
            }
            self.seen.push((key, at));
            self.emit(&pk);
        }
    }

    fn emit(&mut self, pk: &Packet) {
        let who = if pk.has_id {
            format!("{}-{}", pk.callsign, pk.ssid)
        } else {
            "?".to_owned()
        };
        let mut sum = who.clone();
        if pk.has_gps {
            sum += &format!(": {:.5}, {:.5}, {:.0} m", pk.lat, pk.lon, pk.alt_m);
        }
        if !pk.comment.is_empty() {
            let c: String = pk.comment.chars().take(60).collect();
            sum += &format!(" \"{c}\"");
        }
        let mut d = Decode::new(ID, sum)
            .field("callsign", &pk.callsign)
            .field("ssid", pk.ssid)
            .field("whiskers", pk.whiskers);
        if pk.has_id {
            d = d.field("icon", pk.icon);
        }
        if pk.has_time {
            d = d.field("unix_time", pk.unix_time);
        }
        if pk.has_gps {
            d = d
                .field("altitude_m", format!("{:.1}", pk.alt_m))
                .field("speed_mps", format!("{:.1}", pk.speed_mps))
                .field("heading_deg", format!("{:.1}", pk.heading_deg))
                .field("accuracy_m", pk.err_m)
                .at(pk.lat, pk.lon);
        }
        if !pk.comment.is_empty() {
            d = d.field("comment", &pk.comment);
        }
        self.last = who;
        self.pending.push(d);
        self.decodes += 1;
    }
}

impl Receiver for CatsRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.level.update(iq);
        self.tmp.clear();
        self.tmp.extend(iq.iter().map(|&x| {
            if x.re.is_finite() && x.im.is_finite() {
                x
            } else {
                Complex32::default()
            }
        }));
        let mut t = std::mem::take(&mut self.tmp);
        self.fir.process_in_place(&mut t);
        for &v in &t {
            self.ring[self.wr] = if v.re.is_finite() && v.im.is_finite() {
                v
            } else {
                Complex32::default()
            };
            self.wr = (self.wr + 1) % BUF;
            self.n_out += 1;
            if self.n_out >= BUF as u64 && self.n_out.is_multiple_of(HOP as u64) {
                self.search();
            }
        }
        self.tmp = t;
        out.decodes.append(&mut self.pending);
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: false,
            level_db: self.level.db,
            snr_db: None,
            text: if self.decodes == 0 {
                "CATS: 2-FSK 9600 bd, deviation 4.8 kHz, LDPC rate 1/2; listening".into()
            } else {
                format!("CATS: {} packets, last from {}", self.decodes, self.last)
            },
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        *self = CatsRx::new();
    }
}

/// The test packets: a balloon (identification, time, position at 30 km, comment), and a ground station with a long comment.
pub fn test_packets() -> Vec<Vec<u8>> {
    let mut a = Builder::default();
    a.add_id("TEST", 1, 3);
    a.add_time(1_767_225_600);
    a.add_gps(52.25, -1.5, 30123.0, 5, 90.0, 12.5);
    a.add_comment("RustyAirSDR test balloon");
    let mut b = Builder::default();
    b.add_id("N0CALL", 0, 1);
    b.add_comment(&"CATS ground station of the RustyAirSDR test signal, a comment long enough for the TM2048 code. ".repeat(2));
    vec![p::encode_frame(&a.semi), p::encode_frame(&b.semi)]
}

/// Test signal: the packets one after the other, one every second, amplitude 0.25, over noise (`snr_db` in 9.6 kHz).
pub struct CatsGen {
    sig: Vec<Complex32>,
    pos: usize,
    rng: Rng,
    var: f32,
}

impl CatsGen {
    pub fn new(snr_db: Option<f32>, seed: u64) -> CatsGen {
        let mut sig = Vec::new();
        for f in test_packets() {
            let mut s = p::modulate(&f, FS, 0.0);
            s.resize(FS as usize, Complex32::default());
            sig.extend(s);
        }
        sig.iter_mut().for_each(|v| *v *= 0.25);
        CatsGen {
            sig,
            pos: 0,
            rng: Rng::new(seed),
            var: snr_db.map_or(0.0, |s| noise_var(0.25, s, 9_600.0, FS)),
        }
    }
}

impl Generator for CatsGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.sig[self.pos];
            self.pos = (self.pos + 1) % self.sig.len();
        }
        add_noise(&mut self.rng, out, self.var);
    }
}
