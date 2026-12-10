// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAWS test signal, after `core/src/kaws/kaws_synth.cpp` and `kaws_txgen.cpp`: callsign ONAIR, grid KO24RM, a chat message to CQ, then a short
//! beacon, then a full beacon with a position, each in its own burst of the chosen profile (P3 by default). The C++ waits for the next UTC slot of the
//! computer clock; the test signal here leaves 2 s of silence between bursts instead (the receiver does not need slots).

use super::dsp::{RATE, upconvert};
use super::frame::{self, BeaconFull, BeaconShort, Chat};
use super::rx::{ID, blocks_per_burst};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_kaws::{link, profile};

pub const GAP_S: f64 = 2.0;
pub const CALL: &str = "ONAIR";
pub const GRID: &str = "KO24RM";
pub const TEXT: &str = "RustyAirSDR KAWS test signal: chat from the real transmitter.";
pub const LAT: f64 = 54.687;
pub const LON: f64 = 25.28;

/// The message bits of pass `pass` (0 chat, 1 short beacon, 2 full beacon).
pub fn message(pass: usize) -> frame::Bits {
    match pass % 3 {
        0 => frame::encode_chat(&Chat {
            from: CALL.into(),
            to: "CQ".into(),
            first_message: true,
            text: TEXT.into(),
            ..Chat::default()
        }),
        1 => frame::encode_beacon_short(&BeaconShort {
            call: CALL.into(),
            grid: GRID.into(),
            power_step: 63,
            ..BeaconShort::default()
        }),
        _ => frame::encode_beacon_full(&BeaconFull {
            call: CALL.into(),
            grid: GRID.into(),
            lat: LAT,
            lon: LON,
            power_step: 140,
            link_quality: 0,
            text: "KAWS TEST".into(),
        }),
    }
}

/// The 12 kHz bursts of one message (one per group of blocks that fit a burst), each preceded by the gap.
pub fn bursts(p: usize, msg_id: u8, msg: &[u8], amp: f32) -> Vec<Vec<Complex32>> {
    let Some(pr) = profile::PROFILES.get(p) else {
        return Vec::new();
    };
    let blocks = frame::split_message(pr.k, msg_id & 15, msg);
    let per = blocks_per_burst(p);
    let mut out = Vec::new();
    for chunk in blocks.chunks(per) {
        let infos: Vec<Vec<u8>> = chunk.to_vec();
        if let Some(b) = link::build_burst(pr, &infos) {
            let mut v = vec![Complex32::new(0.0, 0.0); (GAP_S * RATE) as usize];
            v.extend(upconvert(&b, amp));
            out.push(v);
        }
    }
    out
}

pub struct KawsGen {
    profile: usize,
    pass: usize,
    cur: Vec<Complex32>,
    queue: Vec<Vec<Complex32>>,
    pos: usize,
}

impl Default for KawsGen {
    fn default() -> Self {
        Self::new()
    }
}

impl KawsGen {
    pub fn new() -> Self {
        Self::with_profile(3)
    }
    /// Profile 0..5 (the voice profiles 6, 7 are not sent: they need a speech codec).
    pub fn with_profile(p: usize) -> Self {
        KawsGen {
            profile: p.min(5),
            pass: 0,
            cur: Vec::new(),
            queue: Vec::new(),
            pos: 0,
        }
    }
}

impl Generator for KawsGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.pos >= self.cur.len() {
                if self.queue.is_empty() {
                    let m = message(self.pass);
                    self.queue = bursts(self.profile, (self.pass % 16) as u8, &m, 0.5);
                    self.queue.reverse();
                    self.pass += 1;
                    if self.queue.is_empty() {
                        out[i..].fill(Complex32::new(0.0, 0.0));
                        return;
                    }
                }
                self.cur = self.queue.pop().unwrap_or_default();
                self.pos = 0;
                continue;
            }
            let k = (out.len() - i).min(self.cur.len() - self.pos);
            out[i..i + k].copy_from_slice(&self.cur[self.pos..self.pos + k]);
            i += k;
            self.pos += k;
        }
    }
}
