// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAPP test signal, after `core/src/kapp/kapp_synth.cpp` and `kapp_txgen.cpp`: callsign ONAIR, profile P2 (QPSK 1/2), three text messages in
//! turn, each sent once one-way (no ACK requested) in bursts of at most 1 s, 30 ms of silence around each burst and 0.4 s between messages.

use super::frame::{self, BurstSpec, RATE};
use super::rx::ID;
use num_complex::Complex32;
use rusty_air_sdr_core::{Generator, ModeId};

pub const TEXTS: [&str; 3] = [
    "RustyAirSDR KAPP test signal: message one. Selective-repeat packets, sent by the real transmitter.",
    "RustyAirSDR KAPP test signal: message two. A receiver that joins late gets the next one.",
    "RustyAirSDR KAPP test signal: message three, then the first again.",
];
const LEVEL: f32 = 0.35;
const GAP_S: f64 = 0.03;
const PASS_GAP_S: f64 = 0.4;

/// The bursts (with their gaps) of one message.
pub fn message_signal(call: &str, profile: usize, msg: &[u8], seq0: &mut u32) -> Vec<Complex32> {
    let Some(p) = frame::profile(profile) else {
        return Vec::new();
    };
    let cap = p.payload_bytes;
    let dc = (cap - frame::ARQ_HEADER).min(255);
    let per = p.max_blocks_for_ms(1000.0).clamp(1, frame::MAX_BLOCKS);
    let gap = vec![Complex32::new(0.0, 0.0); (GAP_S * RATE) as usize];
    let mut out = Vec::new();
    let mut off = 0usize;
    while off < msg.len() {
        let mut spec = BurstSpec {
            callsign: call.into(),
            profile,
            ..BurstSpec::default()
        };
        let mut has_last = false;
        for _ in 0..per {
            if off >= msg.len() {
                break;
            }
            let len = dc.min(msg.len() - off);
            let last = off + len == msg.len();
            match frame::pack_arq_block(off as u32, last, &msg[off..off + len], cap) {
                Some(b) => spec.payload.extend(b),
                None => return out,
            }
            off += len;
            has_last |= last;
        }
        spec.flags = if has_last { frame::FLAG_FINAL } else { 0 };
        *seq0 = (*seq0 + 1) & 63;
        spec.seq = *seq0;
        out.extend_from_slice(&gap);
        out.extend(frame::build_burst(&spec).iter().map(|v| v * LEVEL));
        out.extend_from_slice(&gap);
    }
    out.extend(std::iter::repeat_n(
        Complex32::new(0.0, 0.0),
        (PASS_GAP_S * RATE) as usize,
    ));
    out
}

pub struct KappGen {
    profile: usize,
    pass: usize,
    seq: u32,
    cur: Vec<Complex32>,
    pos: usize,
}

impl Default for KappGen {
    fn default() -> Self {
        Self::new()
    }
}

impl KappGen {
    pub fn new() -> Self {
        Self::with_profile(2)
    }
    pub fn with_profile(p: usize) -> Self {
        KappGen {
            profile: p.min(8),
            pass: 0,
            seq: 0,
            cur: Vec::new(),
            pos: 0,
        }
    }
}

impl Generator for KappGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.pos >= self.cur.len() {
                let t = TEXTS[self.pass % 3];
                self.pass += 1;
                self.cur = message_signal("ONAIR", self.profile, t.as_bytes(), &mut self.seq);
                self.pos = 0;
                if self.cur.is_empty() {
                    out[i..].fill(Complex32::new(0.0, 0.0));
                    return;
                }
                continue;
            }
            let k = (out.len() - i).min(self.cur.len() - self.pos);
            out[i..i + k].copy_from_slice(&self.cur[self.pos..self.pos + k]);
            i += k;
            self.pos += k;
        }
    }
}
