// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAVB test signal, after `core/src/kavb/kavb_txgen.cpp` and `kavb_synth.cpp`: callsign ONAIR, profile A (700 ksym/s 16-QAM 3/4), FEC
//! profile 1 (14 + 2), 3 s of synthetic video (80 % of what the link carries) and 96 kbit/s audio packets, a "KAVB de ONAIR" text packet every
//! 0.5 s, then 1 s of silence. Output at 2.8 Msps (4 samples per symbol of profile A), level 0.25.

use super::ID;
use super::av::{AvPacket, Packetiser, SyntheticAv, TYPE_TEXT, packet_bps};
use super::phy::{self, Profile, SPS};
use num_complex::Complex32;
use rusty_air_sdr_core::{Generator, ModeId};

const LEVEL: f32 = 0.25;
const EDGE: usize = 8;
const LEAD: usize = 96;
const FILE_PACKET: usize = 1200;

/// One transmission: the stream of `seconds` (or of `data` when given), chunk by chunk.
pub struct Sender {
    p: Profile,
    fec: usize,
    call: String,
    pk: Packetiser,
    syn: Option<SyntheticAv>,
    data: Vec<u8>,
    off: usize,
    file_seq: u16,
    id_seq: u16,
    sent_id: bool,
    id_at: usize,
    id_every: usize,
    seconds: f64,
    started: bool,
    pend: Vec<Complex32>,
    frames_out: usize,
    pub done: bool,
}

impl Sender {
    /// `data` empty: synthetic audio and video for `seconds`.
    pub fn new(profile: usize, fec: usize, call: &str, seconds: f64, data: &[u8]) -> Self {
        let p = Profile::new(profile, false);
        let pk = Packetiser::new(&p, fec);
        let max_pay = FILE_PACKET.min(pk.max_payload());
        let video =
            (0.8 * (packet_bps(&p, fec) - 96_000.0 * (240.0 + 14.0) / 240.0 - 2000.0) * 900.0
                / 910.0)
                .max(50e3);
        Sender {
            p,
            fec,
            call: call.into(),
            pk,
            syn: data
                .is_empty()
                .then(|| SyntheticAv::new(video, 96_000.0, max_pay)),
            data: data.to_vec(),
            off: 0,
            file_seq: 0,
            id_seq: 0,
            sent_id: false,
            id_at: 0,
            id_every: ((0.5 / p.frame_seconds()).round() as usize).max(1),
            seconds,
            started: false,
            pend: Vec::new(),
            frames_out: 0,
            done: false,
        }
    }

    fn next_packet(&mut self) -> Option<AvPacket> {
        if let Some(s) = self.syn.as_mut() {
            return (s.time() < self.seconds).then(|| s.next_packet());
        }
        if self.off >= self.data.len() {
            return None;
        }
        let len = FILE_PACKET
            .min(self.pk.max_payload())
            .min(self.data.len() - self.off);
        let pkt = AvPacket {
            kind: super::av::TYPE_DATA,
            stream: 1,
            seq: self.file_seq,
            payload: self.data[self.off..self.off + len].to_vec(),
        };
        self.file_seq = self.file_seq.wrapping_add(1);
        self.off += len;
        Some(pkt)
    }

    /// The next piece of the stream at 4 samples per symbol (empty when done).
    pub fn chunk(&mut self) -> Vec<Complex32> {
        if self.done {
            return Vec::new();
        }
        let mut out = Vec::new();
        let mut frames = Vec::new();
        let mut last = false;
        while frames.is_empty() {
            frames = self.pk.take_frames(false);
            if !frames.is_empty() {
                break;
            }
            if !self.sent_id || self.pk.frames_out - self.id_at >= self.id_every {
                self.sent_id = true;
                self.id_at = self.pk.frames_out;
                let id = AvPacket {
                    kind: TYPE_TEXT,
                    stream: 0,
                    seq: self.id_seq,
                    payload: format!("KAVB de {}", self.call).into_bytes(),
                };
                self.id_seq = self.id_seq.wrapping_add(1);
                self.pk.push(&id);
                continue;
            }
            if let Some(a) = self.next_packet() {
                self.pk.push(&a);
                continue;
            }
            frames = self.pk.take_frames(true);
            last = true;
            break;
        }
        if frames.is_empty() {
            out.extend(self.pend.drain(..).map(|v| v * LEVEL));
            out.extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), LEAD * SPS));
            self.done = true;
            return out;
        }
        let first = self.frames_out;
        self.frames_out += frames.len();
        let mut comb = phy::modulate(
            &self.p,
            &frames,
            self.fec,
            first & 0xFFFF,
            first % self.p.sweep_frames,
            EDGE,
            EDGE,
        );
        let e2 = 2 * EDGE * SPS;
        if self.started {
            for (c, p) in comb.iter_mut().zip(&self.pend) {
                *c += p;
            }
        } else {
            self.started = true;
            out.extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), LEAD * SPS));
        }
        if last {
            out.extend(comb);
            out.extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), LEAD * SPS));
            self.done = true;
        } else {
            let keep = e2.min(comb.len());
            self.pend = comb.split_off(comb.len() - keep);
            out.extend(comb);
        }
        for v in out.iter_mut() {
            *v *= LEVEL;
        }
        out
    }

    /// The whole transmission (for tests: keep it short).
    pub fn all(mut self) -> Vec<Complex32> {
        let mut out = Vec::new();
        while !self.done {
            out.extend(self.chunk());
        }
        out
    }
}

pub struct KavbGen {
    tx: Sender,
    cur: Vec<Complex32>,
    pos: usize,
    gap: usize,
}

impl Default for KavbGen {
    fn default() -> Self {
        Self::new()
    }
}

impl KavbGen {
    pub fn new() -> Self {
        KavbGen {
            tx: Sender::new(0, 1, "ONAIR", 3.0, &[]),
            cur: Vec::new(),
            pos: 0,
            gap: 0,
        }
    }
}

impl Generator for KavbGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.gap > 0 {
                let k = self.gap.min(out.len() - i);
                out[i..i + k].fill(Complex32::new(0.0, 0.0));
                self.gap -= k;
                i += k;
                continue;
            }
            if self.pos >= self.cur.len() {
                if self.tx.done {
                    self.tx = Sender::new(0, 1, "ONAIR", 3.0, &[]);
                    self.gap = 2_800_000;
                    continue;
                }
                self.cur = self.tx.chunk();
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
