// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MOBITEX receiver (after core/src/mobitex/mobitex_rcv.cpp): a 12.5 kHz channel filter, the FM discriminator summed over one symbol
//! (8 samples at 64 kHz, 8 kbit/s), its sign is the bit, and eight frame hunters, one per symbol phase, read those bits.
//!
//! Changes from the C++: the discriminator's mean (a carrier offset) is taken off before the sign (the C++ slices at 0 Hz, so a few hundred Hz of
//! tuning error broke it); the eight hunters find the same frame several times, so only the copy with the most good blocks is reported
//! (the C++ listed every copy).

use super::hunter::{Frame, Hunter, LEARN_FRAMES};
use crate::util::{self, ascii, hex};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_dsp::{ComplexFir, fir};

/// Input rate.
pub const RATE: f64 = 64_000.0;
/// Samples per symbol.
pub const SPS: usize = 8;
/// Frames listed in the table.
const TABLE_ROWS: usize = 50;

pub struct MobitexReceiver {
    id: ModeId,
    chan: ComplexFir,
    prev: Complex32,
    ring: [f32; SPS],
    rpos: usize,
    sum: f32,
    dc: f32,
    n: u64,
    hunters: Vec<Hunter>,
    found: Vec<Frame>,
    /// The best copy of a frame, held until no other hunter can still report the same frame: (sample index of its end, frame).
    pending: Option<(u64, Frame)>,
    learned: Vec<u16>,
    rows: Vec<Vec<String>>,
    blocks_ok: u64,
    blocks_bad: u64,
    frames: u64,
    power: f64,
    np: u64,
    level: f32,
    last_frame_at: Option<u64>,
    table_dirty: bool,
}

impl MobitexReceiver {
    pub fn new(id: ModeId) -> Self {
        // +-2 kHz deviation and 8 kbit/s: Carson's bandwidth is about 12 kHz
        let taps = fir::lowpass_taps(6_500.0 / RATE as f32, 3_000.0 / RATE as f32);
        MobitexReceiver {
            id,
            chan: ComplexFir::new(taps),
            prev: Complex32::default(),
            ring: [0.0; SPS],
            rpos: 0,
            sum: 0.0,
            dc: 0.0,
            n: 0,
            hunters: (0..SPS).map(|_| Hunter::new()).collect(),
            found: Vec::new(),
            pending: None,
            learned: Vec::new(),
            rows: Vec::new(),
            blocks_ok: 0,
            blocks_bad: 0,
            frames: 0,
            power: 0.0,
            np: 0,
            level: -200.0,
            last_frame_at: None,
            table_dirty: false,
        }
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let x = util::clean(x);
            self.power += f64::from(x.norm_sqr());
            self.np += 1;
            if self.np >= RATE as u64 / 4 {
                self.level = util::db(self.power / self.np as f64);
                self.power = 0.0;
                self.np = 0;
            }
            let y = self.chan.process_sample(x);
            let d = y * self.prev.conj();
            self.prev = y;
            let f = if d.norm_sqr() > 1e-30 {
                d.im.atan2(d.re)
            } else {
                0.0
            };
            let f = if f.is_finite() { f } else { 0.0 };
            // the carrier offset: a slow mean of the discriminator (MOBITEX data is scrambled and the preamble alternates)
            self.dc += (f - self.dc) / 2048.0;
            self.sum += f - self.ring[self.rpos];
            self.ring[self.rpos] = f;
            self.rpos = (self.rpos + 1) % SPS;
            if !self.sum.is_finite() {
                self.sum = self.ring.iter().sum();
            }
            let bit = u8::from(self.sum - SPS as f32 * self.dc > 0.0);
            let phase = (self.n % SPS as u64) as usize;
            self.hunters[phase].push_bit(bit, &mut self.found);
            self.n += 1;
            if !self.found.is_empty() {
                let mut found = std::mem::take(&mut self.found);
                for f in found.drain(..) {
                    self.offer(f, out);
                }
                self.found = found;
            }
            if let Some((end, _)) = &self.pending
                && self.n > end + 2 * SPS as u64
                && let Some((end, f)) = self.pending.take()
            {
                self.emit(end, f, out);
            }
        }
        if self.table_dirty {
            self.table_dirty = false;
            out.tables.push(TableOut {
                key: "mobitex_frames".into(),
                title: "MOBITEX frames".into(),
                columns: [
                    "time s", "sync", "base", "control", "blocks", "CRC ok", "text",
                ]
                .iter()
                .map(|s| s.to_string())
                .collect(),
                rows: self.rows.clone(),
            });
        }
    }

    /// A frame from one hunter: the same frame from a neighbouring phase ends within a symbol or two of it.
    fn offer(&mut self, f: Frame, out: &mut RxOutput) {
        let end = self.n;
        match self.pending.take() {
            Some((pe, pf)) if end <= pe + 2 * SPS as u64 => {
                if f.crc_ok > pf.crc_ok {
                    self.pending = Some((end, f));
                } else {
                    self.pending = Some((pe, pf));
                }
            }
            Some((pe, pf)) => {
                self.emit(pe, pf, out);
                self.pending = Some((end, f));
            }
            None => self.pending = Some((end, f)),
        }
    }

    fn emit(&mut self, end: u64, mut f: Frame, out: &mut RxOutput) {
        // the sync word has no FEC: a word within two bits of a learned one is that one
        if !self.learned.contains(&f.sync)
            && let Some(&s) = self
                .learned
                .iter()
                .find(|&&s| (s ^ f.sync).count_ones() <= 2)
        {
            f.sync = s;
        }
        self.frames += 1;
        self.blocks_ok += f.crc_ok as u64;
        self.blocks_bad += (f.blocks - f.crc_ok) as u64;
        self.last_frame_at = Some(end);
        // a sync word learned by one hunter is known to all of them
        for h in &self.hunters {
            for &s in h.syncs() {
                if !self.learned.contains(&s) && self.learned.len() < 16 {
                    self.learned.push(s);
                }
            }
        }
        for h in &mut self.hunters {
            for &s in &self.learned {
                h.add_sync(s);
            }
        }
        let t = end as f64 / RATE;
        let summary = format!(
            "MOBITEX base {} sync {:04X}: {} block{}, {} CRC ok: {}",
            f.base,
            f.sync,
            f.blocks,
            if f.blocks == 1 { "" } else { "s" },
            f.crc_ok,
            ascii(&f.data).trim_end_matches('.')
        );
        let good: String = f.good.iter().map(|&g| if g { '+' } else { '-' }).collect();
        let d = Decode::new(self.id, summary)
            .field("sync", format!("{:04X}", f.sync))
            .field("sync learned", self.learned.contains(&f.sync))
            .field("base", f.base)
            .field("control", f.control)
            .field("blocks", f.blocks)
            .field("crc ok", f.crc_ok)
            .field("block crc", good)
            .field("hex", hex(&f.data))
            .field("ascii", ascii(&f.data));
        out.decodes.push(d);
        self.rows.insert(
            0,
            vec![
                format!("{t:.2}"),
                format!("{:04X}", f.sync),
                f.base.to_string(),
                f.control.to_string(),
                f.blocks.to_string(),
                f.crc_ok.to_string(),
                ascii(&f.data),
            ],
        );
        self.rows.truncate(TABLE_ROWS);
        self.table_dirty = true;
    }

    pub fn status(&self) -> RxStatus {
        let recent = self
            .last_frame_at
            .is_some_and(|e| self.n.saturating_sub(e) < 5 * RATE as u64);
        let syncs: Vec<String> = self.learned.iter().map(|s| format!("{s:04X}")).collect();
        RxStatus {
            locked: recent,
            level_db: self.level,
            snr_db: None,
            text: format!(
                "MOBITEX 8 kbit/s: {} frames, blocks {} ok / {} bad; syncs learned ({}+ frames): {}",
                self.frames,
                self.blocks_ok,
                self.blocks_bad,
                LEARN_FRAMES,
                if syncs.is_empty() {
                    "none".to_string()
                } else {
                    syncs.join(" ")
                }
            ),
            decodes: self.frames,
        }
    }
}
