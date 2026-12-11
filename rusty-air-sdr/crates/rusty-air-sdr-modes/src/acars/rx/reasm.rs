// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Multi-block message reassembly (port of core/include/dect2/acars/acars_reasm.h) and the decode of a message.
//!
//! A long message is sent as several blocks: every block but the last ends in ETB, the last in ETX. The blocks of one message
//! have the same address, label and (downlinks) message number, and a downlink's block sequence letter goes A, B, C ... The
//! ETB blocks are held, and one complete message is given when the ETX block arrives. When the next block does not come in
//! time, the partial message is given with the flag "incomplete".

use rusty_air_sdr_core::Decode;

/// Signal seconds without the next block before the partial message is given out.
pub const TIMEOUT_S: f64 = 45.0;
const MAX_PENDING: usize = 64;
const MAX_TEXT: usize = 8192;

/// One block (or a joined message), ready to become a decode.
#[derive(Clone, Debug, Default)]
pub struct Msg {
    pub mode: char,
    pub reg_raw: String,
    pub reg: String,
    pub label: String,
    pub label_name: String,
    pub block_id: u8,
    pub downlink: bool,
    pub ack: char,
    pub final_block: bool,
    /// Message number and block sequence letter (downlinks).
    pub msg_num: Option<(String, u8)>,
    pub flight: String,
    pub no_text: bool,
    pub text: String,
    pub decoded: String,
    pub fixed_bits: i32,
    pub level_db: f32,
}

impl Msg {
    /// The decode of a message of `blocks` blocks.
    pub fn decode(self, blocks: usize, incomplete: bool) -> Decode {
        let one_line: String = self
            .text
            .chars()
            .map(|c| if c.is_control() { ' ' } else { c })
            .collect();
        let one_line = one_line.split_whitespace().collect::<Vec<_>>().join(" ");
        let short: String = if one_line.chars().count() > 80 {
            one_line.chars().take(77).collect::<String>() + "..."
        } else {
            one_line
        };
        let mut summary = format!("MODE {} {} label {}", self.mode, self.reg_raw, self.label);
        if !self.flight.is_empty() {
            summary.push_str(&format!(" flight {}", self.flight));
        }
        if blocks > 1 || incomplete {
            summary.push_str(&format!(
                " ({blocks} blocks{})",
                if incomplete { ", incomplete" } else { "" }
            ));
        }
        if self.no_text && blocks == 1 {
            summary.push_str(" (no text)");
        } else if !short.is_empty() {
            summary.push_str(&format!(": {short}"));
        }
        let mut d = Decode::new(crate::acars::ID, summary)
            .field("mode", self.mode)
            .field("reg", self.reg)
            .field("label", &self.label)
            .field("label_name", self.label_name)
            .field("block_id", self.block_id as char)
            .field(
                "direction",
                if self.downlink { "downlink" } else { "uplink" },
            )
            .field("ack", self.ack)
            .field("final", self.final_block || blocks > 1);
        if let Some((num, seq)) = &self.msg_num {
            d = d
                .field("msg_num", format!("{num}{}", *seq as char))
                .field("flight", self.flight);
        }
        if blocks > 1 || incomplete {
            d = d.field("blocks", blocks).field("incomplete", incomplete);
        }
        d = d.field("text", self.text);
        if !self.decoded.is_empty() {
            d = d.field("decoded", self.decoded);
        }
        if self.fixed_bits > 0 {
            d = d.field("repaired_bits", self.fixed_bits);
        }
        d.field("level_db", format!("{:.1}", self.level_db))
    }
}

/// A message given out: the first block with all the text received, the block count, and whether blocks are missing.
pub struct Done {
    pub msg: Msg,
    pub blocks: usize,
    pub incomplete: bool,
}

struct Entry {
    key: (String, bool, String),
    msg_num: String,
    first: Msg,
    text: String,
    last_seen: f64,
    last_seq: u8,
    last_id: u8,
    blocks: usize,
    gap: bool,
}

impl Entry {
    fn finish(self, incomplete: bool) -> Done {
        let mut msg = self.first;
        msg.text.push_str(&self.text);
        Done {
            msg,
            blocks: self.blocks,
            incomplete,
        }
    }
}

/// What `feed` did with a block.
pub enum Fed {
    /// Not part of a multi-block message: show it as it is.
    Single(Box<Msg>),
    /// Held: nothing to show yet.
    Held,
    /// The whole message.
    Complete(Box<Done>),
}

#[derive(Default)]
pub struct Reassembler {
    pending: Vec<Entry>,
}

impl Reassembler {
    /// A block arrived at `now` (signal seconds). The messages cut off on the way (a timeout, a new message number of the same
    /// aircraft and label, a full table) go to `cut`; the caller shows them first.
    pub fn feed(&mut self, msg: Msg, now: f64, cut: &mut Vec<Done>) -> Fed {
        self.flush(now, cut);
        let key = (msg.reg.clone(), msg.downlink, msg.label.clone());
        let (num, seq) = msg.msg_num.clone().unwrap_or_default();
        let mut idx = self.pending.iter().position(|e| e.key == key);
        if let Some(i) = idx
            && msg.downlink
            && !self.pending[i].msg_num.is_empty()
            && !num.is_empty()
            && self.pending[i].msg_num != num
        {
            // another message of the same aircraft and label: the old one lost its end
            cut.push(self.pending.remove(i).finish(true));
            idx = None;
        }
        let Some(i) = idx else {
            if msg.final_block {
                return Fed::Single(Box::new(msg));
            }
            if self.pending.len() >= MAX_PENDING {
                cut.push(self.pending.remove(0).finish(true));
            }
            self.pending.push(Entry {
                key,
                msg_num: num,
                last_seen: now,
                last_seq: seq,
                last_id: msg.block_id,
                blocks: 1,
                gap: false,
                text: String::new(),
                first: msg,
            });
            return Fed::Held;
        };
        let e = &mut self.pending[i];
        if (seq != 0 && e.last_seq != 0 && seq == e.last_seq)
            || (seq == 0 && msg.block_id != 0 && msg.block_id == e.last_id)
        {
            // a repeat of the last block
            e.last_seen = now;
            return Fed::Held;
        }
        if seq != 0 && e.last_seq != 0 && (seq < e.last_seq || seq > e.last_seq + 1) {
            e.gap = true; // out of order, or a block was missed
        }
        if e.text.len() + msg.text.len() <= MAX_TEXT {
            e.text.push_str(&msg.text);
        } else {
            e.gap = true;
        }
        e.blocks += 1;
        e.last_seen = now;
        if seq != 0 {
            e.last_seq = seq;
        }
        e.last_id = msg.block_id;
        if !msg.final_block {
            return Fed::Held;
        }
        let e = self.pending.remove(i);
        let gap = e.gap;
        Fed::Complete(Box::new(e.finish(gap)))
    }

    /// Gives out the messages whose next block is overdue.
    pub fn flush(&mut self, now: f64, out: &mut Vec<Done>) {
        let mut i = 0;
        while i < self.pending.len() {
            let t = self.pending[i].last_seen;
            if now - t > TIMEOUT_S || now < t - 1.0 {
                out.push(self.pending.remove(i).finish(true));
            } else {
                i += 1;
            }
        }
    }

    pub fn pending(&self) -> usize {
        self.pending.len()
    }
}
