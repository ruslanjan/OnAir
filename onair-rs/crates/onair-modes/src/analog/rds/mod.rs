// SPDX-License-Identifier: GPL-3.0-or-later
//! RDS data layer (IEC 62106): 26-bit blocks with the (26,16) shortened cyclic
//! code and offset words, block synchronisation, groups, and the programme
//! service name (PS, groups 0A/0B) and radiotext (RT, groups 2A/2B).
//!
//! Port of `core/src/fm/fm_rds.cpp` (the sync, the burst error correction and
//! the PS/RT collection). A block with a burst error of one or two bits is
//! corrected; its group is used only when the same group came before (`ec`).

mod ec;
mod encoder;
#[cfg(test)]
mod tests;

use ec::{Seen, rem};
pub use encoder::RdsEncoder;

/// Generator polynomial x^10 + x^8 + x^7 + x^5 + x^4 + x^3 + 1.
const POLY: u32 = 0x5B9;
/// Offset words A, B, C, C', D.
pub const OFFSET_A: u32 = 0x0FC;
pub const OFFSET_B: u32 = 0x198;
pub const OFFSET_C: u32 = 0x168;
pub const OFFSET_C2: u32 = 0x350;
pub const OFFSET_D: u32 = 0x1B4;
const OFFSETS: [u32; 5] = [OFFSET_A, OFFSET_B, OFFSET_C, OFFSET_C2, OFFSET_D];

/// Syndrome of a received 26-bit block (equals the offset word when clean).
pub fn syndrome(block: u32) -> u32 {
    rem(block & 0x3FF_FFFF, 26)
}

/// A 26-bit block: 16 information bits then the checkword plus the offset word.
pub fn encode_block(info: u16, offset: u32) -> u32 {
    let v = (info as u32) << 10;
    v | ((rem(v, 26) ^ offset) & 0x3FF)
}

/// Block position (0 = A, 1 = B, 2 = C/C', 3 = D) of a syndrome, if any.
fn position_of(syn: u32) -> Option<usize> {
    match OFFSETS.iter().position(|&o| o == syn)? {
        3 => Some(2),
        4 => Some(3),
        p => Some(p),
    }
}

/// The offset word of a block position (C for position 2).
fn offset_of_pos(pos: usize) -> u32 {
    OFFSETS[if pos == 3 { 4 } else { pos }]
}

fn block_ok(syn: u32, pos: usize) -> bool {
    match pos {
        0 => syn == OFFSET_A,
        1 => syn == OFFSET_B,
        2 => syn == OFFSET_C || syn == OFFSET_C2,
        _ => syn == OFFSET_D,
    }
}

/// The text of a PS or RT buffer: printable ASCII as is, anything else '?'.
/// (The C++ maps 0x80..0xFF through the EBU Latin table and detects GB2312;
/// not ported in this slice.)
fn rds_char(c: u8) -> char {
    if (0x20..0x7F).contains(&c) {
        c as char
    } else {
        '?'
    }
}

/// Something new that the decoder completed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RdsEvent {
    /// A complete programme service name (changed from the last one).
    Ps { pi: Option<u16>, ps: String },
    /// A complete radiotext (changed from the last one).
    Rt { pi: Option<u16>, rt: String },
}

/// Bits in, PS / RT out.
#[derive(Debug, Clone)]
pub struct RdsDecoder {
    reg: u32,
    bit_no: u64,
    synced: bool,
    cnt: u32,
    expect: usize,
    bad_run: u32,
    hits: Vec<(u64, usize)>,
    blk: [u16; 4],
    /// Each block of the group: 0 = clean, 1 = corrected, 2 = bad.
    err: [u8; 4],
    raw_hash: u32,
    seen: Seen,
    /// Blocks while synchronised: clean, corrected, bad.
    pub blocks_good: u64,
    pub blocks_corrected: u64,
    pub blocks_bad: u64,
    /// Programme identification of the last block A (or C').
    pub pi: Option<u16>,
    pub pty: u8,
    pub ps: String,
    pub rt: String,
    ps_buf: [u8; 8],
    ps_seen: u8,
    rt_buf: [u8; 64],
    rt_seen: u16,
    rt_ab: Option<(bool, bool)>,
    /// Groups with good blocks B and D.
    pub groups: u64,
    /// Share of good blocks while synchronised (0 ..= 100, smoothed).
    pub ok_pct: f32,
    events: Vec<RdsEvent>,
}

impl Default for RdsDecoder {
    fn default() -> Self {
        RdsDecoder {
            reg: 0,
            bit_no: 0,
            synced: false,
            cnt: 0,
            expect: 0,
            bad_run: 0,
            hits: Vec::with_capacity(8),
            blk: [0; 4],
            err: [2; 4],
            raw_hash: 0,
            seen: Seen::default(),
            blocks_good: 0,
            blocks_corrected: 0,
            blocks_bad: 0,
            pi: None,
            pty: 0,
            ps: String::new(),
            rt: String::new(),
            ps_buf: [b' '; 8],
            ps_seen: 0,
            rt_buf: [b' '; 64],
            rt_seen: 0,
            rt_ab: None,
            groups: 0,
            ok_pct: 0.0,
            events: Vec::new(),
        }
    }
}

impl RdsDecoder {
    pub fn reset(&mut self) {
        *self = RdsDecoder::default();
    }

    /// True while block boundaries are known.
    pub fn synced(&self) -> bool {
        self.synced
    }

    /// Take the events completed since the last call.
    pub fn drain_events(&mut self) -> std::vec::Drain<'_, RdsEvent> {
        self.events.drain(..)
    }

    /// Push one data bit (after the differential decoding).
    pub fn push_bit(&mut self, bit: bool) {
        self.reg = ((self.reg << 1) | bit as u32) & 0x3FF_FFFF;
        self.bit_no += 1;
        if self.synced {
            self.cnt += 1;
            if self.cnt < 26 {
                return;
            }
            self.cnt = 0;
            let syn = syndrome(self.reg);
            let mut w = self.reg;
            let e: u8 = if block_ok(syn, self.expect) {
                self.blocks_good += 1;
                self.bad_run = 0;
                0
            } else if let Some(fixed) = ec::correct(w, syn, self.expect) {
                // a corrected block neither ends nor extends a run of bad blocks
                w = fixed;
                self.blocks_corrected += 1;
                1
            } else {
                self.blocks_bad += 1;
                self.bad_run += 1;
                2
            };
            self.ok_pct += (if e < 2 { 100.0 } else { 0.0 } - self.ok_pct) * 0.05;
            self.block(w, e, self.expect, self.reg);
            self.expect = (self.expect + 1) & 3;
            // About two seconds without a good block: the boundaries are lost.
            if self.bad_run >= 24 {
                self.synced = false;
                self.ok_pct = 0.0;
                self.hits.clear();
            }
            return;
        }
        // Acquisition: two blocks a whole number of blocks apart (up to six)
        // whose offset words are in the right order fix the boundaries.
        let Some(p) = position_of(syndrome(self.reg)) else {
            return;
        };
        let now = self.bit_no;
        let found = self.hits.iter().any(|&(at, pos)| {
            let d = now - at;
            d != 0 && d.is_multiple_of(26) && d / 26 <= 6 && (pos + (d / 26) as usize) & 3 == p
        });
        if found {
            self.synced = true;
            self.cnt = 0;
            self.bad_run = 0;
            self.ok_pct = 50.0;
            self.hits.clear();
            self.err = [2; 4];
            self.blocks_good += 1;
            self.block(self.reg, 0, p, self.reg);
            self.expect = (p + 1) & 3;
            return;
        }
        self.hits.retain(|&(at, _)| now - at <= 6 * 26);
        if self.hits.len() >= 8 {
            self.hits.remove(0);
        }
        self.hits.push((now, p));
    }

    fn block(&mut self, w: u32, err: u8, pos: usize, raw: u32) {
        if pos == 0 {
            self.err = [2; 4];
            self.raw_hash = 0;
        }
        self.blk[pos] = (w >> 10) as u16;
        self.err[pos] = err;
        if err == 1 {
            // what was received, before the correction
            self.raw_hash = ec::raw_hash(self.raw_hash, raw, pos);
        }
        if pos == 3 {
            self.group();
        }
    }

    fn group(&mut self) {
        let b = self.blk;
        let err = self.err;
        if err[1] >= 2 {
            return; // block B holds the group type: nothing without it
        }
        let group_type = b[1] >> 12;
        let ver_b = (b[1] >> 11) & 1 == 1;
        let mut c_ok = err[2] < 2;
        let d_ok = err[3] < 2;
        let corrected = err[1] == 1 || (c_ok && err[2] == 1) || (d_ok && err[3] == 1);
        // The PI: from a clean block A, or from C' in a version B group. A
        // corrected one only when the group came the same before.
        if err[0] == 0 {
            self.pi = Some(b[0]);
        }
        if ver_b && err[2] == 0 {
            self.pi = Some(b[2]);
        }
        if !d_ok {
            return;
        }
        // Every group is remembered. One with a corrected block is used only
        // when it came the same before (clean or corrected).
        let raw = if corrected { self.raw_hash.max(1) } else { 0 };
        let repeat = self.seen.seen_before(&b, &err, raw);
        if corrected && !repeat {
            if err[1] == 1 || err[3] == 1 {
                return;
            }
            c_ok = false; // only C corrected: the group is used without it
        }
        if err[0] == 1 && repeat {
            self.pi = Some(b[0]);
        }
        self.groups += 1;
        self.pty = ((b[1] >> 5) & 31) as u8;
        let low = b[1] & 31;
        match group_type {
            0 => self.ps_segment((low & 3) as usize, b[3]),
            2 => self.rt_segment(low, ver_b, b[2], c_ok, b[3]),
            _ => {}
        }
    }

    fn ps_segment(&mut self, seg: usize, d: u16) {
        let c = [(d >> 8) as u8, d as u8];
        // A segment that comes again with other characters: the name is
        // changing; start the collection over so two names never mix.
        if self.ps_seen >> seg & 1 == 1 && self.ps_buf[seg * 2..seg * 2 + 2] != c {
            self.ps_seen = 0;
        }
        self.ps_buf[seg * 2..seg * 2 + 2].copy_from_slice(&c);
        self.ps_seen |= 1 << seg;
        if self.ps_seen == 15 {
            self.ps_seen = 0;
            let ps: String = self.ps_buf.iter().map(|&c| rds_char(c)).collect();
            if ps != self.ps {
                self.ps = ps.clone();
                self.events.push(RdsEvent::Ps { pi: self.pi, ps });
            }
        }
    }

    fn rt_segment(&mut self, low: u16, ver_b: bool, c: u16, c_ok: bool, d: u16) {
        let ab = (low >> 4) & 1 == 1;
        let seg = (low & 15) as usize;
        if self.rt_ab != Some((ab, ver_b)) {
            // The A/B flag flipped: a new text.
            self.rt_ab = Some((ab, ver_b));
            self.rt_buf = [b' '; 64];
            self.rt_seen = 0;
        }
        let (per, chars): (usize, Vec<u8>) = if ver_b {
            (2, vec![(d >> 8) as u8, d as u8])
        } else if c_ok {
            (4, vec![(c >> 8) as u8, c as u8, (d >> 8) as u8, d as u8])
        } else {
            return;
        };
        let at = seg * per;
        if self.rt_seen >> seg & 1 == 1 && self.rt_buf[at..at + per] != chars[..] {
            self.rt_seen = 0;
        }
        self.rt_buf[at..at + per].copy_from_slice(&chars);
        self.rt_seen |= 1 << seg;
        // Complete: every segment up to the one with the carriage return, or all 16.
        let len = 16 * per;
        let end = self.rt_buf[..len].iter().position(|&c| c == 0x0D);
        let last = end.map_or(15, |e| e / per);
        let need: u16 = ((2u32 << last) - 1) as u16;
        if self.rt_seen & need == need {
            let text: String = self.rt_buf[..end.unwrap_or(len)]
                .iter()
                .map(|&c| rds_char(c))
                .collect();
            let text = text.trim_end().to_string();
            self.rt_seen = 0;
            if text != self.rt {
                self.rt = text.clone();
                self.events.push(RdsEvent::Rt {
                    pi: self.pi,
                    rt: text,
                });
            }
        }
    }
}
