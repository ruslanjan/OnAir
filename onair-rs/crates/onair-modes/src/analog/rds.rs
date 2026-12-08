// SPDX-License-Identifier: GPL-3.0-or-later
//! RDS data layer (IEC 62106): 26-bit blocks with the (26,16) shortened cyclic
//! code and offset words, block synchronisation, groups, and the programme
//! service name (PS, groups 0A/0B) and radiotext (RT, groups 2A/2B).
//!
//! Port of `core/src/fm/fm_rds.cpp` (the sync and the PS/RT collection). Only
//! blocks whose syndrome matches their offset word exactly are used: no burst
//! correction, so a wrong character needs an undetected error (1 in 1024 of the
//! damaged blocks) instead of a miscorrection.

/// Generator polynomial x^10 + x^8 + x^7 + x^5 + x^4 + x^3 + 1.
const POLY: u32 = 0x5B9;
/// Offset words A, B, C, C', D.
pub const OFFSET_A: u32 = 0x0FC;
pub const OFFSET_B: u32 = 0x198;
pub const OFFSET_C: u32 = 0x168;
pub const OFFSET_C2: u32 = 0x350;
pub const OFFSET_D: u32 = 0x1B4;
const OFFSETS: [u32; 5] = [OFFSET_A, OFFSET_B, OFFSET_C, OFFSET_C2, OFFSET_D];

/// Remainder of `v` (bit i = coefficient of x^i, `nbits` long) by the generator.
fn rem(mut v: u32, nbits: u32) -> u32 {
    for i in (10..nbits).rev() {
        if (v >> i) & 1 != 0 {
            v ^= POLY << (i - 10);
        }
    }
    v
}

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
    ok: [bool; 4],
    /// Programme identification of the last clean block A (or C').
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
            ok: [false; 4],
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
            let good = block_ok(syndrome(self.reg), self.expect);
            self.ok_pct += (if good { 100.0 } else { 0.0 } - self.ok_pct) * 0.05;
            self.bad_run = if good { 0 } else { self.bad_run + 1 };
            self.block(self.reg, good, self.expect);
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
            self.ok = [false; 4];
            self.block(self.reg, true, p);
            self.expect = (p + 1) & 3;
            return;
        }
        self.hits.retain(|&(at, _)| now - at <= 6 * 26);
        if self.hits.len() >= 8 {
            self.hits.remove(0);
        }
        self.hits.push((now, p));
    }

    fn block(&mut self, w: u32, good: bool, pos: usize) {
        if pos == 0 {
            self.ok = [false; 4];
        }
        self.blk[pos] = (w >> 10) as u16;
        self.ok[pos] = good;
        if pos == 3 {
            self.group();
        }
    }

    fn group(&mut self) {
        let b = self.blk;
        let ok = self.ok;
        if ok[0] {
            self.pi = Some(b[0]);
        }
        if !ok[1] {
            return;
        }
        let group_type = b[1] >> 12;
        let ver_b = (b[1] >> 11) & 1 == 1;
        if ver_b && ok[2] {
            self.pi = Some(b[2]);
        }
        if !ok[3] {
            return;
        }
        self.groups += 1;
        self.pty = ((b[1] >> 5) & 31) as u8;
        let low = b[1] & 31;
        match group_type {
            0 => self.ps_segment((low & 3) as usize, b[3]),
            2 => self.rt_segment(low, ver_b, b[2], ok[2], b[3]),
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

/// Group sequence of the test transmitter: four 0A groups (PS) and one 2A
/// group (RT) per cycle, as the C++ generator.
#[derive(Debug, Clone)]
pub struct RdsEncoder {
    pi: u16,
    pty: u8,
    ps: [u8; 8],
    rt: Vec<u8>,
    k: u64,
    rt_seg: usize,
    last: bool,
}

impl RdsEncoder {
    pub fn new(pi: u16, pty: u8, ps: &str, rt: &str) -> Self {
        let mut p = [b' '; 8];
        for (d, s) in p.iter_mut().zip(ps.bytes()) {
            *d = s;
        }
        let mut r: Vec<u8> = rt.bytes().take(64).collect();
        if r.len() < 64 {
            r.push(0x0D);
        }
        while !r.len().is_multiple_of(4) {
            r.push(b' ');
        }
        RdsEncoder {
            pi,
            pty,
            ps: p,
            rt: r,
            k: 0,
            rt_seg: 0,
            last: false,
        }
    }

    /// The next group as 104 differentially encoded channel bits.
    pub fn next_group(&mut self, out: &mut Vec<bool>) {
        let k = self.k;
        self.k += 1;
        let common = (self.pty as u16 & 31) << 5;
        let b: [u16; 4] = if k % 5 < 4 {
            let seg = (k % 5) as usize;
            // TP 0, TA 0, music, DI bit, segment address
            let b1 = common | 8 | 4 | seg as u16;
            [
                self.pi,
                b1,
                0xCDCD,
                u16::from_be_bytes([self.ps[seg * 2], self.ps[seg * 2 + 1]]),
            ]
        } else {
            let nseg = self.rt.len() / 4;
            let seg = self.rt_seg % nseg.max(1);
            self.rt_seg = (seg + 1) % nseg.max(1);
            let r = &self.rt[seg * 4..seg * 4 + 4];
            [
                self.pi,
                0x2000 | common | seg as u16,
                u16::from_be_bytes([r[0], r[1]]),
                u16::from_be_bytes([r[2], r[3]]),
            ]
        };
        let offs = [OFFSET_A, OFFSET_B, OFFSET_C, OFFSET_D];
        for (info, off) in b.into_iter().zip(offs) {
            let blk = encode_block(info, off);
            for j in (0..26).rev() {
                let d = ((blk >> j) & 1 == 1) ^ self.last;
                out.push(d);
                self.last = d;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn checkword_and_offsets() {
        for off in OFFSETS {
            assert_eq!(syndrome(encode_block(0x1234, off)), off);
        }
        // a one-bit error never gives a valid syndrome of the same position
        let b = encode_block(0xC201, OFFSET_A);
        for i in 0..26 {
            assert_ne!(syndrome(b ^ (1 << i)), OFFSET_A);
        }
    }

    #[test]
    fn encoder_to_decoder() {
        let mut enc = RdsEncoder::new(0xC201, 10, "ONAIR RS", "OnAir Rust port test signal");
        let mut dec = RdsDecoder::default();
        let mut bits = Vec::new();
        // start in the middle of a block
        for _ in 0..80 {
            enc.next_group(&mut bits);
        }
        let mut prev = false;
        let mut ev = Vec::new();
        for &d in &bits[13..] {
            dec.push_bit(d ^ prev);
            prev = d;
            ev.extend(dec.drain_events());
        }
        assert!(
            ev.contains(&RdsEvent::Ps {
                pi: Some(0xC201),
                ps: "ONAIR RS".into()
            }),
            "{ev:?}"
        );
        assert!(
            ev.contains(&RdsEvent::Rt {
                pi: Some(0xC201),
                rt: "OnAir Rust port test signal".into()
            }),
            "{ev:?}"
        );
        assert_eq!(ev.len(), 2, "{ev:?}");
        assert_eq!(dec.pty, 10);
    }
}
