// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The framer of one demodulator: finds the start of a block, collects its soft bits and has them decoded.

use super::*;

/// The 40 bits before the text: '+', '*', SYN, SYN, SOH, the first bit sent highest.
const START: u64 = start_bits();
const fn start_bits() -> u64 {
    let bytes = [0xab, 0x2a, SYN, SYN, SOH];
    let (mut v, mut i) = (0u64, 0);
    while i < 40 {
        v = v << 1 | (bytes[i / 8] >> (i % 8) & 1) as u64;
        i += 1;
    }
    v
}
/// Wrong bits allowed in SYN SYN SOH and in the bit-sync characters before them (the demodulator still
/// settles there). Noise alone passes about once a minute; such a block then fails in `soft::decode_block`.
const START_ERR: (u32, u32) = (2, 5);
/// The block is given up when the carrier falls to this part of its mean level in the block...
const CARRIER_GONE: f64 = 0.35;
/// ...and this many more bytes have come. The carrier level is ahead of the bits (they wait in the
/// filters and the bit clock looks a bit ahead), and a transmitter may key off right after the DEL that
/// ends the block: its last bytes are only complete when the carrier is already seen to be gone.
const GONE_BYTES: u32 = 2;
/// Longest text of a block with its suffix and check bytes.
const MAX_BYTES: usize = 245;
/// Places in one block where the end is tried.
const MAX_TRIES: u32 = 8;

impl Inst {
    /// The block is over: the clock goes back to its own place in the bit.
    fn release(&mut self) {
        self.collecting = false;
        let off = (self.grid - self.t).rem_euclid(BIT_LEN);
        self.t += if off > BIT_LEN / 2.0 {
            off - BIT_LEN
        } else {
            off
        };
    }
}

impl AcarsReceiver {
    /// One soft bit of demodulator `i` (positive and negative are the two tones' phases; which is 1 the
    /// block start tells).
    pub(super) fn put_soft(&mut self, i: usize, l: f32) {
        let d = &mut self.inst[i];
        d.sr = d.sr << 1 | (l >= 0.0) as u64;
        let x = d.sr ^ START;
        let (lo, hi) = (
            (x & 0xff_ffff).count_ones(),
            (x >> 24 & 0xffff).count_ones(),
        );
        let start = if lo <= START_ERR.0 && hi <= START_ERR.1 {
            Some(false)
        } else if lo >= 24 - START_ERR.0 && hi >= 16 - START_ERR.1 {
            Some(true)
        } else {
            None
        };
        if let Some(inv) = start {
            if d.collecting {
                self.give_up(i);
            }
            let d = &mut self.inst[i];
            d.inv = inv;
            d.collecting = true;
            d.soft.clear();
            d.abs_sum = 0.0;
            d.parity_bad = 0;
            d.tries = 0;
            d.gone_bytes = 0;
            d.budget = soft::TRIES;
            d.lvl_sum = 0.0;
            d.lvl_n = 0;
            if i == 0 {
                self.frames += 1;
            }
            return;
        }
        if !d.collecting {
            return;
        }
        d.soft.push(if d.inv { -l } else { l });
        d.abs_sum += l.abs();
        let len = d.soft.len();
        if !len.is_multiple_of(8) {
            return;
        }
        let bytes = len / 8;
        let byte = d.soft[len - 8..]
            .iter()
            .enumerate()
            .fold(0u8, |h, (b, &v)| h | ((v >= 0.0) as u8) << b);
        d.parity_bad += !crc::parity_ok(byte) as u32;
        // the carrier went away: the block is over (without this, noise after a block that did not decode
        // is tried as more of the block, and each try is a chance for a wrong block)
        if d.gone_bytes > 0
            || (d.lvl_n > 0 && (self.carrier as f64) < CARRIER_GONE * d.lvl_sum / d.lvl_n as f64)
        {
            d.gone_bytes += 1;
        }
        let gone = d.gone_bytes > GONE_BYTES;
        // noise has a wrong parity in every second character
        if gone || bytes > MAX_BYTES || (bytes >= 24 && d.parity_bad as usize * 5 > bytes * 2) {
            self.give_up(i);
            return;
        }
        if bytes < 16 {
            return;
        }
        // the suffix is the fourth byte from the end when the two check bytes and the DEL after them are in
        let end = len - 32;
        let mean = d.abs_sum / len as f32;
        if !soft::may_be_suffix(&d.soft[end..end + 8], mean) {
            return;
        }
        // the demodulators see the same block, each with its own bit clock: only the one whose clock fits
        // best (the highest bit levels) tries the list of corrections, or each of them would add its chance
        // of a wrong block
        let best = self.inst.iter().all(|o| {
            !o.collecting
                || o.soft.len().abs_diff(len) > 16
                || o.abs_sum / o.soft.len().max(1) as f32 <= mean * 1.03
        });
        let d = &mut self.inst[i];
        d.tries += 1;
        let mut none = 0;
        match soft::decode_block(&d.soft, if best { &mut d.budget } else { &mut none }) {
            Some((txt, fixed)) => self.finish(i, Some((txt, fixed))),
            None if self.inst[i].tries >= MAX_TRIES => self.give_up(i),
            None => {}
        }
    }

    /// The block of demodulator `i` did not come out.
    fn give_up(&mut self, i: usize) {
        if self.inst[i].tries > 0 {
            self.finish(i, None);
        }
        self.inst[i].release();
    }

    fn finish(&mut self, i: usize, good: Option<(Vec<u8>, i32)>) {
        let now = self.count;
        let d = &mut self.inst[i];
        d.release();
        d.tries = 0;
        let level_db = if d.lvl_n > 0 {
            20.0 * ((d.lvl_sum / d.lvl_n as f64) as f32).max(1e-6).log10()
        } else {
            -120.0
        };
        let ok = good.is_some();
        let (txt, fixed_bits) = good.unwrap_or_default();
        let b = RawBlock {
            txt,
            ok,
            fixed_bits,
            level_db,
        };
        // the same block from another demodulator: keep the better one
        let near = (0.03 * AUDIO_RATE) as i64;
        if let Some(p) = self.pending.iter_mut().find(|p| (p.at - now).abs() <= near) {
            if (!p.block.ok && b.ok) || (p.block.ok && b.ok && b.fixed_bits < p.block.fixed_bits) {
                p.block = b;
            }
            return;
        }
        self.pending.push(Pending { at: now, block: b });
    }
}
