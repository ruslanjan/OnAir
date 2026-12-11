// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DARC, the 76 kHz data subcarrier of FM broadcast (port of `core/src/x40/x40_darc.cpp` and `darc_code.h`, ETSI EN 300 751):
//! 16 kbit/s MSK, blocks of 288 bits (16-bit BIC + 272 scrambled bits: 176 information bits, a 14-bit CRC and 82 parity bits).
//! The FM multiplex is demodulated, the subcarrier mixed to 0 Hz and filtered at 15 kHz, the phase step summed over each
//! bit on eight bit-clock phases; BIC runs are counted per position in the block (a chance match in the data does not break the
//! run of the real ones); after the lock the block is descrambled, one or two bit errors are corrected by the parity code and
//! only blocks that pass the CRC are shown.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const ID: ModeId = ModeId("darc");
pub const RATE: f64 = 250_000.0;

pub const BIC: [u16; 4] = [0x135E, 0x74A6, 0xA791, 0xC875];
pub const BODY_BITS: usize = 272;
pub const BLOCK_BITS: usize = 288;
pub const INFO_BITS: usize = 176;
pub const CRC_BITS: usize = 14;
pub const PARITY_BITS: usize = 82;

const WORK: f64 = 250_000.0;
const CUT: f64 = 100_000.0;
const SUB: f64 = 76_000.0;
const BIT_RATE: f64 = 16_000.0;
const TAPS: usize = 127;
const PHASES: usize = 8;
const RING: usize = 1024;

#[derive(Clone)]
struct Phase {
    next: f64,
    cprev: f64,
    w: u32,
    cnt: u64,
    ring: [u8; RING],
    last: [u64; BLOCK_BITS],
    run: [u8; BLOCK_BITS],
    pol: [i8; BLOCK_BITS],
}

impl Default for Phase {
    fn default() -> Self {
        Phase {
            next: 0.0,
            cprev: 0.0,
            w: 0,
            cnt: 0,
            ring: [0; RING],
            last: [0; BLOCK_BITS],
            run: [0; BLOCK_BITS],
            pol: [0; BLOCK_BITS],
        }
    }
}

fn bic_dist(w16: u32) -> (u32, i32) {
    let mut best = 99;
    let mut pol = 0;
    for b in BIC {
        let d0 = ((w16 ^ b as u32) & 0xFFFF).count_ones();
        let d1 = ((!w16 ^ b as u32) & 0xFFFF).count_ones();
        if d0 < best {
            best = d0;
            pol = 0;
        }
        if d1 < best {
            best = d1;
            pol = 1;
        }
    }
    (best, pol)
}

pub struct DarcRx {
    dec: Decimator,
    h: Vec<f32>,
    buf: Vec<C32>,
    r1: f64,
    spb: f64,
    winc: f64,
    ph: f64,
    mean: f64,
    cum: f64,
    d2: usize,
    pos: usize,
    cnt_d: usize,
    lock_p: usize,
    lock_pol: i32,
    miss: i32,
    n_bic: u64,
    n_good: u64,
    n_fix: u64,
    n_bad: u64,
    n_lost: u64,
    variant: usize,
    n_samp: u64,
    end: u64,
    locked: bool,
    have_prev: bool,
    lvl: f32,
    prev: C32,
    zprev: C32,
    prev_bytes: [u8; 22],
    p: Vec<Phase>,
    recent: Vec<String>,
}

impl Default for DarcRx {
    fn default() -> Self {
        DarcRx {
            dec: Decimator::default(),
            h: Vec::new(),
            buf: Vec::new(),
            r1: 1.0,
            spb: 1.0,
            winc: 0.0,
            ph: 0.0,
            mean: 0.0,
            cum: 0.0,
            d2: 1,
            pos: 0,
            cnt_d: 0,
            lock_p: 0,
            lock_pol: 0,
            miss: 0,
            n_bic: 0,
            n_good: 0,
            n_fix: 0,
            n_bad: 0,
            n_lost: 0,
            variant: 0,
            n_samp: 0,
            end: 0,
            locked: false,
            have_prev: false,
            lvl: 0.0,
            prev: C32::new(1.0, 0.0),
            zprev: C32::new(1.0, 0.0),
            prev_bytes: [0; 22],
            p: vec![Phase::default(); PHASES],
            recent: Vec::new(),
        }
    }
}

impl DarcRx {
    pub fn new() -> Self {
        DarcRx::default()
    }

    fn sample(&mut self, z: C32, out: &mut Sink) {
        let mag = z.norm();
        self.lvl = self.lvl * 0.999 + mag * 0.001;
        if !self.lvl.is_finite() {
            self.lvl = 0.0;
        }
        self.n_samp += 1;
        if self.n_samp < 4 {
            self.zprev = z;
            return;
        }
        let d = z * self.zprev.conj();
        let inc0 = (d.im as f64).atan2(d.re as f64);
        self.zprev = z;
        self.mean += (inc0 - self.mean) * (1.0 / 4000.0);
        let inc = inc0 - self.mean;
        let c_prev = self.cum;
        self.cum += inc;
        let n = self.n_samp as f64;
        for p in 0..PHASES {
            while self.p[p].next <= n {
                let frac = self.p[p].next - (n - 1.0);
                let c = c_prev + frac * inc;
                let bit = if c - self.p[p].cprev > 0.0 { 1 } else { 0 };
                self.p[p].cprev = c;
                self.p[p].next += self.spb;
                self.bit_in(p, bit, out);
            }
        }
    }

    fn bit_in(&mut self, p: usize, bit: u32, out: &mut Sink) {
        {
            let ph = &mut self.p[p];
            ph.w = ((ph.w << 1) | bit) & 0xFFFF;
            ph.ring[(ph.cnt % RING as u64) as usize] = bit as u8;
            ph.cnt += 1;
        }
        if !self.locked {
            let ph = &mut self.p[p];
            if ph.cnt < 16 {
                return;
            }
            let (d, pol) = bic_dist(ph.w);
            if d > 1 {
                return;
            }
            self.n_bic += 1;
            out.energy();
            let slot = (ph.cnt % BLOCK_BITS as u64) as usize;
            if ph.run[slot] != 0
                && ph.pol[slot] as i32 == pol
                && ph.last[slot] + BLOCK_BITS as u64 == ph.cnt
            {
                ph.run[slot] = ph.run[slot].saturating_add(1);
            } else {
                ph.run[slot] = 1;
            }
            ph.last[slot] = ph.cnt;
            ph.pol[slot] = pol as i8;
            if ph.run[slot] >= 5 {
                let cnt = ph.cnt;
                let good = |s: &Self, q: i32| {
                    let o = &s.p[q.rem_euclid(PHASES as i32) as usize];
                    o.run[slot] >= 4 && o.pol[slot] as i32 == pol
                };
                let pi = p as i32;
                let (mut lo, mut hi) = (pi, pi);
                while pi - lo < PHASES as i32 - 1 && good(self, lo - 1) {
                    lo -= 1;
                }
                while hi - pi < PHASES as i32 - 1 - (pi - lo) && good(self, hi + 1) {
                    hi += 1;
                }
                self.locked = true;
                self.lock_p = ((lo + hi).div_euclid(2)).rem_euclid(PHASES as i32) as usize;
                self.lock_pol = pol;
                self.end = cnt;
                self.miss = 0;
            }
            return;
        }
        if p != self.lock_p {
            return;
        }
        let cnt = self.p[p].cnt;
        if cnt == self.end + BODY_BITS as u64 {
            self.body(out);
        }
        if cnt == self.end + BLOCK_BITS as u64 {
            let (d, pol) = bic_dist(self.p[p].w);
            if d <= 3 && pol == self.lock_pol {
                self.miss = 0;
                self.n_bic += 1;
            } else {
                self.miss += 1;
            }
            self.end += BLOCK_BITS as u64;
            if self.miss >= 6 {
                self.locked = false;
                self.n_lost += 1;
                for q in self.p.iter_mut() {
                    q.run = [0; BLOCK_BITS];
                }
            }
        }
    }

    fn body(&mut self, out: &mut Sink) {
        let order = [
            self.lock_p,
            (self.lock_p + 1) % PHASES,
            (self.lock_p + PHASES - 1) % PHASES,
        ];
        for q in order {
            if self.p[q].cnt < self.end + BODY_BITS as u64 {
                continue;
            }
            if self.decode_word(q, out) {
                return;
            }
        }
        self.n_bad += 1;
        out.bad();
    }

    fn decode_word(&mut self, q: usize, out: &mut Sink) -> bool {
        let mut w = [0u8; BODY_BITS];
        for i in 0..BODY_BITS {
            w[i] = self.p[q].ring[((self.end + i as u64) % RING as u64) as usize]
                ^ if self.lock_pol != 0 { 1 } else { 0 };
        }
        for vi in 0..2 {
            let v = (self.variant + vi) & 1;
            let seq = scramble_seq(v);
            let mut d = [0u8; BODY_BITS];
            for i in 0..BODY_BITS {
                d[i] = w[i] ^ seq[i];
            }
            let mut fixed = false;
            let s = mod82(&d, 0);
            if !s.zero() {
                let Some(&(a, b)) = error_table().get(&s) else {
                    continue;
                };
                d[a as usize] ^= 1;
                if b != 0xFFFF {
                    d[b as usize] ^= 1;
                }
                fixed = true;
            }
            let mut crc: u16 = 0;
            for i in 0..CRC_BITS {
                crc = (crc << 1) | d[INFO_BITS + i] as u16;
            }
            if crc != crc14(&d[..INFO_BITS]) {
                continue;
            }
            self.variant = v;
            if fixed {
                self.n_fix += 1;
            } else {
                self.n_good += 1;
            }
            out.good(0.0, 0.0);
            self.frame(&d, fixed, out);
            return true;
        }
        false
    }

    fn frame(&mut self, bits: &[u8; BODY_BITS], fixed: bool, out: &mut Sink) {
        let mut by = [0u8; 22];
        for i in 0..22 {
            by[i] = (0..8).fold(0u8, |v, k| (v << 1) | bits[i * 8 + k]);
        }
        if self.have_prev && self.prev_bytes == by {
            return;
        }
        self.prev_bytes = by;
        self.have_prev = true;
        let si = by[0] >> 4;
        let hex: String = by.iter().map(|b| format!("{b:02X}")).collect();
        let (kind, id, text) = match si {
            8 => {
                const NAMES: [&str; 7] =
                    ["COT", "AFT/SAFT", "TDPNT", "SNT", "TDT", "SCOT", "reserved"];
                let lf = (by[0] >> 2) & 1;
                let dup = by[0] & 3;
                let cid = by[1] >> 4;
                let ty = by[1] & 15;
                let nid = by[2] >> 4;
                let bln = by[2] & 15;
                let name = if ty <= 6 {
                    NAMES[ty as usize]
                } else {
                    "reserved"
                };
                (
                    "Service block",
                    name.to_owned(),
                    format!(
                        "type {ty} ({name}), CID {cid}, NID {nid}, BLN {bln}, LF {lf}, DUP {dup}: {hex}"
                    ),
                )
            }
            9 => ("Short message channel", "short".to_owned(), hex.clone()),
            0xA => ("Long message channel", "long".to_owned(), hex.clone()),
            0xB => ("Block message channel", "block".to_owned(), hex.clone()),
            _ => ("Other channel", format!("{si:X}"), hex.clone()),
        };
        let lvl = if self.lvl > 0.0 {
            20.0 * self.lvl.log10()
        } else {
            -99.0
        };
        out.row_with(
            kind,
            id,
            text.clone(),
            lvl,
            vec![
                ("bytes".into(), hex),
                ("corrected".into(), fixed.to_string()),
            ],
        );
        self.recent.insert(0, format!("{kind}: {text}"));
        self.recent.truncate(6);
    }
}

mod code;
mod decoder;
mod generator;
pub use code::*;
pub use decoder::*;
pub use generator::*;

#[cfg(test)]
mod tests;
