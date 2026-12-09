// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Datawell HXV real-time format (DWR-MkIII, DWR-G, WR-SG buoys, 2FSK at 81.92 bit/s), decoded from the published
//! description. Port of core/src/datawell/datawell_hxv.cpp. Sources:
//!  - Datawell Waverider Reference Manual DWR-MkIII, section 5.7 "Data format";
//!  - Datawell RX-C4 manual, appendix B (the HXV text lines; its examples were used to check the parity code).
//!
//! A 64-bit vector every 0.78125 s, most significant bit first: cyclic data 16 | heave 12 | north 12 | west 12 |
//! parity 12. Displacements are 12 bit sign-magnitude in cm. 18 vectors make a block: the first carries the sync word
//! 0x7FFF, the second a system file word (4 bit number + 12 bit word), the other 16 four spectrum words for 4
//! frequencies each; 16 blocks give the whole system file and a 64 band directional spectrum.
//!
//! The parity is not in the manual: it was found from a real recording and the RX-C4 examples (27 of 27 vectors): a
//! BCH(63,51) code, generator x^12+x^10+x^8+x^5+x^4+x^3+1 (octal 12471), over the 63 bits of the vector without bit 27
//! (the least significant bit of the heave); it corrects up to 2 bit errors. That is a finding, not a published fact.

use std::sync::OnceLock;

const GEN: u32 = 0o12471;
const EXCLUDED: usize = 27;

fn syndrome(v: u64) -> u32 {
    let mut r = 0u32;
    for i in 0..64 {
        if i == EXCLUDED {
            continue;
        }
        r = (r << 1) | ((v >> (63 - i)) & 1) as u32;
        if (r >> 12) & 1 == 1 {
            r ^= GEN;
        }
    }
    r
}

struct Table {
    p1: Vec<i8>,
    p2: Vec<i8>,
    w: Vec<i8>,
}

fn table() -> &'static Table {
    static T: OnceLock<Table> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = Table {
            p1: vec![-1; 4096],
            p2: vec![-1; 4096],
            w: vec![-1; 4096],
        };
        t.w[0] = 0;
        let s1: Vec<u32> = (0..64)
            .map(|i| {
                if i == EXCLUDED {
                    0
                } else {
                    syndrome(1u64 << (63 - i))
                }
            })
            .collect();
        for i in (0..64).filter(|&i| i != EXCLUDED) {
            let s = s1[i] as usize;
            if t.w[s] < 0 {
                t.w[s] = 1;
                t.p1[s] = i as i8;
            }
        }
        for i in (0..64).filter(|&i| i != EXCLUDED) {
            for j in (i + 1..64).filter(|&j| j != EXCLUDED) {
                let s = (s1[i] ^ s1[j]) as usize;
                if t.w[s] < 0 {
                    t.w[s] = 2;
                    t.p1[s] = i as i8;
                    t.p2[s] = j as i8;
                }
            }
        }
        t
    })
}

/// 12 bit sign-magnitude to an integer.
pub fn sign_mag(v: u32) -> i32 {
    let m = (v & 0x7FF) as i32;
    if v & 0x800 != 0 { -m } else { m }
}

fn to_sign_mag(x: i32) -> u64 {
    let x = x.clamp(-2047, 2047);
    if x < 0 { 0x800 | (-x) as u64 } else { x as u64 }
}

/// The 64 bit vector with its parity.
pub fn encode(cyc: u16, h: i32, n: i32, w: i32) -> u64 {
    let v = ((cyc as u64) << 48)
        | (to_sign_mag(h) << 36)
        | (to_sign_mag(n) << 24)
        | (to_sign_mag(w) << 12);
    v | syndrome(v) as u64
}

/// Repairs up to 2 bit errors in place: the number repaired, None when it cannot.
pub fn correct(v: &mut u64) -> Option<u32> {
    let s = syndrome(*v) as usize;
    if s == 0 {
        return Some(0);
    }
    let t = table();
    if t.w[s] < 0 {
        return None;
    }
    *v ^= 1u64 << (63 - t.p1[s] as u32);
    if t.p2[s] >= 0 {
        *v ^= 1u64 << (63 - t.p2[s] as u32);
    }
    Some(t.w[s] as u32)
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HxvVector {
    pub cyc: u16,
    /// cm
    pub h: i32,
    pub n: i32,
    pub w: i32,
    pub parity: u16,
    /// Bits repaired (0 .. 2).
    pub fixed: u32,
    /// The third field is the 0xAAA dummy of the WR-SG: h and n are two vertical samples.
    pub wrsg: bool,
}

pub fn decode_vector(v: u64, fixed: u32) -> HxvVector {
    HxvVector {
        cyc: (v >> 48) as u16,
        h: sign_mag(((v >> 36) & 0xFFF) as u32),
        n: sign_mag(((v >> 24) & 0xFFF) as u32),
        w: sign_mag(((v >> 12) & 0xFFF) as u32),
        parity: (v & 0xFFF) as u16,
        wrsg: (v >> 12) & 0xFFF == 0xAAA,
        fixed,
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HxvSpecPoint {
    pub valid: bool,
    pub n: usize,
    pub hz: f64,
    pub dir_deg: f64,
    pub spread_deg: f64,
    pub m2: f64,
    pub n2: f64,
    pub k: f64,
    /// Relative to the peak density (PSDmax).
    pub rpsd: f64,
    /// m^2/Hz, when PSDmax is known (0 otherwise).
    pub psd: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HxvSystem {
    pub have: [bool; 16],
    pub word: [u32; 16],
    pub tn: i32,
    pub gps_fix: bool,
    pub gps_module_ok: bool,
    pub hrms: f64,
    pub hs: f64,
    pub fz: f64,
    pub tz: f64,
    pub psd_max: f64,
    pub tr: f64,
    pub tw: f64,
    pub tol_weeks: i32,
    pub battery: i32,
    pub av0: f64,
    pub ax0: f64,
    pub ay0: f64,
    pub have_pos: bool,
    pub lat: f64,
    pub lon: f64,
    pub orient_deg: f64,
    pub incl_deg: f64,
}

impl HxvSystem {
    /// The numbers of the words received so far.
    pub fn decoded(&self) -> HxvSystem {
        let mut s = *self;
        let w = &s.word;
        let have = s.have;
        if have[0] {
            s.tn = (w[0] & 0xF) as i32;
            s.gps_module_ok = (w[0] >> 4) & 1 == 1;
            s.gps_fix = (w[0] >> 5) & 1 == 1;
        }
        if have[1] {
            s.hrms = w[1] as f64 / 400.0;
            s.hs = 4.0 * s.hrms;
        }
        if have[2] {
            s.fz = (w[2] & 0xFF) as f64 / 400.0;
            s.tz = if s.fz > 0.0 { 1.0 / s.fz } else { 0.0 };
        }
        if have[3] {
            s.psd_max = 5000.0 * (-(w[3] as f64) / 200.0).exp();
        }
        if have[4] {
            s.tr = (w[4] & 0x3FF) as f64 / 20.0 - 5.0;
        }
        if have[5] {
            s.tw = (w[5] & 0x3FF) as f64 / 20.0 - 5.0;
        }
        if have[6] {
            s.tol_weeks = ((w[6] >> 4) & 0xFF) as i32;
            s.battery = (w[6] & 7) as i32;
        }
        let acc = |x: u32| if x & 0x800 != 0 { -1.0 } else { 1.0 } * (x & 0x7FF) as f64 / 800.0;
        if have[7] {
            s.av0 = acc(w[7]);
        }
        if have[8] {
            s.ax0 = acc(w[8]);
        }
        if have[9] {
            s.ay0 = acc(w[9]);
        }
        if have[10] && have[11] {
            let lat = (((w[10] & 0x7FF) << 12) | (w[11] & 0xFFF)) as f64 / 8_388_608.0 * 90.0;
            s.lat = if w[10] & 0x800 != 0 { -lat } else { lat };
        }
        if have[12] && have[13] {
            let lon = (((w[12] & 0x7FF) << 12) | (w[13] & 0xFFF)) as f64 / 8_388_608.0 * 180.0;
            s.lon = if w[12] & 0x800 != 0 { -lon } else { lon };
        }
        s.have_pos = have[10] && have[11] && have[12] && have[13];
        if have[14] {
            s.orient_deg = 360.0 * (w[14] & 0xFF) as f64 / 256.0;
        }
        if have[15] {
            s.incl_deg = (90.0 / 128.0)
                * ((w[15] & 0xFF) as f64 - 128.0 + ((w[15] >> 8) & 0xF) as f64 / 16.0);
        }
        s
    }
}

/// A block that ended (the last of its 16 spectrum words was taken), for one decode per block.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BlockDone {
    pub block: i32,
    /// The system word of the block (number, value) when it arrived intact.
    pub sys_word: Option<(usize, u32)>,
    /// The spectrum points (indices) this block filled.
    pub spec: Vec<usize>,
    /// Vectors of the block that passed the code (of 18).
    pub good: u32,
}

/// The HXV bit stream decoder: alignment by the BCH code, polarity, blocks, system file and spectrum.
#[derive(Debug, Clone)]
pub struct HxvDecoder {
    win: u64,
    old: u64,
    search_until: i64,
    last_h: i32,
    have_h: bool,
    n_bits: u64,
    cnt: [[u32; 64]; 2],
    locked: bool,
    inv: bool,
    phase: usize,
    bad_run: u32,
    pub vectors: u64,
    pub clean: u64,
    pub repaired: u64,
    pub lost: u64,
    pub blocks: u64,
    pos: i32,
    block_no: i32,
    cur: [u32; 4],
    cur_ok: [bool; 4],
    recent: Vec<HxvVector>,
    sys: HxvSystem,
    spec: [HxvSpecPoint; 64],
    block_good: u32,
    block_spec: Vec<usize>,
    block_sys: Option<(usize, u32)>,
    done: Vec<BlockDone>,
}

impl Default for HxvDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl HxvDecoder {
    pub fn new() -> HxvDecoder {
        HxvDecoder {
            win: 0,
            old: 0,
            search_until: -1,
            last_h: 0,
            have_h: false,
            n_bits: 0,
            cnt: [[0; 64]; 2],
            locked: false,
            inv: false,
            phase: 0,
            bad_run: 0,
            vectors: 0,
            clean: 0,
            repaired: 0,
            lost: 0,
            blocks: 0,
            pos: -1,
            block_no: -1,
            cur: [0; 4],
            cur_ok: [false; 4],
            recent: Vec::new(),
            sys: HxvSystem::default(),
            spec: [HxvSpecPoint::default(); 64],
            block_good: 0,
            block_spec: Vec::new(),
            block_sys: None,
            done: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        *self = Self::new();
    }
    pub fn locked(&self) -> bool {
        self.locked
    }
    pub fn inverted(&self) -> bool {
        self.inv
    }
    /// Oldest first, the last 128 good vectors.
    pub fn recent(&self) -> &[HxvVector] {
        &self.recent
    }
    pub fn system(&self) -> &HxvSystem {
        &self.sys
    }
    pub fn spectrum(&self) -> &[HxvSpecPoint; 64] {
        &self.spec
    }
    pub fn last_block(&self) -> i32 {
        self.block_no
    }
    /// The blocks that ended since the last call.
    pub fn take_done(&mut self) -> Vec<BlockDone> {
        std::mem::take(&mut self.done)
    }

    pub fn push_bit(&mut self, bit: u8) {
        self.old = (self.old << 1) | (self.win >> 63);
        self.win = (self.win << 1) | (bit & 1) as u64;
        self.n_bits += 1;
        if self.n_bits < 64 {
            return;
        }
        let ph = (self.n_bits % 64) as usize;
        if !self.locked {
            // look for the alignment: three clean vectors in a row, in either polarity (a random 64 bits pass with chance 1 / 4096)
            for inv in 0..2 {
                let v = if inv == 1 { !self.win } else { self.win };
                if syndrome(v) == 0 {
                    self.cnt[inv][ph] += 1;
                } else {
                    self.cnt[inv][ph] = 0;
                }
                if self.cnt[inv][ph] >= 3 {
                    // a code word and its complement are both code words: the polarity is told by the displacements (small in the
                    // right one, near +-2000 cm in the inverted one) and later by the sync word
                    let a = decode_vector(self.win, 0);
                    let b = decode_vector(!self.win, 0);
                    let ma = a.h.abs().max(a.n.abs());
                    let mb = b.h.abs().max(b.n.abs());
                    self.locked = true;
                    self.inv = mb < ma;
                    self.phase = ph;
                    self.bad_run = 0;
                    self.pos = -1;
                    self.search_until = -1;
                    self.have_h = false;
                    break;
                }
            }
            return;
        }
        let v = if self.inv { !self.win } else { self.win };
        if ph == self.phase {
            self.vector(v);
        } else if self.search_until >= self.n_bits as i64 && syndrome(v) == 0 {
            // a bit slip: the vectors went on at another phase
            self.phase = ph;
            self.search_until = -1;
            self.vector(v);
        }
    }

    fn accept(&mut self, v: u64, fx: u32) -> bool {
        let d = decode_vector(v, fx);
        // a repaired vector from a window with three or more errors is repaired to something wrong half of the time: a jump
        // of more than 2 m in 0.78 s is not a wave
        if fx > 0 && self.have_h && (d.h - self.last_h).abs() > 200 {
            return false;
        }
        self.last_h = d.h;
        self.have_h = true;
        self.bad_run = 0;
        if fx == 0 {
            self.clean += 1;
        } else {
            self.repaired += 1;
        }
        self.recent.push(d);
        if self.recent.len() > 128 {
            self.recent.remove(0);
        }
        self.word(&d, true);
        true
    }

    fn vector(&mut self, v: u64) {
        self.vectors += 1;
        let mut u = v;
        let fx = correct(&mut u);
        if fx == Some(0) && self.accept(u, 0) {
            self.search_until = -1;
            return;
        }
        // not clean: did the bits slip? look for a clean vector ending a few bits earlier; later ones: the next bits
        for k in 1..=12u32 {
            let mut w = (self.old << (64 - k)) | (self.win >> k);
            if self.inv {
                w = !w;
            }
            if syndrome(w) == 0 {
                self.phase = ((self.n_bits - k as u64) % 64) as usize;
                self.search_until = -1;
                self.accept(w, 0);
                return;
            }
        }
        self.search_until = self.n_bits as i64 + 12;
        if let Some(f) = fx
            && f > 0
            && self.accept(u, f)
        {
            return;
        }
        self.lost += 1;
        self.bad_run += 1;
        if self.bad_run > 8 {
            // lost the signal: look for the alignment again
            self.locked = false;
            self.cnt = [[0; 64]; 2];
            self.pos = -1;
        }
        self.word(&HxvVector::default(), false);
    }

    fn start_block(&mut self) {
        self.pos = 0;
        self.blocks += 1;
        self.cur_ok = [false; 4];
        self.block_good = 1;
        self.block_spec.clear();
        self.block_sys = None;
    }

    fn word(&mut self, vec: &HxvVector, ok: bool) {
        if ok && self.pos < 0 && vec.cyc == 0x8000 {
            // the sync word upside down: the tones are the other way round
            self.inv = !self.inv;
            self.recent.clear();
            self.start_block();
            return;
        }
        if ok && vec.cyc == 0x7FFF {
            self.start_block();
            return;
        }
        if self.pos < 0 {
            return;
        }
        self.pos += 1;
        if ok {
            self.block_good += 1;
        }
        if self.pos >= 18 {
            // a missing sync vector: carry on counting; a wrong one: wait for the next sync
            if ok {
                self.pos = -1;
            } else {
                self.start_block();
            }
            return;
        }
        if self.pos == 1 {
            if ok {
                let num = (vec.cyc >> 12) as usize;
                self.sys.have[num] = true;
                self.sys.word[num] = (vec.cyc & 0xFFF) as u32;
                self.block_no = num as i32;
                self.block_sys = Some((num, (vec.cyc & 0xFFF) as u32));
                self.sys = self.sys.decoded();
                if num == 3 {
                    let pm = self.sys.psd_max;
                    for p in self.spec.iter_mut().filter(|p| p.valid) {
                        p.psd = p.rpsd * pm;
                    }
                }
            } else {
                self.block_no = if self.block_no >= 0 {
                    (self.block_no + 1) & 15
                } else {
                    -1
                };
            }
            return;
        }
        let idx = (self.pos - 2) as usize;
        let (g, k) = (idx / 4, idx % 4);
        self.cur[k] = vec.cyc as u32;
        self.cur_ok[k] = ok;
        if k != 3 {
            return;
        }
        if self.cur_ok.iter().all(|&o| o) && self.block_no >= 0 {
            let [w0, w1, w2, w3] = self.cur;
            let n = ((w0 >> 8) & 0x3F) as usize;
            // the frequency index must follow the block number: anything else is a damaged word
            if n as i32 == 4 * self.block_no + g as i32 {
                let slsb = (w0 >> 14) & 3;
                let m2lsb = (w1 >> 14) & 3;
                let n2lsb = (w1 >> 12) & 3;
                let p = &mut self.spec[n];
                p.valid = true;
                p.n = n;
                p.hz = if n < 16 {
                    0.025 + 0.005 * n as f64
                } else {
                    0.11 + 0.01 * (n - 16) as f64
                };
                p.dir_deg = (w0 & 0xFF) as f64 * 360.0 / 256.0;
                p.rpsd = (-((w1 & 0xFFF) as f64) / 200.0).exp();
                p.spread_deg = 0.4476 * ((w2 >> 8) as f64 + slsb as f64 / 4.0);
                p.m2 = ((w2 & 0xFF) as f64 + m2lsb as f64 / 4.0 - 128.0) / 128.0;
                p.n2 = ((w3 >> 8) as f64 + n2lsb as f64 / 4.0 - 128.0) / 128.0;
                p.k = (w3 & 0xFF) as f64 / 100.0;
                if self.sys.have[3] {
                    p.psd = p.rpsd * self.sys.psd_max;
                }
                self.block_spec.push(n);
            }
        }
        if g == 3 && self.done.len() < 64 {
            self.done.push(BlockDone {
                block: self.block_no,
                sys_word: self.block_sys,
                spec: self.block_spec.clone(),
                good: self.block_good,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn code_corrects_two_errors() {
        let v = encode(0x7FFF, 123, -45, 678);
        assert_eq!(syndrome(v), 0);
        let d = decode_vector(v, 0);
        assert_eq!((d.cyc, d.h, d.n, d.w), (0x7FFF, 123, -45, 678));
        for (a, b) in [(0, 5), (13, 63), (40, 41), (2, 2)] {
            let mut e = v ^ (1u64 << a) ^ (1u64 << b);
            let r = correct(&mut e);
            assert_eq!(e, v, "bits {a} {b}");
            assert!(r.is_some());
        }
        // bit 27 (counted from the first sent, bit 36 of the word) is outside the code
        let mut x = v ^ (1u64 << 36);
        assert_eq!(correct(&mut x), Some(0));
        // three errors: either refused or repaired to another code word, never left with a syndrome
        let mut y = v ^ 0b10101;
        if correct(&mut y).is_some() {
            assert_eq!(syndrome(y), 0);
        }
        assert_eq!(sign_mag(0x805), -5);
    }

    #[test]
    fn decoder_follows_blocks_in_either_polarity() {
        for inv in [false, true] {
            let mut d = HxvDecoder::new();
            for _ in 0..5 {
                d.push_bit(1);
            }
            for vi in 0..40u64 {
                let pos = vi % 18;
                let cyc = match pos {
                    0 => 0x7FFF,
                    1 => (2 << 12) | 340,
                    _ => {
                        let g = ((pos - 2) / 4) as u16;
                        let k = (pos - 2) % 4;
                        if k == 0 { ((8 + g) << 8) | 40 } else { 0x1234 }
                    }
                };
                let v = encode(cyc, (vi % 7) as i32 * 10 - 30, 5, -5);
                for i in (0..64).rev() {
                    let b = ((v >> i) & 1) as u8;
                    d.push_bit(if inv { b ^ 1 } else { b });
                }
            }
            assert!(d.locked());
            assert_eq!(d.inverted(), inv);
            assert!(d.blocks >= 2, "{}", d.blocks);
            assert!(d.system().have[2] && !d.system().have[1]);
            assert!(d.spectrum()[8].valid && d.spectrum()[11].valid);
            let done = d.take_done();
            assert!(!done.is_empty() && done[0].block == 2 && done[0].spec == vec![8, 9, 10, 11]);
        }
    }
}
