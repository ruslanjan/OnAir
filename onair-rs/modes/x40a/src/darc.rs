// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DARC, the 76 kHz data subcarrier of FM broadcast (port of `core/src/x40/x40_darc.cpp` and `darc_code.h`, ETSI EN 300 751):
//! 16 kbit/s MSK, blocks of 288 bits (16-bit BIC + 272 scrambled bits: 176 information bits, a 14-bit CRC and 82 parity bits).
//! The FM multiplex is demodulated, the subcarrier mixed to 0 Hz and filtered at 15 kHz, the phase step summed over each
//! bit on eight bit-clock phases; BIC runs are counted per position in the block (a chance match in the data does not break the
//! run of the real ones); after the lock the block is descrambled, one or two bit errors are corrected by the parity code and
//! only blocks that pass the CRC are shown.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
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

/// An 82-bit remainder (lo: bits 0..63, hi: 64..81).
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default, Debug)]
pub struct R82 {
    pub lo: u64,
    pub hi: u64,
}

impl R82 {
    pub fn zero(&self) -> bool {
        self.lo == 0 && self.hi == 0
    }
}

/// bits (one per byte) times x^shift modulo the parity polynomial.
pub fn mod82(bits: &[u8], shift: usize) -> R82 {
    const LO: u64 = (1 << 56)
        | (1 << 52)
        | (1 << 48)
        | (1 << 40)
        | (1 << 36)
        | (1 << 34)
        | (1 << 24)
        | (1 << 22)
        | (1 << 18)
        | (1 << 10)
        | (1 << 4)
        | 1;
    const HI: u64 = (1 << 13) | (1 << 12) | (1 << 7) | (1 << 3) | (1 << 2);
    let n = bits.len();
    let mut r = R82::default();
    for i in 0..n + shift {
        let top = (r.hi >> 17) & 1;
        r.hi = ((r.hi << 1) | (r.lo >> 63)) & 0x3FFFF;
        r.lo = (r.lo << 1) | if i < n { (bits[i] & 1) as u64 } else { 0 };
        if top != 0 {
            r.lo ^= LO;
            r.hi ^= HI;
        }
    }
    r
}

fn bit82(r: &R82, deg: usize) -> u8 {
    (if deg < 64 {
        r.lo >> deg
    } else {
        r.hi >> (deg - 64)
    } & 1) as u8
}

/// The 14 CRC bits of x^14 + x^11 + x^2 + 1.
pub fn crc14(bits: &[u8]) -> u16 {
    let n = bits.len();
    let mut r: u16 = 0;
    for i in 0..n + 14 {
        let top = (r >> 13) & 1;
        r = ((r << 1) | if i < n { (bits[i] & 1) as u16 } else { 0 }) & 0x3FFF;
        if top != 0 {
            r ^= 0x805;
        }
    }
    r
}

/// 176 information bits -> the 272 bits of an information block before scrambling.
pub fn encode_info(info: &[u8; INFO_BITS]) -> [u8; BODY_BITS] {
    let mut b = [0u8; BODY_BITS];
    for i in 0..INFO_BITS {
        b[i] = info[i] & 1;
    }
    let c = crc14(&b[..INFO_BITS]);
    for i in 0..CRC_BITS {
        b[INFO_BITS + i] = ((c >> (13 - i)) & 1) as u8;
    }
    let p = mod82(&b[..INFO_BITS + CRC_BITS], PARITY_BITS);
    for i in 0..PARITY_BITS {
        b[INFO_BITS + CRC_BITS + i] = bit82(&p, 81 - i);
    }
    b
}

/// The scrambler x^9 + x^4 + 1 (both mirror variants).
pub fn scramble_seq(variant: usize) -> [u8; BODY_BITS] {
    let mut r = [0, 1, 0, 1, 0, 1, 0, 1, 0, 1];
    let t = if variant != 0 { 5 } else { 4 };
    let mut out = [0u8; BODY_BITS];
    for o in out.iter_mut() {
        let v = r[t] ^ r[9];
        *o = v;
        for k in (2..=9).rev() {
            r[k] = r[k - 1];
        }
        r[1] = v;
    }
    out
}

/// Syndromes of all single and double bit errors of a 272-bit word.
pub fn error_table() -> &'static HashMap<R82, (u16, u16)> {
    static T: OnceLock<HashMap<R82, (u16, u16)>> = OnceLock::new();
    T.get_or_init(|| {
        let mut m = HashMap::with_capacity(40000);
        let mut s = vec![R82::default(); BODY_BITS];
        let mut w = [0u8; BODY_BITS];
        for i in 0..BODY_BITS {
            w[i] = 1;
            s[i] = mod82(&w, 0);
            w[i] = 0;
            m.entry(s[i]).or_insert((i as u16, 0xFFFF));
        }
        for i in 0..BODY_BITS {
            for j in i + 1..BODY_BITS {
                let x = R82 {
                    lo: s[i].lo ^ s[j].lo,
                    hi: s[i].hi ^ s[j].hi,
                };
                m.entry(x).or_insert((i as u16, j as u16));
            }
        }
        m
    })
}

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

impl Decoder for DarcRx {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.r1 = self.dec.out_rate();
        self.d2 = ((self.r1 / 64000.0).floor() as usize).max(1);
        let rs = self.r1 / self.d2 as f64;
        self.spb = rs / BIT_RATE;
        // 127-tap Blackman low-pass at 15 kHz (MSK at 16 kbit/s fills +-12 kHz; RDS starts 21.6 kHz away)
        let fc = 15000.0 / self.r1;
        let mut s = 0.0;
        self.h = (0..TAPS)
            .map(|i| {
                let m = i as f64 - (TAPS - 1) as f64 / 2.0;
                let sinc = if m == 0.0 {
                    2.0 * fc
                } else {
                    (2.0 * PI * fc * m).sin() / (PI * m)
                };
                let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (TAPS - 1) as f64).cos()
                    + 0.08 * (4.0 * PI * i as f64 / (TAPS - 1) as f64).cos();
                s += sinc * w;
                (sinc * w) as f32
            })
            .collect();
        for v in self.h.iter_mut() {
            *v /= s as f32;
        }
        self.winc = 2.0 * PI * SUB / self.r1;
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.prev = C32::new(1.0, 0.0);
        self.ph = 0.0;
        self.buf = vec![C32::default(); 2 * TAPS];
        self.pos = 0;
        self.cnt_d = 0;
        self.zprev = C32::new(1.0, 0.0);
        self.mean = 0.0;
        self.cum = 0.0;
        self.n_samp = 0;
        for (i, p) in self.p.iter_mut().enumerate() {
            *p = Phase::default();
            p.next = (i + 1) as f64 / PHASES as f64 * self.spb + 4.0;
        }
        self.locked = false;
        self.lock_p = 0;
        self.lock_pol = 0;
        self.end = 0;
        self.miss = 0;
        self.n_bic = 0;
        self.n_good = 0;
        self.n_fix = 0;
        self.n_bad = 0;
        self.n_lost = 0;
        self.variant = 0;
        self.lvl = 0.0;
        self.have_prev = false;
        self.recent.clear();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            let dd = a * self.prev.conj();
            self.prev = a;
            let f = (dd.im.atan2(dd.re) as f64 * self.r1 / (2.0 * PI)) as f32;
            let m = C32::new(self.ph.cos() as f32, -self.ph.sin() as f32) * f;
            self.ph += self.winc;
            if self.ph > 2.0 * PI {
                self.ph -= 2.0 * PI;
            }
            self.buf[self.pos] = m;
            self.buf[self.pos + TAPS] = m;
            self.pos += 1;
            if self.pos == TAPS {
                self.pos = 0;
            }
            self.cnt_d += 1;
            if self.cnt_d < self.d2 {
                continue;
            }
            self.cnt_d = 0;
            let b = &self.buf[self.pos..self.pos + TAPS];
            let mut z = C32::default();
            for (i, v) in b.iter().enumerate() {
                z += v * self.h[TAPS - 1 - i];
            }
            self.sample(z, out);
        }
    }
    fn fill(&self, t: &mut Tel) {
        t.headline = if self.locked {
            format!(
                "locked, {} blocks good, {} corrected, {} bad",
                self.n_good, self.n_fix, self.n_bad
            )
        } else if self.n_bic > 0 {
            format!(
                "{} block markers seen, looking for the block timing",
                self.n_bic
            )
        } else {
            "no 76 kHz data subcarrier heard yet".into()
        };
        t.fact(
            "block timing",
            if self.locked {
                format!(
                    "locked, bit clock phase {} of 8, {}",
                    self.lock_p + 1,
                    if self.lock_pol != 0 {
                        "inverted"
                    } else {
                        "normal"
                    }
                )
            } else {
                "not locked".into()
            },
        );
        t.fact("block markers (BIC)", format!("{}", self.n_bic));
        t.fact("blocks good", format!("{}", self.n_good));
        t.fact(
            "blocks corrected",
            format!("{} (one or two bit errors repaired)", self.n_fix),
        );
        t.fact("timing losses", format!("{}", self.n_lost));
        t.fact(
            "blocks bad",
            format!("{} (CRC failed, not shown)", self.n_bad),
        );
        t.fact(
            "subcarrier level",
            format!(
                "{:.1} dB",
                if self.lvl > 0.0 {
                    20.0 * self.lvl.log10()
                } else {
                    -99.0
                }
            ),
        );
        for r in &self.recent {
            t.fact("frame", r.clone());
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Decoder, RATE, Box::new(DarcRx::new())))
}

/// A DARC test signal: `blocks` information blocks (channels 8, 9, A, B in turn) as MSK on 76 kHz in an FM multiplex
/// with a 19 kHz pilot and a 1 kHz tone; `errs` bit errors per block; `inv` inverts the data.
pub fn darc_signal(
    fs: f64,
    blocks: usize,
    errs: usize,
    inv: bool,
    scr: usize,
    no_data: bool,
    seed: u64,
) -> Vec<C32> {
    let mut rng = Rng::new(seed);
    let seq = scramble_seq(scr);
    let ch = [8u8, 9, 0xA, 0xB];
    let mut bits = Vec::with_capacity(blocks * BLOCK_BITS);
    for b in 0..blocks {
        let mut info = [0u8; INFO_BITS];
        for v in info.iter_mut() {
            *v = rng.bit();
        }
        let si = ch[b % 4];
        for k in 0..4 {
            info[k] = (si >> (3 - k)) & 1;
        }
        let mut body = encode_info(&info);
        for i in 0..BODY_BITS {
            body[i] ^= seq[i];
        }
        for e in 0..errs {
            body[(rng.next_u64() % 136) as usize + e * 136] ^= 1;
        }
        for k in 0..16 {
            bits.push(((BIC[b % 4] >> (15 - k)) & 1) as u8);
        }
        bits.extend_from_slice(&body);
    }
    let n = (bits.len() as f64 / 16000.0 * fs) as usize + (fs / 4.0) as usize;
    let (mut pm, mut ps, mut pp, mut pa) = (0f64, 0f64, 0f64, 0f64);
    (0..n)
        .map(|i| {
            let t = i as f64 / fs;
            let bi = (t * 16000.0) as usize;
            let mut f = 0.0;
            if !no_data && bi < bits.len() {
                let one = (bits[bi] != 0) != inv;
                f = 76000.0 + if one { 4000.0 } else { -4000.0 };
            }
            ps += 2.0 * PI * f / fs;
            pp += 2.0 * PI * 19000.0 / fs;
            pa += 2.0 * PI * 1000.0 / fs;
            let mpx = 20000.0 * pa.sin()
                + 7500.0 * pp.sin()
                + if f != 0.0 { 7500.0 * ps.sin() } else { 0.0 };
            pm = (pm + 2.0 * PI * mpx / fs).rem_euclid(2.0 * PI);
            C32::new(pm.cos() as f32, pm.sin() as f32)
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(LoopGen::new(
        ID,
        darc_signal(RATE, 120, 0, false, 0, false, 5),
        0.02,
        6,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn hex_right(bits: &[u8]) -> String {
        let n = bits.len();
        let pad = (4 - n % 4) % 4;
        let mut s = String::new();
        let mut i = -(pad as i64);
        while i < n as i64 {
            let mut v = 0;
            for k in 0..4 {
                let j = i + k;
                v = v * 2 + if j >= 0 { bits[j as usize] } else { 0 };
            }
            s.push(char::from_digit(v as u32, 16).unwrap().to_ascii_uppercase());
            i += 4;
        }
        s
    }

    #[test]
    fn spec_vector() {
        let hex = "40008040EC040A4AF252A2C22A04B2829272B2A272AA";
        let mut info = [0u8; INFO_BITS];
        for i in 0..22 {
            let v = u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).unwrap();
            for k in 0..8 {
                info[i * 8 + k] = (v >> (7 - k)) & 1;
            }
        }
        let mut body = encode_info(&info);
        let v = (0..14).fold(0u32, |v, i| v * 2 + body[176 + i] as u32);
        assert!(v == 0x1C10 || v == 0x3704, "crc {v:04X}");
        assert_eq!(hex_right(&body[190..272]), "24202A6000892ADDF597B");
        assert!(mod82(&body, 0).zero());
        body[5] ^= 1;
        body[200] ^= 1;
        let e = error_table().get(&mod82(&body, 0)).copied();
        assert!(e == Some((5, 200)), "{e:?}");
    }

    fn count(o: &onair_core::RxOutput, k: &str) -> usize {
        o.decodes
            .iter()
            .filter(|d| d.summary.starts_with(k))
            .count()
    }

    #[test]
    fn blocks_both_polarities() {
        for inv in [false, true] {
            let mut x = darc_signal(RATE, 60, 0, inv, inv as usize, false, 11);
            add_noise(&mut x, 0.022, 18); // about 30 dB CNR in 200 kHz
            let o = run(receiver().as_mut(), &x, 4096);
            assert!(o.decodes.len() >= 50, "inv {inv}: {}", o.decodes.len());
            for k in [
                "Service block",
                "Short message channel",
                "Long message channel",
                "Block message channel",
            ] {
                assert!(count(&o, k) >= 8, "{k}");
            }
        }
    }

    #[test]
    fn bit_errors_and_rates() {
        for e in 1..=2 {
            let x = darc_signal(RATE, 60, e, false, 0, false, 21);
            let o = run(receiver().as_mut(), &x, 4096);
            assert!(o.decodes.len() >= 50, "{e} errors: {}", o.decodes.len());
        }
        // 500 kHz input through the same decoder
        let mut rx = X40Rx::new(ID, Kind::Decoder, 500_000.0, Box::new(DarcRx::new()));
        let x = darc_signal(500_000.0, 40, 0, false, 0, false, 3);
        let o = run(&mut rx, &x, 4096);
        assert!(o.decodes.len() >= 32, "500k: {}", o.decodes.len());
    }

    #[test]
    fn blocks_noise_robust() {
        let x = darc_signal(RATE, 30, 0, false, 0, false, 2);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        let s = |o: &onair_core::RxOutput| {
            o.decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect::<Vec<_>>()
        };
        assert!(a.decodes.len() >= 22);
        assert_eq!(s(&a), s(&b));
        assert_eq!(s(&a), s(&c));
        let x = darc_signal(RATE, 60, 0, false, 0, true, 31);
        assert!(run(receiver().as_mut(), &x, 4096).decodes.is_empty());
        robustness(receiver(), RATE);
    }
}
