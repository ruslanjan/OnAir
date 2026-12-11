// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UAT demodulator (C++ `uat_demod.cpp`): phase-difference slicing at two samples a bit, the algorithm of dump978
//! (Oliver Jowett), with RustyAirSDR's additions: input at exactly twice the bit rate, the phase in floating point, a 3-tap
//! binomial low-pass before the phase, and soft decisions: a frame whose Reed-Solomon check fails is decoded again with
//! its least reliable bytes as erasures (2 to 4 of a long downlink frame, 2 of a basic one, 4 to 10 per uplink block).

use super::rs;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::Resampler;

pub const BIT_RATE: f64 = 1_041_666.666_666_7;
/// Two samples a bit.
pub const WORK_RATE: f64 = 2.0 * BIT_RATE;

pub const SYNC_BITS: usize = 36;
pub const ADSB_SYNC: u64 = 0xEACDDA4E2;
pub const UPLINK_SYNC: u64 = 0x153225B1D;
const SYNC_MASK: u64 = (1 << SYNC_BITS) - 1;

pub const SHORT_DATA: usize = 18;
pub const SHORT_BYTES: usize = 30;
pub const LONG_DATA: usize = 34;
pub const LONG_BYTES: usize = 48;
pub const BLOCK_DATA: usize = 72;
pub const BLOCK_BYTES: usize = 92;
pub const BLOCKS: usize = 6;
pub const UPLINK_DATA: usize = BLOCK_DATA * BLOCKS;
pub const UPLINK_BYTES: usize = BLOCK_BYTES * BLOCKS;
const UPLINK_BITS: usize = UPLINK_BYTES * 8;
const NOISE_BLOCK: usize = 1024;

/// A frame that passed its Reed-Solomon check.
#[derive(Clone, Debug)]
pub struct RawFrame {
    pub uplink: bool,
    /// The data bytes (18, 34 or 432).
    pub data: Vec<u8>,
    /// Bytes the Reed-Solomon decoder corrected.
    pub rs_errors: usize,
    /// Signal seconds at the start of the sync word.
    pub time_sec: f64,
    pub level_db: f32,
}

fn phi_diff(a: u16, b: u16) -> i16 {
    b.wrapping_sub(a) as i16
}

fn sync_fuzzy(word: u64, expected: u64) -> bool {
    (word ^ expected).count_ones() <= 4
}

fn check_sync(phi: &[u16], pattern: u64) -> Option<i16> {
    let (mut z0, mut z1, mut n0, mut n1) = (0i32, 0i32, 0i32, 0i32);
    for i in 0..SYNC_BITS {
        let d = phi_diff(phi[2 * i], phi[2 * i + 1]) as i32;
        if pattern & (1 << (35 - i)) != 0 {
            z1 += d;
            n1 += 1;
        } else {
            z0 += d;
            n0 += 1;
        }
    }
    if n0 < 1 || n1 < 1 {
        return None;
    }
    let center = ((z0 / n0 + z1 / n1) / 2) as i16;
    let err = (0..SYNC_BITS)
        .filter(|&i| {
            let d = phi_diff(phi[2 * i], phi[2 * i + 1]);
            if pattern & (1 << (35 - i)) != 0 {
                d < center
            } else {
                d >= center
            }
        })
        .count();
    (err <= 4).then_some(center)
}

/// Hard bytes and, per byte, the margin of its weakest bit.
fn demod_bytes(phi: &[u16], frame: &mut [u8], rel: &mut [i32], center: i16) {
    for i in 0..frame.len() {
        let mut b = 0u8;
        let mut r = 1 << 20;
        for k in 0..8 {
            let p = 16 * i + 2 * k;
            let d = phi_diff(phi[p], phi[p + 1]) as i32 - center as i32;
            if d > 0 {
                b |= 0x80 >> k;
            }
            r = r.min(d.abs());
        }
        frame[i] = b;
        rel[i] = r;
    }
}

/// The `f` least reliable of `rel`, in rising order of index.
fn weakest(rel: &[i32], f: usize) -> Vec<usize> {
    let mut idx: Vec<usize> = (0..rel.len()).collect();
    idx.sort_by_key(|&i| (rel[i], i));
    idx.truncate(f.min(rel.len()));
    idx.sort_unstable();
    idx
}

/// Downlink: the data length (34 long, 18 basic) and the bytes corrected. With erasures (`el` into the long word, `es`
/// into the basic one) the limit is the code's roots, without them half of that (dump978).
fn correct_adsb(to: &mut [u8; LONG_BYTES], el: &[usize], es: &[usize]) -> Option<(usize, usize)> {
    let keep = *to;
    let lim_l = if el.is_empty() { 7 } else { 14 };
    if let Some(n) = rs::LONG.decode(&mut to[..], el).filter(|&n| n <= lim_l)
        && to[0] >> 3 != 0
    {
        return Some((LONG_DATA, n));
    }
    *to = keep;
    let lim_s = if es.is_empty() { 6 } else { 12 };
    if let Some(n) = rs::SHORT
        .decode(&mut to[..SHORT_BYTES], es)
        .filter(|&n| n <= lim_s)
        && to[0] >> 3 == 0
    {
        return Some((SHORT_DATA, n));
    }
    *to = keep;
    None
}

pub struct Demod {
    fs: f64,
    rs: Option<Resampler>,
    tmp: Vec<Complex32>,
    pf: [Complex32; 3],
    phi: Vec<u16>,
    pw: Vec<f32>,
    work_base: u64,
    pos: usize,
    sync0: u64,
    sync1: u64,
    fill: usize,
    blk_sum: f64,
    blk_n: usize,
    nf: f64,
    pub noise_db: f32,
    pub soft: bool,
    pub prefilter: bool,
    pub erasure_fixes: u64,
}

impl Demod {
    pub fn new(fs: f64) -> Demod {
        let rs = ((fs / WORK_RATE - 1.0).abs() > 1e-5 && fs > 0.0)
            .then(|| Resampler::with_passband(fs, WORK_RATE, 0.6));
        Demod {
            fs,
            rs,
            tmp: Vec::new(),
            pf: [Complex32::default(); 3],
            phi: Vec::new(),
            pw: Vec::new(),
            work_base: 0,
            pos: 0,
            sync0: 0,
            sync1: 0,
            fill: 0,
            blk_sum: 0.0,
            blk_n: 0,
            nf: 0.0,
            noise_db: -120.0,
            soft: true,
            prefilter: true,
            erasure_fixes: 0,
        }
    }
    pub fn reset(&mut self) {
        let (soft, pre) = (self.soft, self.prefilter);
        *self = Demod::new(self.fs);
        self.soft = soft;
        self.prefilter = pre;
    }
    /// Signal seconds at the end of the input so far.
    pub fn time_sec(&self) -> f64 {
        (self.work_base + self.phi.len() as u64) as f64 / WORK_RATE
    }

    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<RawFrame>) {
        if let Some(r) = &mut self.rs {
            let mut t = std::mem::take(&mut self.tmp);
            r.process(x, &mut t);
            self.push(&t);
            self.tmp = t;
        } else {
            self.push(x);
        }
        self.process(out);
    }

    fn push(&mut self, x: &[Complex32]) {
        for &v in x {
            self.pf = [v, self.pf[0], self.pf[1]];
            let y = if self.prefilter {
                self.pf[0] * 0.25 + self.pf[1] * 0.5 + self.pf[2] * 0.25
            } else {
                v
            };
            let a = y.im.atan2(y.re);
            self.phi.push((a * 10430.378).round() as i32 as u16);
            let p = v.norm_sqr();
            self.pw.push(p);
            self.blk_sum += p as f64;
            self.blk_n += 1;
            if self.blk_n == NOISE_BLOCK {
                // noise floor: falls at once to a quieter block, rises slowly (bursts are short)
                let m = self.blk_sum / NOISE_BLOCK as f64;
                self.nf = if self.nf <= 0.0 {
                    m
                } else if m < self.nf {
                    0.5 * self.nf + 0.5 * m
                } else {
                    m.min(self.nf * 1.02)
                };
                self.blk_sum = 0.0;
                self.blk_n = 0;
                self.noise_db = (10.0 * (self.nf + 1e-20).log10()) as f32;
            }
        }
    }

    fn level_of(&self, index: usize, bits: usize) -> f32 {
        let end = self.pw.len().min(index + 2 * bits);
        if end <= index {
            return -120.0;
        }
        let s: f64 = self.pw[index..end].iter().map(|&p| p as f64).sum();
        (10.0 * (s / (end - index) as f64 + 1e-20).log10()) as f32
    }

    fn demod_downlink(&mut self, at: usize) -> Option<(Vec<u8>, usize, usize)> {
        let phi = &self.phi[at..];
        let center = check_sync(phi, ADSB_SYNC)?;
        let mut to = [0u8; LONG_BYTES];
        let mut rel = [0i32; LONG_BYTES];
        demod_bytes(&phi[SYNC_BITS * 2..], &mut to, &mut rel, center);
        let keep = to;
        let mut r = correct_adsb(&mut to, &[], &[]);
        if r.is_none() && self.soft {
            // at most 4 of 14 (long) and 2 of 12 (basic) roots spent on erasures
            for f in [2, 4] {
                to = keep;
                let el = weakest(&rel, f);
                let es = weakest(&rel[..SHORT_BYTES], 2);
                r = correct_adsb(&mut to, &el, &es);
                if r.is_some() {
                    self.erasure_fixes += 1;
                    break;
                }
            }
        }
        let (n, errs) = r?;
        let bits = SYNC_BITS
            + if n == LONG_DATA {
                LONG_BYTES * 8
            } else {
                SHORT_BYTES * 8
            };
        Some((to[..n].to_vec(), errs, bits))
    }

    fn demod_uplink(&mut self, at: usize) -> Option<(Vec<u8>, usize, usize)> {
        let phi = &self.phi[at..];
        let center = check_sync(phi, UPLINK_SYNC)?;
        let mut il = vec![0u8; UPLINK_BYTES];
        let mut rel = vec![0i32; UPLINK_BYTES];
        demod_bytes(&phi[SYNC_BITS * 2..], &mut il, &mut rel, center);
        let mut out = vec![0u8; UPLINK_DATA];
        let mut total = 0;
        let mut used = false;
        for b in 0..BLOCKS {
            // block b: byte i of the block is byte 6 i + b of the frame
            let mut blk = [0u8; BLOCK_BYTES];
            let mut r = [0i32; BLOCK_BYTES];
            for i in 0..BLOCK_BYTES {
                blk[i] = il[i * BLOCKS + b];
                r[i] = rel[i * BLOCKS + b];
            }
            let keep = blk;
            let mut n = rs::UPLINK.decode(&mut blk, &[]).filter(|&n| n <= 10);
            if n.is_none() && self.soft {
                for f in [4, 7, 10] {
                    blk = keep;
                    n = rs::UPLINK.decode(&mut blk, &weakest(&r, f));
                    if n.is_some() {
                        used = true;
                        break;
                    }
                }
            }
            total += n?;
            out[b * BLOCK_DATA..(b + 1) * BLOCK_DATA].copy_from_slice(&blk[..BLOCK_DATA]);
        }
        if used {
            self.erasure_fixes += 1;
        }
        Some((out, total, SYNC_BITS + UPLINK_BITS))
    }

    fn process(&mut self, out: &mut Vec<RawFrame>) {
        let len = self.phi.len();
        let need = (SYNC_BITS + UPLINK_BITS) * 2 + 8;
        if len < need {
            return;
        }
        let lenbits = len / 2 - (SYNC_BITS + UPLINK_BITS);
        while self.pos < lenbits {
            let bit = self.pos;
            self.pos += 1;
            let d0 = phi_diff(self.phi[bit * 2], self.phi[bit * 2 + 1]);
            let d1 = phi_diff(self.phi[bit * 2 + 1], self.phi[bit * 2 + 2]);
            self.sync0 = ((self.sync0 << 1) | (d0 > 0) as u64) & SYNC_MASK;
            self.sync1 = ((self.sync1 << 1) | (d1 > 0) as u64) & SYNC_MASK;
            self.fill += 1;
            if self.fill < SYNC_BITS {
                continue;
            }
            let down = sync_fuzzy(self.sync0, ADSB_SYNC) || sync_fuzzy(self.sync1, ADSB_SYNC);
            let up = !down
                && (sync_fuzzy(self.sync0, UPLINK_SYNC) || sync_fuzzy(self.sync1, UPLINK_SYNC));
            if !down && !up {
                continue;
            }
            let pat = if down { ADSB_SYNC } else { UPLINK_SYNC };
            let start = bit + 1 - SYNC_BITS;
            let index = start * 2 + if sync_fuzzy(self.sync0, pat) { 0 } else { 1 };
            let a = if down {
                self.demod_downlink(index)
            } else {
                self.demod_uplink(index)
            };
            let b = if down {
                self.demod_downlink(index + 1)
            } else {
                self.demod_uplink(index + 1)
            };
            let pick = match (a, b) {
                (Some(a), Some(b)) => Some(if a.1 <= b.1 {
                    (a, index)
                } else {
                    (b, index + 1)
                }),
                (Some(a), None) => Some((a, index)),
                (None, Some(b)) => Some((b, index + 1)),
                _ => None,
            };
            if let Some(((data, errs, bits), at)) = pick {
                out.push(RawFrame {
                    uplink: up,
                    data,
                    rs_errors: errs,
                    time_sec: (self.work_base + at as u64) as f64 / WORK_RATE,
                    level_db: self.level_of(at, bits),
                });
                self.pos = start + bits;
                self.sync0 = 0;
                self.sync1 = 0;
                self.fill = 0;
            }
        }
        // keep what a frame starting at the next candidate still needs
        let drop = (self.pos.saturating_sub(SYNC_BITS) * 2).min(len);
        if drop > 0 {
            self.phi.drain(..drop);
            self.pw.drain(..drop);
            self.work_base += drop as u64;
            self.pos -= drop / 2;
        }
    }
}
