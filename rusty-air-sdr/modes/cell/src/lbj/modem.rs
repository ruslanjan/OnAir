// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LBJ modem: 1200 bit/s 2-FSK (about +-4 kHz) on a 25 kHz railway channel -> POCSAG codewords. The input is the
//! channel at 48 kHz (the engine mixes and resamples): 6 kHz channel filter, FM discriminator, 1.5 kHz smoothing, a
//! running mean as the slicer threshold, and a sync-word search at all 40 sample phases in both polarities. After a
//! sync the bits are read at the found phase, batch by batch, re-timed on each following sync word.

use super::pocsag::{Burst, SYNC_WORD};
use crate::util::{Bq, clean, db};
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

pub const WORK: f64 = 48_000.0;
const SPS: u64 = 40;
const MAX_BATCHES: i32 = 6;
const DC_TAU: f64 = 0.03;
const AVG: i64 = 2;
const RING: usize = 1 << 16;
const MASK: u64 = RING as u64 - 1;

#[derive(Clone, Copy)]
struct Hit {
    n: u64,
    errs: i32,
    inv: bool,
}

pub struct Modem {
    lp1: [Bq; 2],
    lp2: [Bq; 2],
    post: Bq,
    prev: Complex32,
    ring: Vec<f64>,
    n: u64,
    dc: f64,
    pw: f64,
    floor: f64,
    pub level_db: f64,
    pub snr_db: f64,
    reg: [u32; SPS as usize],
    prev_word: [u32; SPS as usize],
    pend_active: bool,
    pend_until: u64,
    hits: Vec<Hit>,
    lock_active: bool,
    end: u64,
    inv: bool,
    lock_dc: f64,
    batches: i32,
    cur: Burst,
    pub syncs: u64,
}

impl Default for Modem {
    fn default() -> Self {
        Self::new()
    }
}

impl Modem {
    pub fn new() -> Modem {
        let ch = 6000.0;
        Modem {
            lp1: [Bq::lowpass(ch, WORK, 0.5412), Bq::lowpass(ch, WORK, 0.5412)],
            lp2: [Bq::lowpass(ch, WORK, 1.3066), Bq::lowpass(ch, WORK, 1.3066)],
            post: Bq::lowpass(1500.0, WORK, std::f64::consts::FRAC_1_SQRT_2),
            prev: Complex32::new(0.0, 0.0),
            ring: vec![0.0; RING],
            n: 0,
            dc: 0.0,
            pw: 0.0,
            floor: 0.0,
            level_db: -200.0,
            snr_db: 0.0,
            reg: [0; SPS as usize],
            prev_word: [0; SPS as usize],
            pend_active: false,
            pend_until: 0,
            hits: Vec::new(),
            lock_active: false,
            end: 0,
            inv: false,
            lock_dc: 0.0,
            batches: 0,
            cur: Burst::default(),
            syncs: 0,
        }
    }

    pub fn time_sec(&self) -> f64 {
        self.n as f64 / WORK
    }

    pub fn in_burst(&self) -> bool {
        self.lock_active || self.pend_active
    }

    fn soft(&self, idx: u64) -> f64 {
        self.ring[(idx & MASK) as usize]
    }

    fn avg_at(&self, c: u64) -> f64 {
        let mut acc = 0.0;
        for k in -AVG..=AVG {
            acc += self.soft(c.wrapping_add(k as u64));
        }
        acc / (2 * AVG + 1) as f64
    }

    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<Burst>) {
        for &v in x {
            self.process(clean(v), out);
        }
    }

    fn process(&mut self, v: Complex32, out: &mut Vec<Burst>) {
        let mut re = self.lp1[0].run(v.re as f64);
        let mut im = self.lp1[1].run(v.im as f64);
        re = self.lp2[0].run(re);
        im = self.lp2[1].run(im);
        let y = Complex32::new(re as f32, im as f32);
        let d = (y * self.prev.conj()).arg() as f64;
        self.prev = y;
        let s = self.post.run(d);
        self.ring[(self.n & MASK) as usize] = s;
        self.dc += (s - self.dc) / (DC_TAU * WORK);
        let p = re * re + im * im;
        self.pw += (p - self.pw) / 2400.0;
        if self.floor <= 0.0 || self.pw < self.floor {
            self.floor = self.pw;
        } else {
            self.floor += (self.pw - self.floor) * 1e-5;
        }
        if self.n & 0x3FF == 0 {
            self.level_db = db(self.pw);
            self.snr_db = if self.floor > 0.0 {
                10.0 * ((self.pw + 1e-30) / (self.floor + 1e-30)).log10()
            } else {
                0.0
            };
        }
        let mut sum5 = 0.0;
        for k in 0..(2 * AVG + 1) as u64 {
            sum5 += self.soft(self.n.wrapping_sub(k));
        }
        sum5 /= (2 * AVG + 1) as f64;
        let ph = (self.n % SPS) as usize;
        self.prev_word[ph] = (self.prev_word[ph] << 1) | (self.reg[ph] >> 31);
        self.reg[ph] = (self.reg[ph] << 1) | u32::from(sum5 > self.dc);
        if !self.lock_active && self.n > 4000 {
            let e = (self.reg[ph] ^ SYNC_WORD).count_ones() as i32;
            let ee = e.min(32 - e);
            let mut accept = ee <= 2;
            if !accept && ee <= 5 {
                // a weaker sync is believed only after a preamble (alternating bits) in front of it
                let pw = self.prev_word[ph];
                let pe = (pw ^ 0xAAAA_AAAA)
                    .count_ones()
                    .min((pw ^ 0x5555_5555).count_ones());
                accept = pe <= 6;
            }
            if accept {
                if !self.pend_active {
                    self.pend_active = true;
                    self.pend_until = self.n + 12;
                    self.hits.clear();
                }
                if self.hits.len() < 64 {
                    self.hits.push(Hit {
                        n: self.n - AVG as u64,
                        errs: ee,
                        inv: e >= 16,
                    });
                }
            }
            if self.pend_active && self.n >= self.pend_until {
                self.finish_pending();
            }
        }
        self.n += 1;
        if self.lock_active {
            self.service_lock(out);
        }
    }

    fn finish_pending(&mut self) {
        self.pend_active = false;
        let Some(best) = self.hits.iter().map(|h| h.errs).min() else {
            return;
        };
        let inv = self
            .hits
            .iter()
            .find(|h| h.errs == best)
            .is_some_and(|h| h.inv);
        let mut pos: Vec<u64> = self
            .hits
            .iter()
            .filter(|h| h.errs == best && h.inv == inv)
            .map(|h| h.n)
            .collect();
        pos.sort_unstable();
        self.end = pos[pos.len() / 2];
        self.inv = inv;
        self.lock_dc = self.dc;
        self.batches = 0;
        self.cur = Burst {
            sync_errors: best,
            time_sec: self.end as f64 / WORK,
            level_db: db(self.pw) as f32,
            cfo_hz: (self.lock_dc * WORK / (2.0 * PI)) as f32,
            ..Burst::default()
        };
        self.lock_active = true;
        self.syncs += 1;
    }

    fn service_lock(&mut self, out: &mut Vec<Burst>) {
        let need = self.end + SPS * 545 + 4 + AVG as u64;
        if self.n < need {
            return;
        }
        let v: Vec<f64> = (0..512u64)
            .map(|i| self.avg_at(self.end + SPS * (i + 1)))
            .collect();
        // the batch's own slicer threshold: midpoint of the two clusters
        let (mut thr, mut hi, mut lo) = (self.lock_dc, 1.0, -1.0);
        for _ in 0..3 {
            let (mut sh, mut sl, mut nh, mut nl) = (0.0, 0.0, 0, 0);
            for &x in &v {
                if x > thr {
                    sh += x;
                    nh += 1;
                } else {
                    sl += x;
                    nl += 1;
                }
            }
            if nh < 20 || nl < 20 {
                break;
            }
            hi = sh / nh as f64;
            lo = sl / nl as f64;
            thr = (hi + lo) / 2.0;
        }
        let amp = ((hi - lo) / 2.0f64).max(1e-6);
        if self.batches == 0 {
            self.cur.cfo_hz = (thr * WORK / (2.0 * PI)) as f32;
        }
        for w in 0..16 {
            let mut cw = 0u32;
            for b in 0..32 {
                let x = v[w * 32 + b] - thr;
                cw = (cw << 1) | u32::from((x > 0.0) != self.inv);
                self.cur.rel.push((x.abs() / amp).min(2.0) as f32);
            }
            self.cur.words.push(cw);
        }
        // the next sync word, searched +-3 samples around its expected place (also tracks the clock)
        let (mut best_err, mut best_d) = (99, 0i64);
        for dlt in -3i64..=3 {
            let e2 = (self.end + SPS * 544).wrapping_add(dlt as u64);
            let mut cw = 0u32;
            for b in 0..32u64 {
                let bit = (self.avg_at(e2 - SPS * (31 - b)) > thr) != self.inv;
                cw = (cw << 1) | u32::from(bit);
            }
            let err = (cw ^ SYNC_WORD).count_ones() as i32;
            if err < best_err {
                best_err = err;
                best_d = dlt;
            }
        }
        self.batches += 1;
        if best_err <= 6 && self.batches < MAX_BATCHES {
            self.end = (self.end + SPS * 544).wrapping_add(best_d as u64);
            self.lock_dc = thr;
            return;
        }
        self.lock_active = false;
        self.reg = [0; SPS as usize];
        out.push(std::mem::take(&mut self.cur));
    }
}
