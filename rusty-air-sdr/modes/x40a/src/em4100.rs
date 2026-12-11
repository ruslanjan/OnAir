// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! EM4100 / EM4102 LF RFID tags at 125 kHz (port of `core/src/x40/x40_em4100.cpp`): the tag loads the reader's carrier with a
//! 64-bit Manchester frame at RF/64 (RF/32 is read too): 9 header ones, ten rows of 4 data bits with even parity, four column
//! parities and a stop 0. The envelope is sliced with a hysteresis comparator; the times between changes give one or two
//! half-bits; every 128 half-bits are tested against the frame rules. Receive only.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("em4100");
pub const RATE: f64 = 64_000.0;

const WORK: f64 = 32_000.0;
const CUT: f64 = 10_000.0;
const HALVES: usize = 128;

#[derive(Clone, Default)]
struct Lane {
    nominal: f64,
    est: f64,
    h: Vec<u8>,
    last_edge: f64,
    valid: bool,
    abs_end: u64,
    last_frame_end: u64,
}

#[derive(Default)]
pub struct EmDec {
    dec: Decimator,
    rate: f64,
    n: u64,
    y1: f32,
    hi: f32,
    lo: f32,
    mean: f32,
    swing: f32,
    noise_acc: f32,
    prev_e: f32,
    init: bool,
    state: i32,
    lanes: [Lane; 2],
    best_lane: usize,
    last_id: u64,
    last_row: f64,
    reads: u64,
    tags: u64,
    last_text: String,
}

/// The 64-bit frame of a 40-bit payload.
pub fn em4100_bits(d40: u64) -> Vec<u8> {
    let mut b = vec![1u8; 9];
    let mut col = [0u8; 4];
    for r in 0..10 {
        let mut p = 0;
        for c in 0..4 {
            let bit = ((d40 >> (39 - (4 * r + c))) & 1) as u8;
            b.push(bit);
            p ^= bit;
            col[c] ^= bit;
        }
        b.push(p);
    }
    b.extend_from_slice(&col);
    b.push(0);
    b
}

fn frame(h: &[u8], pol: u8) -> Option<u64> {
    let mut b = [0u8; 64];
    for i in 0..64 {
        let (a, c) = (h[2 * i], h[2 * i + 1]);
        if a == c {
            return None;
        }
        b[i] = if pol != 0 { a } else { 1 - a };
    }
    if b[..9].contains(&0) || b[63] != 0 {
        return None;
    }
    let mut col = [0u8; 4];
    let mut v = 0u64;
    for r in 0..10 {
        let mut p = 0;
        for c in 0..4 {
            let bit = b[9 + 5 * r + c];
            p ^= bit;
            col[c] ^= bit;
            v = v << 1 | bit as u64;
        }
        if p != b[9 + 5 * r + 4] {
            return None;
        }
    }
    for c in 0..4 {
        if col[c] != b[59 + c] {
            return None;
        }
    }
    Some(v)
}

impl EmDec {
    pub fn new() -> Self {
        EmDec {
            last_id: u64::MAX,
            ..EmDec::default()
        }
    }

    fn depth_db(&self) -> f32 {
        if self.mean > 0.0 && self.swing > 0.0 {
            20.0 * (self.swing / self.mean).max(1e-6).log10()
        } else {
            -99.0
        }
    }

    fn sample(&mut self, e: f32, out: &mut Sink) {
        self.n += 1;
        let t = self.n as f64 / self.rate;
        self.y1 += 0.5 * (e - self.y1);
        self.mean += 0.0005 * (e - self.mean);
        if !self.init {
            self.init = true;
            self.hi = self.y1;
            self.lo = self.y1;
            self.mean = e;
        }
        let d = 1.0 / (0.06 * self.rate) as f32;
        if self.y1 > self.hi {
            self.hi = self.y1;
        } else {
            self.hi -= d * (self.hi - self.y1);
        }
        if self.y1 < self.lo {
            self.lo = self.y1;
        } else {
            self.lo += d * (self.y1 - self.lo);
        }
        let span = self.hi - self.lo;
        let mid = 0.5 * (self.hi + self.lo);
        let dd = e - self.prev_e;
        self.prev_e = e;
        if dd.abs() < 0.25 * span + 1e-9 {
            self.noise_acc += 0.001 * (dd * dd - self.noise_acc);
        }
        let sigma = (self.noise_acc.max(1e-20) * 0.5).sqrt();
        if span < 5.0 * sigma + 1e-6 * self.mean.max(1e-6) {
            self.state = 0;
            return;
        }
        let hyst = 0.22 * span;
        let mut ns = self.state;
        if self.y1 > mid + hyst {
            ns = 1;
        } else if self.y1 < mid - hyst {
            ns = 0;
        }
        if ns != self.state {
            let prev = self.state;
            self.state = ns;
            self.swing = 0.99 * self.swing + 0.01 * span;
            self.edge(t, prev, out);
        }
    }

    fn edge(&mut self, t: f64, prev: i32, out: &mut Sink) {
        for li in 0..2 {
            let l = &mut self.lanes[li];
            if !l.valid {
                l.valid = true;
                l.last_edge = t;
                continue;
            }
            let dt = t - l.last_edge;
            l.last_edge = t;
            let r = dt / l.est;
            let nh;
            if r > 0.6 && r < 1.45 {
                nh = 1;
                l.est += 0.05 * (dt - l.est);
            } else if r > 1.6 && r < 2.45 {
                nh = 2;
                l.est += 0.02 * (dt * 0.5 - l.est);
            } else {
                l.h.clear();
                l.est = l.nominal;
                continue;
            }
            l.est = l.est.clamp(l.nominal * 0.85, l.nominal * 1.15);
            for _ in 0..nh {
                l.h.push(prev as u8);
                l.abs_end += 1;
            }
            if l.h.len() > 400 {
                l.h.drain(..200);
            }
            self.try_frame(li, t, out);
        }
    }

    fn try_frame(&mut self, li: usize, t: f64, out: &mut Sink) {
        for lag in 0..4 {
            let l = &self.lanes[li];
            if l.h.len() < HALVES + lag {
                return;
            }
            let start = l.h.len() - HALVES - lag;
            for pol in 0..2u8 {
                let Some(v) = frame(&l.h[start..start + HALVES], pol) else {
                    continue;
                };
                let end = l.abs_end - lag as u64;
                if l.last_frame_end != 0 && end < l.last_frame_end + 100 {
                    return;
                }
                self.lanes[li].last_frame_end = end;
                self.best_lane = li;
                self.got(v, li, t, out);
                return;
            }
        }
    }

    fn got(&mut self, v: u64, li: usize, now: f64, out: &mut Sink) {
        self.reads += 1;
        let ver = ((v >> 32) & 0xFF) as u32;
        let id = (v & 0xFFFF_FFFF) as u32;
        self.last_text = format!("{ver:02X} {id:08X}");
        if v == self.last_id && now - self.last_row < 3.0 {
            self.last_row = now;
            out.good(self.depth_db(), 0.0);
            return;
        }
        if v != self.last_id {
            self.tags += 1;
        }
        self.last_id = v;
        self.last_row = now;
        out.good(self.depth_db(), 0.0);
        let rf = if li == 1 { 32 } else { 64 };
        out.row_with(
            "Tag",
            format!("{ver:02X}{id:08X}"),
            format!(
                "version / customer {:02X}, ID {:08X} ({}), upper 16 bits of the ID {}, lower 16 bits {}, RF/{}",
                ver,
                id,
                id,
                id >> 16,
                id & 0xFFFF,
                rf
            ),
            to_db(self.mean * self.mean),
            vec![
                ("version".into(), format!("{ver:02X}")),
                ("tag_id".into(), format!("{id:08X}")),
                ("rf".into(), format!("RF/{rf}")),
            ],
        );
    }
}

impl Decoder for EmDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.lanes[0].nominal = 64.0 / 125000.0 / 2.0;
        self.lanes[1].nominal = 32.0 / 125000.0 / 2.0;
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.n = 0;
        self.y1 = 0.0;
        self.hi = 0.0;
        self.lo = 0.0;
        self.init = false;
        self.state = 0;
        self.mean = 0.0;
        self.swing = 0.0;
        self.noise_acc = 0.0;
        for l in self.lanes.iter_mut() {
            l.est = l.nominal;
            l.h.clear();
            l.last_edge = 0.0;
            l.valid = false;
            l.abs_end = 0;
            l.last_frame_end = 0;
        }
        self.last_id = u64::MAX;
        self.last_row = -1e9;
        self.reads = 0;
        self.tags = 0;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            if let Some(a) = self.dec.push(s) {
                self.sample(a.norm(), out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.init {
            t.headline = "waiting for data".into();
            return;
        }
        t.headline = if self.tags > 0 {
            format!("{} tag reads, last {}", self.reads, self.last_text)
        } else {
            "carrier found, no tag read yet".into()
        };
        t.fact(
            "carrier level",
            format!("{:.1} dB (relative)", to_db(self.mean * self.mean)),
        );
        t.fact(
            "modulation depth",
            if self.swing > 0.0 && self.mean > 0.0 {
                format!("{:.1} % of the carrier", 100.0 * self.swing / self.mean)
            } else {
                "none seen".into()
            },
        );
        t.fact(
            "tags seen",
            format!("{} different, {} reads", self.tags, self.reads),
        );
        t.fact(
            "bit rate",
            format!(
                "RF/{}",
                (self.lanes[self.best_lane].est * 2.0 * 125000.0).round() as i64
            ),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Decoder, RATE, Box::new(EmDec::new())))
}

/// A tag at the carrier (amplitude 1) loaded by `depth` while the Manchester half-bit is high (one-pole 20 kHz edges).
pub fn em_tag(
    id: u64,
    depth: f64,
    rf_div: f64,
    clock_ppm: f64,
    invert: bool,
    fs: f64,
    seconds: f64,
) -> Vec<C32> {
    let bits = em4100_bits(id);
    let half = rf_div / 125000.0 / 2.0 * (1.0 + clock_ppm * 1e-6);
    let a = (1.0 - (-2.0 * PI * 20000.0 / fs).exp()) as f32;
    let mut y = 0f32;
    (0..(fs * seconds) as usize)
        .map(|i| {
            let tt = i as f64 / fs - 0.05;
            let mut lvl = 0u8;
            if tt >= 0.0 {
                let hidx = (tt / half) as usize;
                let bi = (hidx / 2) % 64;
                lvl = if hidx.is_multiple_of(2) {
                    bits[bi]
                } else {
                    1 - bits[bi]
                };
                if invert {
                    lvl = 1 - lvl;
                }
            }
            y += a * (lvl as f32 - y);
            C32::new(1.0 - depth as f32 * y, 0.0)
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(LoopGen::new(
        ID,
        em_tag(0x0123456789, 0.08, 64.0, 0.0, false, RATE, 4.0),
        0.003,
        3,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn has(o: &rusty_air_sdr_core::RxOutput, id: u64) -> bool {
        let want = format!("Tag {id:010X}:");
        o.decodes.iter().any(|d| d.summary.starts_with(&want))
    }

    #[test]
    fn ids_both_rates_and_polarities() {
        for id in [0x0123456789u64, 0xFFFFFFFFFF, 0x0000000001, 0xA55A5AA5C3] {
            for inv in [false, true] {
                for rf in [64.0, 32.0] {
                    let x = em_tag(id, 0.08, rf, 0.0, inv, RATE, 0.6);
                    let o = run(receiver().as_mut(), &x, 4096);
                    assert!(has(&o, id), "{id:x} inv {inv} rf {rf}: {:?}", o.decodes);
                    assert_eq!(o.decodes.len(), 1);
                }
            }
        }
    }

    #[test]
    fn clock_offset_noise() {
        for ppm in [40000.0, -40000.0] {
            let x = em_tag(0x0123456789, 0.08, 64.0, ppm, false, RATE, 0.8);
            assert!(
                has(&run(receiver().as_mut(), &x, 4096), 0x0123456789),
                "{ppm}"
            );
        }
        // carrier 2.5 kHz off, CNR 45 dB in 10 kHz
        let mut x = em_tag(0x1234ABCD99, 0.08, 64.0, 0.0, false, RATE, 2.0);
        let mut ph = 0f64;
        for v in x.iter_mut() {
            ph += 2.0 * PI * 2500.0 / RATE;
            *v *= C32::new(ph.cos() as f32, ph.sin() as f32);
        }
        add_noise(&mut x, (10f64.powf(-4.5) * RATE / 10e3 / 2.0).sqrt(), 1);
        let o = run(receiver().as_mut(), &x, 4096);
        assert!(has(&o, 0x1234ABCD99));
        assert_eq!(o.decodes.len(), 1);
    }

    #[test]
    fn blocks_noise_robust() {
        let x = em_tag(0xA55A5AA5C3, 0.08, 64.0, 0.0, false, RATE, 0.6);
        for b in [1, 37, 4096] {
            assert!(
                has(&run(receiver().as_mut(), &x, b), 0xA55A5AA5C3),
                "block {b}"
            );
        }
        let mut x = vec![C32::new(1.0, 0.0); (RATE * 30.0) as usize];
        add_noise(&mut x, (1e-4 * RATE / 10e3 / 2.0f64).sqrt(), 100);
        assert!(run(receiver().as_mut(), &x, 4096).decodes.is_empty());
        robustness(receiver(), RATE);
    }
}
