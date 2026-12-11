// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GBAS VDB: bursts in 62.5 ms slots of a 500 ms frame, D8PSK at 10 500 symbols/s. The burst layout (training sequence,
//! scrambler) is only in ICAO Annex 10 Volume I and RTCA DO-246, neither of which is public, so this is a detector: the slot
//! pattern and the symbol rate line. Nothing of the message content is claimed.

use super::{Dec, Facts, Sink};
use crate::util::{Noise, db, lowpass};
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::ComplexFir;
use std::collections::VecDeque;
use std::f64::consts::PI;

/// The work rate.
pub const RATE: f64 = 100e3;
const MA: usize = 100;

pub struct Gbas {
    lp: ComplexFir,
    ma: [f32; MA],
    ma_sum: f32,
    ma_w: usize,
    n: i64,
    start_at: i64,
    noise: f32,
    acc: f32,
    in_b: bool,
    sym_ok: bool,
    low_count: i32,
    slots: i32,
    line: Complex32,
    refl: Complex32,
    bursts: VecDeque<f64>,
    total: u64,
    frames: u64,
}

impl Default for Gbas {
    fn default() -> Self {
        Self::new()
    }
}

impl Gbas {
    pub fn new() -> Gbas {
        Gbas {
            lp: lowpass(RATE, 13e3, 20e3),
            ma: [0.0; MA],
            ma_sum: 0.0,
            ma_w: 0,
            n: 0,
            start_at: 0,
            noise: 0.0,
            acc: 0.0,
            in_b: false,
            sym_ok: false,
            low_count: 0,
            slots: 0,
            line: Complex32::default(),
            refl: Complex32::default(),
            bursts: VecDeque::new(),
            total: 0,
            frames: 0,
        }
    }
    fn close(&mut self, end_at: i64, s: &mut Sink) {
        let dur = (end_at - self.start_at) as f64 / RATE;
        if !(0.005..=0.08).contains(&dur) {
            return;
        }
        self.total += 1;
        let t = self.start_at as f64 / RATE;
        if self.line.norm() > 3.0 * self.refl.norm() {
            self.sym_ok = true;
        }
        self.bursts.push_back(t);
        while self.bursts.front().is_some_and(|&b| t - b > 2.0) {
            self.bursts.pop_front();
        }
        let mut used = [false; 8];
        let t0 = self.bursts[0];
        for &b in &self.bursts {
            used[(((b - t0 + 0.0001) % 0.5) / 0.0625) as usize % 8] = true;
        }
        self.slots = used.iter().filter(|&&u| u).count() as i32;
        self.frames += 1;
        let lvl = self.acc / ((end_at - self.start_at).max(1) as f32) / self.noise.max(1e-12);
        s.good(db(lvl as f64), 0.0);
        if self.frames % 16 == 1 {
            s.row(
                "Bursts",
                &format!("{:.1} ms", dur * 1e3),
                &self.text(),
                0.0,
                None,
            );
        }
    }
    fn text(&self) -> String {
        format!(
            "{} of 8 slots busy, symbol rate {}",
            self.slots,
            if self.sym_ok {
                "10 500 /s seen"
            } else {
                "not confirmed"
            }
        )
    }
}

impl Dec for Gbas {
    fn feed(&mut self, x: &[Complex32], s: &mut Sink) {
        for &v in x {
            let v = self.lp.process_sample(v);
            let p = v.norm_sqr();
            self.ma_sum += p - self.ma[self.ma_w];
            self.ma[self.ma_w] = p;
            self.ma_w = (self.ma_w + 1) % MA;
            if self.ma_w == 0 {
                self.ma_sum = self.ma.iter().sum(); // no drift
            }
            let pa = self.ma_sum / MA as f32; // 1 ms average, so noise peaks do not join into bursts
            if self.n < 4000 {
                if self.n >= 2000 {
                    self.noise += pa;
                }
                if self.n == 3999 {
                    self.noise /= 2000.0;
                }
                self.n += 1;
                continue;
            }
            let on = pa > self.noise * 4.0;
            if on && !self.in_b {
                self.in_b = true;
                self.start_at = self.n;
                self.acc = 0.0;
                self.line = Complex32::default();
                self.refl = Complex32::default();
            }
            if self.in_b {
                let t = (self.n % 200_000) as f64 / RATE; // 2 s: whole turns of both lines
                self.line += Complex32::from_polar(p, (-2.0 * PI * 10500.0 * t) as f32);
                self.refl += Complex32::from_polar(p, (-2.0 * PI * 7300.0 * t) as f32);
                self.acc += p;
                self.low_count = if on { 0 } else { self.low_count + 1 };
                if self.low_count > 200 {
                    self.in_b = false;
                    self.close(self.n - 200, s);
                }
            } else {
                self.noise += (p - self.noise) * 2e-5;
            }
            self.n += 1;
        }
    }
    fn reset(&mut self) {
        let (total, frames) = (self.total, self.frames);
        *self = Gbas::new();
        self.total = total;
        self.frames = frames;
    }
    fn fill(&self, t: &mut Facts) {
        t.headline = if self.frames > 0 {
            self.text()
        } else {
            "listening for VDB bursts".into()
        };
        t.fact(
            "content",
            "not decoded: the burst format is only in ICAO Annex 10 and RTCA DO-246, which are not public",
        );
        t.fact("bursts", self.total.to_string());
    }
}

/// D8PSK bursts of about 50 ms in `slots` of each 500 ms frame, sine-shaped symbols, at `fs`.
pub fn gbas_scene(fs: f64, slots: &[usize], frames: usize, seed: u64) -> Vec<Complex32> {
    let mut r = Noise::new(seed);
    let mut x = vec![Complex32::default(); (fs * (0.1 + 0.5 * frames as f64)) as usize];
    let syms = (0.05 * 10500.0) as usize;
    let sps = fs / 10500.0;
    for f in 0..frames {
        for &s in slots {
            let t0 = 0.05 + 0.5 * f as f64 + 0.0625 * s as f64;
            let a = (t0 * fs) as usize;
            let mut state = 0.0f64;
            for i in 0..syms {
                state += (r.next_u64() >> 61) as f64 * PI / 4.0;
                let sy = Complex32::from_polar(1.0, state as f32);
                for k in 0..sps as usize {
                    let u = (k as f64 + 0.5) / sps;
                    let j = a + (i as f64 * sps) as usize + k;
                    if j < x.len() {
                        x[j] += sy * (PI * u).sin() as f32;
                    }
                }
            }
        }
    }
    x
}
