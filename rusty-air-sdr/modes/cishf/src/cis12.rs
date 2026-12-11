// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CIS-12 (MS5, AT-3004D, FIRE): 12 carriers 700 - 2900 Hz, 200 Hz apart, 120 Bd DBPSK / DQPSK, pilot at 3300 Hz. Physical
//! layer only: the pilot, the carriers, the symbol clock, the PSK order and the raw phase steps of every carrier (no frame
//! format is published). Port of Cis12Decoder in core/src/cishf/cishf_dsp.cpp.

use crate::dsp::{Decoder, Moments, PSD_N, Psd, RATE, Sink, Status, c64, kv, psk_name, snr_db_of};
use num_complex::Complex64;
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

/// 12 kHz / 120 Bd.
const T: i64 = 100;
/// 5 ms: the carriers 200 Hz apart are orthogonal over it.
const W: i64 = 60;
const WOFF: i64 = 20;

pub struct Cis12Decoder {
    psd: Psd,
    buf: Vec<Complex32>,
    base: i64,
    locked: bool,
    pilot: bool,
    have_prev: bool,
    data_on: bool,
    cfo: f64,
    active: u32,
    snr: f64,
    next: i64,
    /// The absolute sample count at which the carriers were found (the end of that spectrum frame).
    lock_end: i64,
    since_timing: u32,
    miss: u32,
    line_count: u64,
    quiet: u32,
    off_count: u32,
    symbols: u64,
    unsure: u64,
    mom: Moments,
    prev: [Complex64; 12],
}

impl Cis12Decoder {
    pub fn new() -> Self {
        Cis12Decoder {
            psd: Psd::new(0.2),
            buf: Vec::new(),
            base: 0,
            locked: false,
            pilot: false,
            have_prev: false,
            data_on: false,
            cfo: 0.0,
            active: 0,
            snr: 0.0,
            next: -1,
            lock_end: 0,
            since_timing: 0,
            miss: 0,
            line_count: 0,
            quiet: 0,
            off_count: 0,
            symbols: 0,
            unsure: 0,
            mom: Moments::default(),
            prev: [Complex64::default(); 12],
        }
    }

    fn trim(&mut self, keep: usize) {
        if self.buf.len() > keep {
            let d = self.buf.len() - keep;
            self.buf.drain(..d);
            self.base += d as i64;
        }
    }

    fn search(&mut self, s: &mut Sink) {
        let nz = self.psd.noise();
        let (fp, pp) = self.psd.peak(3100.0, 3500.0);
        let narrow = self.psd.at(fp + 25.0) < pp * 0.1 && self.psd.at(fp - 25.0) < pp * 0.1;
        if pp < 30.0 * nz || !narrow {
            self.miss += 1;
            if self.miss > 8 {
                self.pilot = false;
                self.locked = false;
            }
            return;
        }
        self.miss = 0;
        self.pilot = true;
        let c = fp - 3300.0;
        if !self.locked || (c - self.cfo).abs() > 3.0 {
            self.cfo = c;
        } else {
            self.cfo += 0.2 * (c - self.cfo);
        }
        let cfo = self.cfo;
        let bh = self.psd.bin_hz();
        let mut act = 0;
        for k in 0..12 {
            let f = 700.0 + 200.0 * k as f64 + cfo;
            // 8 x the noise in 100 Hz (the C++ asked 40 x, which needs about 13 dB SNR in 3 kHz; the comb test below
            // keeps a flat OFDM signal out)
            if self.psd.band(f - 50.0, f + 50.0) > 8.0 * nz * (100.0 / bh) {
                act += 1;
            }
        }
        self.active = act;
        self.snr = snr_db_of(&self.psd, 600.0 + cfo, 3000.0 + cfo);
        // a comb: the power midway between the carriers is well below the carriers' (an OFDM modem with a pilot is flat there)
        let (mut on, mut mid) = (0.0, 0.0);
        for k in 0..12 {
            let f = 700.0 + 200.0 * k as f64 + cfo;
            on += self.psd.band(f - 20.0, f + 20.0);
            if k < 11 {
                mid += self.psd.band(f + 100.0 - 20.0, f + 100.0 + 20.0);
            }
        }
        let comb = mid * 12.0 < 0.3 * on * 11.0;
        let was = self.locked;
        // a few failed looks in a row before the carriers count as gone
        if act >= 6 && comb {
            self.locked = true;
            self.off_count = 0;
        } else if !self.locked || {
            self.off_count += 1;
            self.off_count >= 6
        } {
            self.locked = false;
        }
        if self.locked && !was {
            s.event(format!(
                "12 carriers found, pilot at {:.1} Hz (offset {:+.1} Hz)",
                3300.0 + cfo,
                cfo
            ));
            self.lock_end = self.base + self.buf.len() as i64;
            if self.next < self.lock_end - T * 150 {
                self.next = -1;
            }
        }
        if !self.locked && was {
            s.event("carriers gone");
        }
    }

    /// The carrier k over [s + WOFF, s + WOFF + W) of the absolute sample count (phase 0 at the window start).
    fn integ(&self, k: usize, s: i64) -> Complex64 {
        let f = 700.0 + 200.0 * k as f64 + self.cfo;
        let w = -2.0 * PI * f / RATE;
        let a = (s + WOFF - self.base) as usize;
        let st = Complex64::new(w.cos(), w.sin());
        let mut r = Complex64::new(1.0, 0.0);
        let mut acc = Complex64::default();
        for &v in &self.buf[a..a + W as usize] {
            acc += c64(v) * r;
            r *= st;
        }
        acc
    }

    /// The symbol clock from 24 symbols starting at s0: the middle of the widest high stretch of the energy (the
    /// window that does not straddle a phase change has the most energy).
    fn timing(&self, s0: i64) -> i64 {
        let mut ev = [0f64; (T / 2) as usize];
        for d in (0..T).step_by(2) {
            let mut e = 0.0;
            for m in 0..24 {
                for k in 0..12 {
                    e += self.integ(k, s0 + d + m * T).norm_sqr();
                }
            }
            ev[(d / 2) as usize] = e;
        }
        let h = (T / 2) as usize;
        let (mut best, mut bd) = (-1.0, 0i64);
        for c in 0..h {
            let mut sc = 0.0;
            for j in -10i64..=10 {
                sc += ev[((c as i64 + j + h as i64) % h as i64) as usize];
            }
            if sc > best {
                best = sc;
                bd = 2 * c as i64;
            }
        }
        s0 + bd
    }

    /// Reads the symbols. Every decision depends on the samples and the symbol count only, not on the input blocks.
    fn process(&mut self, s: &mut Sink) {
        let end = self.base + self.buf.len() as i64;
        const SPAN: i64 = 24 * T + T + WOFF + W;
        if self.next < 0 {
            // first: the 25 symbols before the lock (the carriers are on there), then back as far as the buffer goes
            let s0 = (self.lock_end - SPAN - T).max(self.base);
            if s0 + SPAN > end {
                return;
            }
            let cand = self.timing(s0);
            let floor = self.base.max(self.lock_end - T * 150);
            self.next = cand - T * ((cand - floor - T / 2) / T);
            self.since_timing = 0;
        }
        loop {
            if self.since_timing >= 24 {
                let s0 = self.next - T / 2;
                if s0 + SPAN > end {
                    break;
                }
                if s0 >= self.base {
                    let cand = self.timing(s0);
                    let mut diff = (cand - self.next) % T;
                    if diff > T / 2 {
                        diff -= T;
                    }
                    if diff < -T / 2 {
                        diff += T;
                    }
                    self.next += (diff / 2).clamp(-5, 5); // small steps: noise does not throw the clock about
                }
                self.since_timing = 0;
            }
            if self.next + WOFF + W > end {
                break;
            }
            if self.next < self.base {
                self.next += T;
                continue;
            }
            let mut z = [Complex64::default(); 12];
            let mut e = 0.0;
            for (k, zk) in z.iter_mut().enumerate() {
                *zk = self.integ(k, self.next);
                e += zk.norm_sqr();
            }
            let nz = self.psd.noise() / (PSD_N as f64 * 0.375) * W as f64 * 12.0; // the noise of 12 integrations
            let on = e > 6.0 * nz;
            if on && self.have_prev {
                let q = self.mom.order();
                let mut line = String::with_capacity(13);
                let mut unsure_here = 0;
                for k in 0..12 {
                    let rot = -2.0 * PI * (700.0 + 200.0 * k as f64 + self.cfo) * T as f64 / RATE; // the carrier's own turn
                    let d = z[k] * self.prev[k].conj() * Complex64::new(rot.cos(), rot.sin());
                    self.mom.add(d);
                    if q > 0 {
                        let ang = d.arg() / (2.0 * PI / q as f64);
                        let v = (ang.round() as i64).rem_euclid(q as i64);
                        if (ang - ang.round()).abs() > 0.25 {
                            unsure_here += 1;
                        }
                        line.push((b'0' + v as u8) as char);
                    } else {
                        line.push('?');
                    }
                }
                self.mom.decay(0.995);
                self.symbols += 1;
                if unsure_here > 2 {
                    self.unsure += 1;
                }
                if !self.data_on {
                    self.data_on = true;
                    s.event("symbols started");
                }
                self.line_count += 1;
                line.push(if self.line_count.is_multiple_of(6) {
                    '\n'
                } else {
                    ' '
                });
                s.text(&line);
                self.quiet = 0;
            } else if !on && self.data_on {
                self.quiet += 1;
                if self.quiet > 60 {
                    self.data_on = false;
                    s.event(format!(
                        "symbols stopped ({} symbols read, D{})",
                        self.symbols,
                        psk_name(self.mom.order())
                    ));
                    s.text("\n");
                }
            }
            self.prev = z;
            self.have_prev = on;
            self.next += T;
            self.since_timing += 1;
        }
        let keep = (T * 30).max(end - self.next + T * 30);
        self.trim(keep.max(0) as usize);
    }
}

impl Default for Cis12Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl Decoder for Cis12Decoder {
    fn reset(&mut self) {
        *self = Cis12Decoder::new();
    }
    fn push(&mut self, x: &[Complex32], s: &mut Sink) {
        // cut at the spectrum's frames: the lock then falls on the same sample whatever the input block size
        let mut x = x;
        while !x.is_empty() {
            let n = x.len().min(self.psd.until_frame());
            let (piece, rest) = x.split_at(n);
            x = rest;
            self.buf.extend_from_slice(piece);
            if self.psd.push(piece) && self.psd.frames() >= 4 {
                self.search(s);
            }
            if !self.locked {
                self.trim((T * 150) as usize); // 1.25 s kept: the symbols before the lock are read too
                continue;
            }
            self.process(s);
        }
    }
    fn status(&self) -> Status {
        let mut s = Status {
            cfo_hz: self.cfo,
            snr_db: self.snr,
            ..Default::default()
        };
        if !self.pilot {
            s.mode = "searching for the 3300 Hz pilot".into();
            return s;
        }
        let q = self.mom.order();
        let cfo = self.cfo;
        s.state = if self.locked && self.data_on && q > 0 {
            2
        } else {
            1
        };
        s.mode = if !self.locked {
            format!(
                "pilot at {:.1} Hz, the carriers are off (standby)",
                3300.0 + cfo
            )
        } else if !self.data_on {
            format!(
                "pilot at {:.1} Hz, {} carriers: no symbols yet",
                3300.0 + cfo,
                self.active
            )
        } else {
            format!("12 x 120 Bd D{}, pilot offset {cfo:+.1} Hz", psk_name(q))
        };
        s.good = self.symbols;
        s.bad = self.unsure;
        s.params = vec![
            kv("pilot", format!("{:.1} Hz", 3300.0 + cfo)),
            kv("carriers seen", format!("{} of 12", self.active)),
            kv(
                "carrier 1 .. 12",
                format!("{:.0} .. {:.0} Hz", 700.0 + cfo, 2900.0 + cfo),
            ),
            kv("symbol rate", "120 Bd"),
            kv(
                "modulation",
                if q > 0 {
                    format!("D{}", psk_name(q))
                } else {
                    "-".into()
                },
            ),
            kv(
                "phase-step spread",
                format!("M2 {:.2}  M4 {:.2}", self.mom.m2(), self.mom.m4()),
            ),
            kv(
                "symbols",
                format!("{} ({} unsure)", self.symbols, self.unsure),
            ),
            kv("SNR", format!("{:.1} dB", self.snr)),
        ];
        s
    }
}
