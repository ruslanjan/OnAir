// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MSK demodulation of one bit rate, and the RTCM message framing of its bits.
//!
//! The instantaneous frequency (phase step between samples) is integrated over
//! each bit (integrate and dump). The carrier is the midpoint of the two tone
//! clusters (k-means, so a long run of one tone does not pull it). The bit
//! clock is found by the phase with the most |integral| energy and then
//! followed by comparing the energy at boundaries shifted by up to 4 samples.
//! The receiver hands it whole blocks (one second), as the C++ engine did.

use super::rtcm::{self, Body, Header, Message, WORD_BITS};
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::fir::{ComplexFir, lowpass_taps};
use std::f64::consts::PI;

/// What the framing found.
#[derive(Clone, Debug, PartialEq)]
pub enum Frame {
    /// A message with every data word good.
    Good(Message),
    /// A header whose data words failed (count of bad words).
    Damaged(Header, usize),
}

pub struct RateDemod {
    pub bit_rate: f64,
    fs: f64,
    filter: ComplexFir,
    filtered: Vec<Complex32>,
    fbuf: Vec<f64>,
    cum: Vec<f64>,
    pos: f64,
    timed: bool,
    prev: (f64, f64),
    have_prev: bool,
    /// Carrier offset from 0 Hz, Hz.
    pub carrier_hz: f64,
    have_carrier: bool,
    pending: Vec<u8>,
    consumed: u64,
    /// Absolute bit index where the next header is expected (in sync).
    expect: Option<u64>,
    pub bits_seen: u64,
    pub good: u64,
    pub damaged: u64,
}

impl RateDemod {
    pub fn new(bit_rate: f64, fs: f64) -> Self {
        RateDemod {
            bit_rate,
            fs,
            filter: ComplexFir::new(lowpass_taps(
                ((0.75 * bit_rate + 80.0) / fs) as f32,
                (bit_rate / fs) as f32,
            )),
            filtered: Vec::new(),
            fbuf: Vec::new(),
            cum: Vec::new(),
            pos: 0.0,
            timed: false,
            prev: (0.0, 0.0),
            have_prev: false,
            carrier_hz: 0.0,
            have_carrier: false,
            pending: Vec::new(),
            consumed: 0,
            expect: None,
            bits_seen: 0,
            good: 0,
            damaged: 0,
        }
    }

    pub fn reset(&mut self) {
        *self = RateDemod::new(self.bit_rate, self.fs);
    }

    fn integral(&self, start: f64, len: f64, shift: i64) -> f64 {
        let a = start.round() as i64 + shift;
        let b = (start + len).round() as i64 + shift;
        let get = |i: i64| -> f64 {
            usize::try_from(i)
                .ok()
                .and_then(|i| self.cum.get(i))
                .copied()
                .unwrap_or(0.0)
        };
        get(b) - get(a)
    }

    /// One block of samples (finite values). Returns the frames found.
    pub fn process(&mut self, iq: &[Complex32]) -> Vec<Frame> {
        let sps = self.fs / self.bit_rate;
        if iq.is_empty() || sps.is_nan() || sps < 4.0 {
            return Vec::new();
        }
        let before = self.fbuf.len();
        self.filter.process(iq, &mut self.filtered);
        for &x in &self.filtered {
            let c = (f64::from(x.re), f64::from(x.im));
            if self.have_prev {
                let (pr, pi) = self.prev;
                let re = c.0 * pr + c.1 * pi;
                let im = c.1 * pr - c.0 * pi;
                self.fbuf.push(im.atan2(re) * self.fs / (2.0 * PI));
            }
            self.prev = c;
            self.have_prev = true;
        }
        let fresh = self.fbuf.len() - before;
        if fresh == 0 {
            return Vec::new();
        }
        if fresh as f64 >= sps * 8.0 {
            let new = &self.fbuf[before..];
            let mean = new.iter().sum::<f64>() / fresh as f64;
            let (mut split, mut mid) = (mean, mean);
            for _ in 0..12 {
                let (mut hi, mut lo, mut nh, mut nl) = (0.0, 0.0, 0usize, 0usize);
                for &f in new {
                    if f >= split {
                        hi += f;
                        nh += 1;
                    } else {
                        lo += f;
                        nl += 1;
                    }
                }
                if nh == 0 || nl == 0 {
                    mid = mean;
                    break;
                }
                mid = 0.5 * (hi / nh as f64 + lo / nl as f64);
                if (mid - split).abs() < 1e-6 {
                    break;
                }
                split = mid;
            }
            if mid.is_finite() {
                self.carrier_hz = if self.have_carrier {
                    0.6 * self.carrier_hz + 0.4 * mid
                } else {
                    mid
                };
                self.have_carrier = true;
            }
        }
        let carrier = self.carrier_hz;
        self.cum.clear();
        self.cum.reserve(self.fbuf.len() + 1);
        let mut acc = 0.0;
        self.cum.push(0.0);
        for &f in &self.fbuf {
            acc += f - carrier;
            self.cum.push(acc);
        }

        if !self.timed {
            let nbits = (self.fbuf.len() as f64 / sps).floor() as i64 - 2;
            if nbits < 8 || (self.fbuf.len() as f64) < sps * 40.0 {
                return Vec::new();
            }
            let phases = sps.floor() as usize;
            let (mut best_e, mut best) = (-1.0, 0usize);
            for ph in 0..phases {
                let e: f64 = (0..nbits - 1)
                    .map(|k| {
                        self.integral(ph as f64 + 5.0 + k as f64 * sps, sps, 0)
                            .abs()
                    })
                    .sum();
                if e > best_e {
                    best_e = e;
                    best = ph;
                }
            }
            self.pos = best as f64 + 5.0;
            self.timed = true;
        }

        let mut e = [0f64; 9];
        while self.pos + sps + 6.0 <= self.fbuf.len() as f64 {
            let v = self.integral(self.pos, sps, 0);
            self.pending.push(u8::from(v > 0.0));
            for (s, ei) in e.iter_mut().enumerate() {
                *ei += self.integral(self.pos, sps, s as i64 - 4).abs();
            }
            self.pos += sps;
            self.bits_seen += 1;
        }
        let mut best_s = 4;
        for i in 0..9 {
            if e[i] > e[best_s] {
                best_s = i;
            }
        }
        if e[best_s] > e[4] * 1.02 {
            self.pos += best_s as f64 - 4.0;
        }
        let cut = ((self.pos.floor() as i64 - 5).max(0) as usize).min(self.fbuf.len());
        self.fbuf.drain(..cut);
        self.pos -= cut as f64;
        self.scan()
    }

    fn scan(&mut self) -> Vec<Frame> {
        let mut out = Vec::new();
        let mut s = 0usize;
        let p = &self.pending;
        while s + 2 * WORD_BITS <= p.len() {
            let abs = self.consumed + s as u64;
            let Some((h, pol, mut a29, mut a30)) = rtcm::find_header(&p[s..]) else {
                s += 1;
                continue;
            };
            let total = WORD_BITS * (2 + usize::from(h.length));
            if s + total > p.len() {
                break;
            }
            let in_sync = self.expect == Some(abs);
            let mut body = Vec::with_capacity(24 * usize::from(h.length));
            let mut bad = 0usize;
            for w in 0..usize::from(h.length) {
                let raw = &p[s + WORD_BITS * (2 + w)..s + WORD_BITS * (3 + w)];
                if let Some((d, b29, b30)) = rtcm::decode_word(raw, pol, a29, a30, false) {
                    body.extend_from_slice(&d);
                    a29 = b29;
                    a30 = b30;
                } else {
                    bad += 1;
                    a29 = raw[28] ^ pol;
                    a30 = raw[29] ^ pol;
                    body.extend_from_slice(&[0; 24]);
                }
            }
            if bad == 0 && !in_sync && h.length < 2 {
                // a short message out of sync has few parity bits: it must be
                // followed by another header
                if s + total + 2 * WORD_BITS > p.len() {
                    break;
                }
                match rtcm::find_header(&p[s + total..]) {
                    Some((_, pol2, _, _)) if pol2 == pol => {}
                    _ => {
                        s += 1;
                        continue;
                    }
                }
            }
            if bad == 0 {
                let body = rtcm::parse_body(h.msg_type, &body);
                let body = if matches!(body, Body::Other) && h.msg_type == 6 {
                    Body::Null
                } else {
                    body
                };
                out.push(Frame::Good(Message { header: h, body }));
                self.good += 1;
                self.expect = Some(abs + total as u64);
                s += total;
            } else {
                out.push(Frame::Damaged(h, bad));
                self.damaged += 1;
                self.expect = None;
                s += 2 * WORD_BITS;
            }
        }
        let s = s.min(self.pending.len());
        self.consumed += s as u64;
        self.pending.drain(..s);
        out
    }
}
