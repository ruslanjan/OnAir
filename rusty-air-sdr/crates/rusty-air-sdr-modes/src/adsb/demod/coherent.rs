// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The slicing tries of one preamble, and the coherent slicer (port of `AdsbDemod::sliceCoherent`,
//! core/src/adsb/adsb_demod.cpp).
//!
//! The pulses of one reply come from one oscillator: in the 120 us of a frame they have the same phase apart from the
//! carrier offset. The offset comes from the lag-1 products of the samples in the pulses that the power slicer found
//! (the guide), then a fine search turns all pulses into line. Each half bit is then the complex sum of its samples, and
//! a phase reference from the pulses around each bit (16 on each side) gives one real number per bit: the difference of
//! the two halves along the reference. Noise out of phase with the signal no longer counts (about 1.5 dB near the
//! threshold). The sequence estimation on the coherent halves is `coherent_isi.rs`, with the separation from a second
//! reply on the air. The subtraction of a decoded reply is `cancel.rs`. The C++ multi-hypothesis try (bits of low
//! confidence for the repair of the tracker) is not ported: the tracker here repairs one bit only.

use super::cancel::Hit;
use super::coherent_isi as isi;
use super::{Demod, RawFrame};
use rusty_air_sdr_adsb::crc;

pub(super) type C64 = num_complex::Complex<f64>;

/// The bits as bytes, first bit in the high bit of byte 0.
fn pack(bits: &[bool; 112]) -> [u8; 14] {
    let mut out = [0u8; 14];
    for (k, &b) in bits.iter().enumerate() {
        if b {
            out[k >> 3] |= 0x80 >> (k & 7);
        }
    }
    out
}

/// The phase reference uses this many pulses on each side of a bit.
const REF_HALF: usize = 16;
/// The fine search of the carrier offset: +-1.2 rad/us in steps of 8 pi / 2048 rad/us (the C++ FFT bins).
const FINE_STEPS: i32 = 98;
const FINE_STEP: f64 = 8.0 * std::f64::consts::PI / 2048.0;

#[derive(Clone, Copy)]
enum Try {
    Power(u64, f32),
    Coherent(u64),
    CoherentIsi(u64),
    Sequence(u64),
    Separate(u64),
}

impl Demod {
    #[inline]
    fn zc(&self, i: u64) -> C64 {
        let v = self
            .z
            .get((i - self.base) as usize)
            .copied()
            .unwrap_or_default();
        C64::new(v.re as f64, v.im as f64)
    }

    /// Coherent slicing of the frame with the preamble at `p`, guided by the bits `guide` of the power slicer.
    /// Returns false when the samples are not there.
    /// `isi`: also the bits of the sequence estimation (`coherent_isi.rs`), or the coherent bits when it cannot be done.
    pub(super) fn slice_coherent(
        &self,
        p: u64,
        guide: &[u8; 14],
        out: &mut [u8; 14],
        isi: Option<(&mut [u8; 14], &mut Option<[u8; 14]>)>,
    ) -> bool {
        if p < self.base || p + 32 + 4 * 112 > self.base + self.z.len() as u64 {
            return false;
        }
        let bit_of = |b: &[u8; 14], k: usize| (b[k >> 3] >> (7 - (k & 7))) & 1 != 0;
        // DF 16 and up are long; the rest of a short frame is noise and is kept out of the estimates
        let nb = if bit_of(guide, 0) { 112 } else { 56 };
        // the two halves of every bit and the four preamble pulses (2 samples of the 4 Msps stream each), with their
        // centre times in microseconds after `p`
        let half = |s: u64| self.zc(s) + self.zc(s + 1);
        let mut a1 = [C64::default(); 112];
        let mut a0 = [C64::default(); 112];
        for k in 0..112 {
            let s = p + 32 + 4 * k as u64;
            a1[k] = half(s);
            a0[k] = half(s + 2);
        }
        let t1 = |k: usize| (32.5 + 4.0 * k as f64) / 4.0;
        let t0 = |k: usize| (34.5 + 4.0 * k as f64) / 4.0;
        let mut pre = [C64::default(); 4];
        let mut pre_t = [0.0; 4];
        for (i, &o) in super::PULSES.iter().enumerate() {
            pre[i] = half(p + o as u64);
            pre_t[i] = (o as f64 + 0.5) / 4.0;
        }
        // coarse carrier offset: lag-1 products in the pulses (radians per 4 Msps sample)
        let mut r = C64::default();
        let mut lag = |s: u64| r += self.zc(s + 1) * self.zc(s).conj();
        for &o in &super::PULSES {
            lag(p + o as u64);
        }
        for k in 0..nb {
            lag(p + 32 + 4 * k as u64 + if bit_of(guide, k) { 0 } else { 2 });
        }
        let om = if r.norm_sqr() > 0.0 {
            r.arg() * 4.0
        } else {
            0.0
        }; // rad/us
        let turn = |v: &mut C64, t: f64, w: f64| *v *= C64::from_polar(1.0, -w * t);
        for i in 0..4 {
            turn(&mut pre[i], pre_t[i], om);
        }
        for k in 0..112 {
            turn(&mut a1[k], t1(k), om);
            turn(&mut a0[k], t0(k), om);
        }
        // fine offset: the turn per microsecond that lines up the pulses of the whole frame, refined on a parabola
        let mut q: Vec<(C64, f64)> = pre.iter().copied().zip(pre_t).collect();
        for k in 0..nb {
            q.push(if bit_of(guide, k) {
                (a1[k], t1(k))
            } else {
                (a0[k], t0(k))
            });
        }
        // every step turns each pulse by the same phasor: one complex product per pulse and step
        let mut v: Vec<C64> = q
            .iter()
            .map(|&(x, t)| x * C64::from_polar(1.0, FINE_STEPS as f64 * FINE_STEP * t))
            .collect();
        let w: Vec<C64> = q
            .iter()
            .map(|&(_, t)| C64::from_polar(1.0, -FINE_STEP * t))
            .collect();
        let mut pw = [0.0f64; 2 * FINE_STEPS as usize + 1];
        for p in pw.iter_mut() {
            *p = v.iter().sum::<C64>().norm_sqr();
            for (a, b) in v.iter_mut().zip(&w) {
                *a *= b;
            }
        }
        let bi = (0..pw.len()).fold(0, |b, i| if pw[i] > pw[b] { i } else { b });
        let mut kf = bi as f64 - FINE_STEPS as f64;
        if bi > 0 && bi + 1 < pw.len() {
            let (y0, y1, y2) = (pw[bi - 1], pw[bi], pw[bi + 1]);
            let den = y0 - 2.0 * y1 + y2;
            if den < 0.0 {
                kf += 0.5 * (y0 - y2) / den;
            }
        }
        let d = kf * FINE_STEP;
        for i in 0..4 {
            turn(&mut pre[i], pre_t[i], d);
        }
        for k in 0..112 {
            turn(&mut a1[k], t1(k), d);
            turn(&mut a0[k], t0(k), d);
        }
        // two passes: the reference from the guide's decisions, then from the coherent ones
        let mut bits = [false; 112];
        for (k, b) in bits.iter_mut().enumerate() {
            *b = bit_of(guide, k);
        }
        let mut pulses = [C64::default(); 4 + 112];
        let mut refs = [C64::default(); 112];
        pulses[..4].copy_from_slice(&pre);
        for _pass in 0..2 {
            for k in 0..112 {
                pulses[4 + k] = if bits[k] { a1[k] } else { a0[k] };
            }
            let (mut win, mut lo, mut hi) = (C64::default(), 0usize, 0usize);
            for k in 0..112 {
                let c: usize = 4 + k;
                let wl = c.saturating_sub(REF_HALF);
                let wh = (c + REF_HALF + 1).min(4 + nb).max(wl);
                while hi < wh {
                    win += pulses[hi];
                    hi += 1;
                }
                while lo < wl {
                    win -= pulses[lo];
                    lo += 1;
                }
                // the bit itself is not part of its own reference
                let rf = if c < hi && c >= lo {
                    win - pulses[c]
                } else {
                    win
                };
                let m = rf.norm();
                refs[k] = if m > 0.0 {
                    rf.conj() / m
                } else {
                    C64::default()
                };
                bits[k] = ((a1[k] - a0[k]) * refs[k]).re > 0.0;
            }
        }
        *out = pack(&bits);
        if let Some((isi, sep)) = isi {
            *isi = *out;
            // the deviation of the noise in a half bit (two samples; the mean magnitude of complex Gaussian noise is
            // sqrt(pi) / 2 of its deviation), with the margin of the C++ code
            let var = 4.0 / std::f64::consts::PI * (self.noise as f64).powi(2);
            let sn = (1.5 * 2.0 * var).sqrt();
            let mut sep_bits = None;
            if let Some(seq) = isi::estimate(
                &a1,
                &a0,
                &pre,
                &mut bits,
                &mut refs,
                nb,
                Some((&mut sep_bits, sn)),
            ) {
                *isi = pack(&seq);
            }
            *sep = sep_bits.map(|b| pack(&b));
        }
        true
    }

    /// Slices at the best phase and its two neighbours; returns the frame that was taken.
    pub(super) fn try_frame(
        &self,
        p: u64,
        pulse: f32,
        sink: &mut dyn FnMut(&RawFrame) -> bool,
    ) -> Option<Hit> {
        // what is left of a frame that was subtracted is not offered again
        let mut sink = |f: &RawFrame, q: u64| !self.is_cut(q, &f.bytes) && sink(f);
        let pm = p.saturating_sub(1).max(self.base);
        // the best phase, the coherent slicer guided by it, the two neighbouring quarter-microsecond phases, then the tie
        // rule (2 x pulse: a and b are sums of two samples), last the sequence slicer
        let mut tries = vec![Try::Power(p, 0.0)];
        if self.coherent {
            tries.extend([Try::Coherent(p), Try::CoherentIsi(p)]);
        }
        tries.extend([
            Try::Power(pm, 0.0),
            Try::Power(p + 1, 0.0),
            Try::Power(p, 0.5 * pulse),
            Try::Power(p, 0.8 * pulse),
            Try::Power(pm, 0.6 * pulse),
            Try::Power(p + 1, 0.6 * pulse),
            Try::Sequence(p),
        ]);
        // the separation slicer only where another reply is likely: every try is a chance for noise
        if self.coherent && self.separate && self.suspect(p, pulse) {
            tries.push(Try::Separate(p));
        }
        let mut repaired: Vec<(RawFrame, u64)> = Vec::new();
        let mut guide = [0u8; 14];
        // the coherent bits and the bits of its sequence estimation
        let (mut coh_bits, mut isi, mut sep) = ([0u8; 14], [0u8; 14], None);
        for t in tries {
            let mut b = [0u8; 14];
            let q = match t {
                Try::Power(q, tie) => {
                    self.slice(q, tie, &mut b);
                    if q == p && tie == 0.0 {
                        guide = b;
                    }
                    q
                }
                Try::Coherent(q) => {
                    (coh_bits, isi) = (guide, guide);
                    if !self.slice_coherent(q, &guide, &mut b, Some((&mut isi, &mut sep))) {
                        isi = guide;
                        continue;
                    }
                    coh_bits = b;
                    if b == guide {
                        continue;
                    }
                    q
                }
                Try::CoherentIsi(q) => {
                    if isi == guide || isi == coh_bits {
                        continue;
                    }
                    b = isi;
                    q
                }
                Try::Separate(q) => match sep {
                    Some(s) if s != coh_bits && s != isi => {
                        b = s;
                        q
                    }
                    _ => continue,
                },
                Try::Sequence(q) => {
                    if !self.viterbi(q, &mut b) {
                        continue;
                    }
                    q
                }
            };
            let df = (b[0] >> 3) as i32;
            let bits = crc::df_length(df);
            if bits == 0 {
                continue;
            }
            let rem = crc::crc24(&b, bits);
            let frame = |bytes: [u8; 14], fixed: u32| RawFrame {
                bytes,
                bits,
                time_s: self.time_of(q),
                fixed,
                level: pulse,
                noise: self.noise,
            };
            match df {
                17 | 18 => {
                    if rem == 0 {
                        if sink(&frame(b, 0), q) {
                            return Some(Hit { bits, bytes: b, q });
                        }
                    } else {
                        let pos = crc::single_bit_position(bits, rem);
                        // never repair the format field itself
                        if pos >= 5 {
                            let mut fixed = b;
                            fixed[(pos >> 3) as usize] ^= 0x80 >> (pos & 7);
                            if crc::crc24(&fixed, bits) == 0 {
                                repaired.push((frame(fixed, 1), q));
                            }
                        }
                    }
                }
                // DF11: only the acquisition squitter / replies with interrogator code 0 can be checked
                11 => {
                    if rem == 0 && sink(&frame(b, 0), q) {
                        return Some(Hit { bits, bytes: b, q });
                    }
                }
                // address / parity formats: the remainder is the address; the sink knows whether it is an aircraft heard
                0 | 4 | 5 | 16 | 20 | 21 if sink(&frame(b, 0), q) => {
                    return Some(Hit { bits, bytes: b, q });
                }
                _ => {}
            }
        }
        // a single-bit repair only when no phase gave a clean frame
        repaired
            .into_iter()
            .find(|(f, q)| sink(f, *q))
            .map(|(f, q)| Hit {
                bits: f.bits,
                bytes: f.bytes,
                q,
            })
    }
}
