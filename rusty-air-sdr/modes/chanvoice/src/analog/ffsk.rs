// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The two 1200 bit/s FFSK data bursts sent on analog FM voice channels: Motorola MDC-1200 and Kenwood FleetSync (ports of
//! `chv_mdc.cpp` and `chv_fsync.cpp`).
//!
//! MDC-1200: tones 1200 and 1800 Hz (a bit that differs from the one before is sent as 1800 Hz, a repeated one as 1200 Hz),
//! 7 bytes of 0x55 and the sync 07 09 2A 44 6F, then 14 bytes: op, argument, unit ID (two bytes), CRC-16 (low byte first), a
//! zero byte and seven bytes of rate 1/2 convolutional parity, the 112 bits interleaved over 7 rows of 16. A "double" packet
//! (ops 0x35 and 0x55) is followed by a second block with four more data bytes. Written from the format as described by the
//! public decoder of Matthew Kaufman (no code of it is used; the C++ notes the same).
//!
//! FleetSync: mark = 1 = 1200 Hz, space = 0 = 1800 Hz, an alternating preamble, the sync 0xA23E, 4 lead-in bits, then two
//! 32-bit words whose low 16 bits of the second are a block check. FleetSync II repeats the data as four 64-bit blocks of
//! four 15-bit single-error-correcting code words. Fleet = word 1 byte 2 + 99, unit = (word 1 byte 3 << 4) + high nibble of
//! word 2 + 999. The format description is from GopherTrunk by Matt Cheramie (Apache-2.0); no code is copied.

use std::f64::consts::PI;

const RATE: f64 = 48_000.0;
const PHASES: usize = 8;

/// A tone-energy bit slicer shared by both decoders: for each of 8 sampling phases, the energy of the last bit time at
/// 1200 and 1800 Hz.
struct Slicer {
    spb: f64,
    len: usize,
    ring: Vec<f32>,
    wr: usize,
    n: u64,
    c12: Vec<f32>,
    s12: Vec<f32>,
    c18: Vec<f32>,
    s18: Vec<f32>,
    next: [f64; PHASES],
}

impl Slicer {
    fn new() -> Slicer {
        let spb = RATE / 1200.0;
        let len = spb.round() as usize;
        let tab = |f: f64, sin: bool| -> Vec<f32> {
            (0..len)
                .map(|i| {
                    let w = 2.0 * PI * f * i as f64 / RATE;
                    (if sin { w.sin() } else { w.cos() }) as f32
                })
                .collect()
        };
        let mut s = Slicer {
            spb,
            len,
            ring: vec![0.0; len],
            wr: 0,
            n: 0,
            c12: tab(1200.0, false),
            s12: tab(1200.0, true),
            c18: tab(1800.0, false),
            s18: tab(1800.0, true),
            next: [0.0; PHASES],
        };
        s.reset();
        s
    }
    fn reset(&mut self) {
        self.ring.iter_mut().for_each(|v| *v = 0.0);
        self.wr = 0;
        self.n = 0;
        for p in 0..PHASES {
            self.next[p] = self.spb * (p + 1) as f64 / PHASES as f64 + self.spb;
        }
    }
    /// Push a sample; calls `f(phase, high_tone_wins)` for each phase whose bit ends here.
    fn push(&mut self, x: f32, mut f: impl FnMut(usize, bool, u64)) {
        self.ring[self.wr] = if x.is_finite() {
            x.clamp(-4.0, 4.0)
        } else {
            0.0
        };
        self.wr = (self.wr + 1) % self.len;
        self.n += 1;
        let now = self.n as f64;
        let mut energies: Option<bool> = None;
        for p in 0..PHASES {
            if now < self.next[p] {
                continue;
            }
            self.next[p] += self.spb;
            let hi = *energies.get_or_insert_with(|| {
                let (mut a, mut b, mut c, mut d) = (0f32, 0f32, 0f32, 0f32);
                let mut pos = self.wr;
                for k in 0..self.len {
                    let v = self.ring[pos];
                    a += v * self.c12[k];
                    b += v * self.s12[k];
                    c += v * self.c18[k];
                    d += v * self.s18[k];
                    pos += 1;
                    if pos == self.len {
                        pos = 0;
                    }
                }
                c * c + d * d > a * a + b * b
            });
            f(p, hi, self.n);
        }
    }
}

fn tones(bits_hz: impl Iterator<Item = f64>, amp: f32) -> Vec<f32> {
    let spb = RATE / 1200.0;
    let mut out = Vec::new();
    let (mut ph, mut t) = (0f64, 0f64);
    for (i, f) in bits_hz.enumerate() {
        let end = ((i + 1) as f64 * spb).round();
        while t.round() < end {
            out.push(amp * ph.sin() as f32);
            ph += 2.0 * PI * f / RATE;
            t += 1.0;
        }
    }
    out
}

// ------------------------------------------------------------------------------------------------ MDC-1200

mod mdc;
pub use mdc::*;

mod fsync;
pub use fsync::*;

#[cfg(test)]
mod tests;
