// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The physical layer blocks: the biquad, the discriminator, the UART and the HDLC deframer.

use super::*;

/// Second-order low pass (RBJ cookbook), double precision, real signals.
#[derive(Clone, Copy, Default)]
pub(super) struct Biquad {
    pub(super) b0: f64,
    pub(super) b1: f64,
    pub(super) b2: f64,
    pub(super) a1: f64,
    pub(super) a2: f64,
    pub(super) z1: f64,
    pub(super) z2: f64,
}

impl Biquad {
    pub(super) fn lowpass(fc: f64, fs: f64, q: f64) -> Self {
        let w = 2.0 * PI * fc / fs;
        let (al, c) = (w.sin() / (2.0 * q), w.cos());
        let a0 = 1.0 + al;
        Biquad {
            b0: (1.0 - c) / 2.0 / a0,
            b1: (1.0 - c) / a0,
            b2: (1.0 - c) / 2.0 / a0,
            a1: -2.0 * c / a0,
            a2: (1.0 - al) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }
    pub(super) fn clear(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }
    pub(super) fn run(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

/// Channel filter (two cascaded sections) and FM discriminator; the output is the instantaneous frequency in Hz.
#[derive(Clone, Default)]
pub(super) struct Disc {
    pub(super) r: [Biquad; 2],
    pub(super) i: [Biquad; 2],
    pub(super) prev: C32,
    pub(super) k: f64,
}

impl Disc {
    pub(super) fn new(chan: f64, rate: f64) -> Self {
        let mk = |q| Biquad::lowpass(chan, rate, q);
        Disc {
            r: [mk(0.5412), mk(1.3066)],
            i: [mk(0.5412), mk(1.3066)],
            prev: C32::default(),
            k: rate / (2.0 * PI),
        }
    }
    pub(super) fn reset(&mut self) {
        for b in self.r.iter_mut().chain(self.i.iter_mut()) {
            b.clear();
        }
        self.prev = C32::default();
    }
    pub(super) fn push(&mut self, v: C32) -> f32 {
        let re = self.r[0].run(v.re as f64);
        let re = self.r[1].run(re);
        let im = self.i[0].run(v.im as f64);
        let im = self.i[1].run(im);
        let y = C32::new(re as f32, im as f32);
        let f = ((y * self.prev.conj()).arg() as f64 * self.k) as f32;
        self.prev = y;
        f
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct ByteRec {
    pub(super) b: u8,
    pub(super) err: bool,
    pub(super) locked: bool,
    /// The end of its stop bit.
    pub(super) t: f64,
    /// Idle bits before its start bit.
    pub(super) gap: i32,
    pub(super) locked_syms: u64,
}

#[derive(Clone, Default)]
pub(super) struct Uart {
    /// 0 none, 1 even, 2 odd.
    pub(super) parity: i32,
    pub(super) inv: bool,
    pub(super) state: i32,
    pub(super) nbit: i32,
    pub(super) idle: i32,
    pub(super) ones: i32,
    pub(super) gap: i32,
    pub(super) data: u16,
    pub(super) buf: Vec<ByteRec>,
}

impl Uart {
    pub(super) fn reset(&mut self) {
        self.state = 0;
        self.nbit = 0;
        self.idle = 0;
        self.ones = 0;
        self.data = 0;
        self.buf.clear();
    }
}

#[derive(Clone, Default)]
pub(super) struct Hdlc {
    pub(super) nrzi: bool,
    pub(super) inv: bool,
    pub(super) prev: i32,
    pub(super) ones: i32,
    pub(super) nb: i32,
    pub(super) sr: u8,
    pub(super) cur: u8,
    pub(super) inside: bool,
    pub(super) fr: Vec<u8>,
}

impl Hdlc {
    pub(super) fn reset(&mut self) {
        self.prev = 0;
        self.ones = 0;
        self.nb = 0;
        self.sr = 0;
        self.cur = 0;
        self.inside = false;
        self.fr.clear();
    }
}
