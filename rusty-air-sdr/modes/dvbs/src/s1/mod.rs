// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-S (EN 300 421): energy dispersal, Reed-Solomon (204,188), Forney interleaver (I = 12, M = 17), the punctured
//! K = 7 convolutional code and QPSK. Port of `TxS1` (`core/src/dvbs/dvbs_tx.cpp`) and `dvbs_s1.cpp`.

pub mod rx;
pub use rusty_air_sdr_fec::viterbi_k7 as viterbi;

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_fec::rs::RsCode;
use std::f32::consts::FRAC_1_SQRT_2;
use std::sync::OnceLock;

/// Code rate names, index 0..=4.
pub const RATE_NAMES: [&str; 5] = ["1/2", "2/3", "3/4", "5/6", "7/8"];
/// Rate values.
pub const RATE_VALUES: [f64; 5] = [0.5, 2.0 / 3.0, 0.75, 5.0 / 6.0, 7.0 / 8.0];

/// Puncturing patterns (bit 0: X sent, bit 1: Y sent), steps per period, serial bits per period.
pub(crate) const PUNCT: [[u8; 7]; 5] = [
    [3, 0, 0, 0, 0, 0, 0],
    [3, 2, 0, 0, 0, 0, 0],
    [3, 2, 1, 0, 0, 0, 0],
    [3, 2, 1, 2, 1, 0, 0],
    [3, 2, 2, 2, 1, 2, 1],
];
pub(crate) const STEPS: [usize; 5] = [1, 2, 3, 5, 7];
pub(crate) const BITS: [usize; 5] = [2, 3, 4, 6, 8];
/// Symbols until the pattern lines up with the I/Q pairs again: lcm(bits, 2) / 2.
pub(crate) const SYM_PER: [usize; 5] = [1, 3, 2, 3, 4];

/// Reed-Solomon (204,188,t=8).
pub static RS: RsCode<16> = RsCode::new();

/// The energy dispersal sequence, 8 packets x 188 bytes (byte 0 of each unused).
pub fn dispersal() -> &'static [[u8; 188]; 8] {
    static D: OnceLock<[[u8; 188]; 8]> = OnceLock::new();
    D.get_or_init(|| {
        let mut reg: u32 = 0xA9;
        let mut clock8 = || {
            let mut res = 0u8;
            for _ in 0..8 {
                let fb = ((reg >> 13) ^ (reg >> 14)) & 1;
                reg = ((reg << 1) | fb) & 0x7FFF;
                res = (res << 1) | fb as u8;
            }
            res
        };
        let mut b = [[0u8; 188]; 8];
        for g in b.iter_mut() {
            for v in g.iter_mut().skip(1) {
                *v = clock8();
            }
            clock8();
        }
        b
    })
}

/// Forney convolutional interleaver, I = 12, M = 17 (the de-interleaver with `inverse`).
#[derive(Clone)]
pub struct ConvInterleaver {
    fifo: Vec<Vec<u8>>,
    pos: Vec<usize>,
    branch: usize,
}

impl ConvInterleaver {
    pub fn new(inverse: bool) -> Self {
        let fifo = (0..12)
            .map(|j| vec![0u8; 17 * if inverse { 11 - j } else { j }])
            .collect();
        ConvInterleaver {
            fifo,
            pos: vec![0; 12],
            branch: 0,
        }
    }

    #[inline]
    pub fn push(&mut self, b: u8) -> u8 {
        let j = self.branch;
        self.branch = if j == 11 { 0 } else { j + 1 };
        let f = &mut self.fifo[j];
        if f.is_empty() {
            return b;
        }
        let p = self.pos[j];
        let out = f[p];
        f[p] = b;
        self.pos[j] = if p + 1 == f.len() { 0 } else { p + 1 };
        out
    }

    pub fn process(&mut self, data: &mut [u8]) {
        for b in data.iter_mut() {
            *b = self.push(*b);
        }
    }
}

/// A source of 188-byte transport stream packets.
pub type PacketSource = Box<dyn FnMut() -> [u8; 188] + Send>;

/// The DVB-S transmitter: packets in, QPSK symbols out (unit energy).
pub struct S1Tx {
    rate: usize,
    ts: Option<PacketSource>,
    il: ConvInterleaver,
    reg: u32,
    step: usize,
    syms: Vec<Complex32>,
    pos: usize,
    spare: Option<u8>,
    /// Packets taken from the source.
    pub packets: u64,
}

impl S1Tx {
    /// `rate`: 0..=4 = 1/2 2/3 3/4 5/6 7/8. Without `ts`, null packets.
    pub fn new(rate: usize, ts: Option<PacketSource>) -> Self {
        S1Tx {
            rate: rate.min(4),
            ts,
            il: ConvInterleaver::new(false),
            reg: 0,
            step: 0,
            syms: Vec::new(),
            pos: 0,
            spare: None,
            packets: 0,
        }
    }

    /// Transport stream bit rate at a symbol rate.
    pub fn net_bitrate(rate: usize, symbol_rate: f64) -> f64 {
        symbol_rate * 2.0 * RATE_VALUES[rate.min(4)] * 188.0 / 204.0
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            while self.pos >= self.syms.len() {
                self.refill();
            }
            *o = self.syms[self.pos];
            self.pos += 1;
        }
    }

    // one group of eight packets: energy dispersal, RS, interleaver, inner code, QPSK
    fn refill(&mut self) {
        let ks = dispersal();
        let mut il = Vec::with_capacity(8 * 204);
        for p in 0..8 {
            let mut pk = match &mut self.ts {
                Some(f) => f(),
                None => {
                    let mut n = [0xFFu8; 188];
                    n[1] = 0x1F;
                    n[3] = 0x10;
                    n
                }
            };
            self.packets += 1;
            pk[0] = if p == 0 { 0xB8 } else { 0x47 };
            for j in 1..188 {
                pk[j] ^= ks[p][j];
            }
            let mut cw = [0u8; 204];
            RS.encode(&pk, &mut cw);
            il.extend_from_slice(&cw);
        }
        self.il.process(&mut il);
        let k = STEPS[self.rate];
        let mut coded: Vec<u8> = Vec::with_capacity(il.len() * 16 + 1);
        if let Some(s) = self.spare.take() {
            coded.push(s);
        }
        for &byte in &il {
            for b in 0..8 {
                let bit = (byte >> (7 - b)) & 1;
                self.reg |= (bit as u32) << 7;
                self.reg >>= 1;
                let x = ((self.reg & 0x79).count_ones() & 1) as u8;
                let y = ((self.reg & 0x5B).count_ones() & 1) as u8;
                let pat = PUNCT[self.rate][self.step];
                self.step = (self.step + 1) % k;
                if pat & 1 != 0 {
                    coded.push(x);
                }
                if pat & 2 != 0 {
                    coded.push(y);
                }
            }
        }
        if coded.len() & 1 == 1 {
            self.spare = coded.pop();
        }
        self.syms.clear();
        self.pos = 0;
        for p in coded.chunks_exact(2) {
            self.syms.push(Complex32::new(
                (1.0 - 2.0 * p[0] as f32) * FRAC_1_SQRT_2,
                (1.0 - 2.0 * p[1] as f32) * FRAC_1_SQRT_2,
            ));
        }
    }
}
