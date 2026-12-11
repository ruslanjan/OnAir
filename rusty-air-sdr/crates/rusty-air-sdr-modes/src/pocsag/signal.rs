// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! POCSAG test signal (after core/src/pager/pager_gen.cpp and pocsagBits in pager_proto.cpp): transmissions
//! at 512, 1200 and 2400 baud in turn, each with numeric, alphanumeric and tone pages, 2FSK with 4.5 kHz
//! deviation (a 1 is the lower frequency), with a pause between transmissions.

use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_pager::bch::encode_word;
use rusty_air_sdr_pager::pocsag::IDLE;
use rusty_air_sdr_pager::text::NUM_POCSAG;

/// Frame synchronisation code word.
pub const SYNC: u32 = 0x7CD2_15D8;
/// Preamble length in bits.
const PREAMBLE_BITS: usize = 576;
/// Full deviation, Hz.
pub const DEVIATION_HZ: f64 = 4500.0;
/// The frequency changes over this fraction of a symbol either side of a boundary.
const EDGE: f64 = 0.3;
const RATE: f64 = 48_000.0;

/// Kind of page.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PageKind {
    Numeric,
    Alpha,
    Tone,
}

/// One page.
#[derive(Debug, Clone)]
pub struct Page {
    pub ric: u32,
    pub func: u32,
    pub kind: PageKind,
    pub text: String,
}

pub fn page(ric: u32, func: u32, kind: PageKind, text: &str) -> Page {
    Page {
        ric,
        func,
        kind,
        text: text.to_string(),
    }
}

/// The bits of one transmission: preamble, then batches of a sync word and 16 code words (ITU-R M.584-2).
pub fn pocsag_bits(pages: &[Page]) -> Vec<u8> {
    let mut batches: Vec<[u32; 16]> = vec![[IDLE; 16]];
    let mut p = 0usize;
    let place = |batches: &mut Vec<[u32; 16]>, p: &mut usize, w: u32| {
        if *p == 16 {
            batches.push([IDLE; 16]);
            *p = 0;
        }
        if let Some(b) = batches.last_mut() {
            b[*p] = w;
        }
        *p += 1;
    };
    for pg in pages {
        // an address goes in the frame of its three low bits
        let slot = 2 * (pg.ric & 7) as usize;
        if p > slot {
            batches.push([IDLE; 16]);
        }
        p = slot;
        place(
            &mut batches,
            &mut p,
            encode_word((((pg.ric >> 3) & 0x3FFFF) << 2) | (pg.func & 3)),
        );
        let mut bits: Vec<u8> = Vec::new();
        match pg.kind {
            PageKind::Numeric => {
                for ch in pg.text.bytes() {
                    let d = NUM_POCSAG.iter().position(|&c| c == ch).unwrap_or(12);
                    bits.extend((0..4).map(|k| ((d >> k) & 1) as u8));
                }
                while bits.is_empty() || !bits.len().is_multiple_of(20) {
                    bits.extend((0..4).map(|k| ((12 >> k) & 1) as u8));
                }
            }
            PageKind::Alpha => {
                for ch in pg.text.bytes().chain(std::iter::once(4u8)) {
                    bits.extend((0..7).map(|k| (ch >> k) & 1));
                }
                while !bits.len().is_multiple_of(20) {
                    bits.push(0);
                }
            }
            PageKind::Tone => {}
        }
        for chunk in bits.chunks(20) {
            let mut d = 1u32 << 20;
            for (k, &b) in chunk.iter().enumerate() {
                d |= (b as u32) << (19 - k);
            }
            place(&mut batches, &mut p, encode_word(d));
        }
    }
    let mut out: Vec<u8> = (0..PREAMBLE_BITS).map(|i| ((i & 1) ^ 1) as u8).collect();
    let mut put32 = |w: u32| out.extend((0..32).rev().map(|i| ((w >> i) & 1) as u8));
    for b in &batches {
        put32(SYNC);
        for &w in b {
            put32(w);
        }
    }
    out
}

/// The transmissions of one cycle of the test signal (the content changes from cycle to cycle).
pub fn cycle(n: u64) -> Vec<(u32, Vec<Page>)> {
    use PageKind::*;
    let v = (n % 3) as usize;
    let num512 = ["555-0123", "0612 345 678", "112"][v];
    let alpha512 = [
        "HELLO WORLD",
        "Meeting moved to 14:30, room 2.04",
        "Server rack 3 temperature high",
    ][v];
    let alpha1200 = [
        "CALL OFFICE ASAP RE: ORDER 4471",
        "Patient in bed 12 needs review",
        "Your car is ready for pickup",
    ][v];
    let num2400 = ["2400-9876", "[0800] 123-456", "99"][v];
    let alpha2400 = [
        "FIRE ALARM ZONE 4 BUILDING B - RESPOND",
        "Ambulance 7 to Main St 221",
        "Test page from RustyAirSDR",
    ][v];
    vec![
        (
            512,
            vec![
                page(1234561, 0, Numeric, num512),
                page(1234563, 3, Alpha, alpha512),
            ],
        ),
        (
            1200,
            vec![
                page(1234561, 0, Numeric, "12345 U 678"),
                page(1234562, 2, Tone, ""),
                page(1234567, 3, Alpha, alpha1200),
            ],
        ),
        (
            2400,
            vec![
                page(2045810, 0, Numeric, num2400),
                page(2045813, 3, Alpha, alpha2400),
            ],
        ),
    ]
}

/// Small deterministic PRNG (xorshift64*).
#[derive(Debug, Clone)]
pub struct Rng(u64);
impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    pub fn uni(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// Options of the generator (the tests use them).
#[derive(Debug, Clone)]
pub struct GenOptions {
    pub seed: u64,
    pub sro_ppm: f64,
    pub freq_hz: f64,
    pub amp: f32,
    /// Seconds of silence before the first transmission.
    pub start_s: f64,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            seed: 1,
            sro_ppm: 0.0,
            freq_hz: 0.0,
            amp: 0.5,
            start_s: 0.2,
        }
    }
}

struct Tx {
    baud: f64,
    sym: Vec<f32>,
    /// Start, in seconds of transmitter time.
    start: f64,
}

pub struct PocsagGen {
    opt: GenOptions,
    rng: Rng,
    queue: Vec<(u32, Vec<Page>)>,
    cycle: u64,
    tx: Option<Tx>,
    next_start: f64,
    n: u64,
    phase: f64,
    /// Every page sent with its baud rate and start time (tests).
    pub sent: Vec<(f64, u32, Page)>,
}

impl PocsagGen {
    pub fn new(opt: GenOptions) -> Self {
        let next_start = opt.start_s;
        PocsagGen {
            rng: Rng::new(opt.seed),
            opt,
            queue: Vec::new(),
            cycle: 0,
            tx: None,
            next_start,
            n: 0,
            phase: 0.0,
            sent: Vec::new(),
        }
    }

    fn start_next(&mut self) {
        if self.queue.is_empty() {
            self.queue = cycle(self.cycle);
            self.queue.reverse();
            self.cycle += 1;
        }
        let Some((baud, pages)) = self.queue.pop() else {
            return;
        };
        let sym = pocsag_bits(&pages)
            .into_iter()
            .map(|b| if b != 0 { -1.0 } else { 1.0 })
            .collect();
        for p in pages {
            self.sent.push((self.next_start, baud, p));
        }
        self.tx = Some(Tx {
            baud: baud as f64,
            sym,
            start: self.next_start,
        });
    }

    /// Frequency (in units of the deviation) and envelope at time `t`.
    fn shape(tx: &Tx, t: f64) -> Option<(f64, f64)> {
        let x = (t - tx.start) * tx.baud;
        let len = tx.sym.len();
        if x < 0.0 || x >= len as f64 {
            return None;
        }
        let i = x.floor() as usize;
        let u = x - i as f64;
        let s = |k: isize| tx.sym[k.clamp(0, len as isize - 1) as usize] as f64;
        let blend = |a: f64, b: f64, off: f64| {
            let w = 0.5 - 0.5 * (std::f64::consts::PI * (off + EDGE) / (2.0 * EDGE)).cos();
            a * (1.0 - w) + b * w
        };
        let f = if u < EDGE {
            blend(s(i as isize - 1), s(i as isize), u)
        } else if u > 1.0 - EDGE {
            blend(s(i as isize), s(i as isize + 1), u - 1.0)
        } else {
            s(i as isize)
        };
        // 2 ms ramps at the ends of the transmission
        let dur = len as f64 / tx.baud;
        let tt = t - tx.start;
        let env = (tt / 0.002).min((dur - tt) / 0.002).clamp(0.0, 1.0);
        Some((f, env))
    }
}

impl Generator for PocsagGen {
    fn mode(&self) -> ModeId {
        crate::pocsag::ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let fs = RATE * (1.0 + self.opt.sro_ppm * 1e-6);
        for v in out.iter_mut() {
            let t = self.n as f64 / fs;
            self.n += 1;
            if self.tx.is_none() && t >= self.next_start {
                self.start_next();
            }
            let mut value = Complex32::default();
            let mut ended = false;
            if let Some(tx) = &self.tx {
                match Self::shape(tx, t) {
                    Some((f, env)) => {
                        self.phase +=
                            std::f64::consts::TAU * (f * DEVIATION_HZ + self.opt.freq_hz) / fs;
                        self.phase %= std::f64::consts::TAU;
                        let a = self.opt.amp as f64 * env;
                        value = Complex32::new(
                            (a * self.phase.cos()) as f32,
                            (a * self.phase.sin()) as f32,
                        );
                    }
                    None => ended = t >= tx.start,
                }
            }
            if ended {
                let end = self
                    .tx
                    .as_ref()
                    .map_or(t, |tx| tx.start + tx.sym.len() as f64 / tx.baud);
                self.tx = None;
                self.next_start = end + 0.5 + 0.5 * self.rng.uni();
            }
            *v = value;
        }
    }
}
