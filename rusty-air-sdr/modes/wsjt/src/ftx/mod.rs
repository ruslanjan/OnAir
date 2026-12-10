// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! FT8 / FT4 / FT2 / WSPR slot decoder. Port of `SlotDecoder` of core/src/hfdig/hfdig_ftx.cpp.
//!
//! Pipeline of one slot: the 12 kHz audio resampled to a rate where a symbol is a power of two samples (FT8 6400 Hz,
//! FT4 / FT2 10667 Hz, WSPR 12000 Hz) -> a spectrogram (one symbol per frame, frames every quarter symbol, bins of half the
//! tone spacing) -> the sync score of every time / frequency (Costas arrays, WSPR's sync vector) -> the best candidates ->
//! each cut out of one large FFT of the slot into a narrow complex baseband -> a fine fit of time and frequency on the sync
//! symbols -> per-symbol tone amplitudes -> soft bits -> LDPC / CRC (FT) or Fano (WSPR) -> the message; each decoded signal is
//! rebuilt and subtracted, and the search runs again. FT8 / FT4 / FT2 then run a deep stage on what is left: coherent
//! two- to four-symbol metrics, ordered-statistics decoding and the a-priori "CQ" hypothesis.

use crate::common::{DecState, FtxDecode, Slot};
use crate::dsp::{self, log_i0};
use crate::ldpc::{self, N as LN};
use crate::msg77::{pack77, unpack77};
use crate::tables::{FT4_COSTAS, FT4_GRAY, FT4_RVEC, FT8_COSTAS, FT8_GRAY, WSPR_SYNC};
use crate::wave::{Mode, Wave, spec};
use crate::wsprmsg;
use num_complex::Complex64 as Cd;
use rusty_air_sdr_core::Complex32;
use std::collections::HashSet;
use std::f64::consts::PI;

const SYNC_MIN: f32 = 1.45;
const WSPR_FANO_LIMIT: u64 = 20_000 * 81;
const NUDGES: usize = 5;
const NUDGE_STEP: f64 = 1.0 / 48.0;
const OSD_PAIRS: usize = 40;
const OSD_MIN_SCORE: f32 = 2.5;

struct Layout {
    nsps: usize,
    ndown: usize,
    nt: usize,
    nsym: usize,
    bits: usize,
    rate: f64,
    sp: f64,
    /// (transmission symbol, tone)
    sync: Vec<(usize, usize)>,
    /// Transmission symbols carrying data, in order.
    data: Vec<usize>,
    /// Transmission symbol of tone index 0.
    tone_off: usize,
    max_cand: usize,
    passes: usize,
}

fn layout(mode: Mode) -> Layout {
    let s = spec(mode);
    let mut l = Layout {
        nsps: 0,
        ndown: 0,
        nt: s.tones,
        nsym: s.nn,
        bits: 0,
        rate: 0.0,
        sp: s.spacing,
        sync: Vec::new(),
        data: Vec::new(),
        tone_off: 0,
        max_cand: 100,
        passes: 2,
    };
    match mode {
        Mode::Ft8 => {
            l.rate = 6400.0;
            l.nsps = 1024;
            l.ndown = 32;
            l.bits = 3;
            l.max_cand = 150;
            l.passes = 3;
            for g in [0, 36, 72] {
                for k in 0..7 {
                    l.sync.push((g + k, FT8_COSTAS[k] as usize));
                }
            }
            l.data.extend(7..36);
            l.data.extend(43..72);
        }
        Mode::Ft4 | Mode::Ft2 => {
            l.rate = 12000.0 * 8.0 / 9.0;
            let ft4 = mode == Mode::Ft4;
            l.nsps = if ft4 { 512 } else { 256 };
            l.ndown = if ft4 { 32 } else { 16 };
            l.bits = 2;
            l.tone_off = 1;
            l.max_cand = if ft4 { 100 } else { 60 };
            for (a, g) in [0, 33, 66, 99].into_iter().enumerate() {
                for k in 0..4 {
                    l.sync.push((g + k + 1, FT4_COSTAS[a * 4 + k] as usize));
                }
            }
            l.data.extend((4..33).map(|k| k + 1));
            l.data.extend((37..66).map(|k| k + 1));
            l.data.extend((70..99).map(|k| k + 1));
        }
        _ => {
            l.rate = 12000.0;
            l.nsps = 8192;
            l.ndown = 256;
            l.bits = 1;
            l.max_cand = 40;
            for k in 0..162 {
                l.sync.push((k, WSPR_SYNC[k] as usize));
                l.data.push(k);
            }
        }
    }
    l
}

#[derive(Clone, Copy)]
struct Cand {
    frame: usize,
    bin: i64,
    score: f32,
}

#[derive(Default)]
struct Fit {
    y: Vec<Complex32>,
    kc: i64,
    best_t: i64,
    base: f64,
    dfr: f64,
    tfrac: f64,
}

struct Found {
    d: FtxDecode,
    tones: Vec<u8>,
    f0: f64,
    start: f64,
    raw: [u8; 7],
}

struct Dec<'a> {
    s: &'a Slot,
    st: &'a mut DecState,
    l: Layout,
    x: Vec<f32>,
    x0: f64,
    big: Vec<Complex32>,
    n_big: usize,
    df: f64,
    bin_hz: f64,
    b_lo: i64,
    nb: usize,
    nf: usize,
    p: Vec<f32>,
    a: [Vec<f32>; 2],
    zc: Vec<Cd>,
    fit: Fit,
    deep: bool,
    nudge: f64,
}

/// Decodes one slot of FT8, FT4, FT2 or WSPR.
pub fn decode(s: &Slot, st: &mut DecState) -> Vec<FtxDecode> {
    let l = layout(s.mode);
    let x = dsp::resample(&s.x, crate::common::AUDIO_RATE, l.rate);
    if x.len() < 2 * l.nsps {
        return Vec::new();
    }
    let mut d = Dec {
        s,
        st,
        l,
        x,
        x0: s.x0,
        big: Vec::new(),
        n_big: 0,
        df: 0.0,
        bin_hz: 0.0,
        b_lo: 0,
        nb: 0,
        nf: 0,
        p: Vec::new(),
        a: [Vec::new(), Vec::new()],
        zc: Vec::new(),
        fit: Fit::default(),
        deep: false,
        nudge: 0.0,
    };
    d.run()
}

mod dec;
mod dec_try_candidate;

pub use dec_try_candidate::*;
