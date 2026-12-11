// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! RTTY: ITA2 (Baudot) FSK, 1 start, 5 data (LSB first), 1.5 stop bits; 45.45 / 50 / 75 / 100 baud, shifts 170 / 200 / 425 /
//! 450 / 850 / 85 Hz. Port of core/src/hfdig/hfdig_rtty.cpp: spectrum of the audio, pair search at the chosen shift, one bit of
//! integration at each tone, ATC decision, start edge, bit sampling, stop bit check. The decoder finds the pair of tones itself
//! (300 .. 3300 Hz).

use crate::common::{AUDIO_RATE, AudioSource, FftC, UsbFront, UsbTx, keep_tail};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TextOut,
};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("rtty");
const FS: f64 = AUDIO_RATE;
const NFFT: usize = 2048;
const HOP: usize = 1024;
const BIN_HZ: f64 = FS / NFFT as f64;
const BIN_LO: usize = 77;
const BIN_HI: usize = 844;
const LOCK_RATIO: f64 = 251.0;
const LOCK_RATIO_WEAK: f64 = 40.0;
const UNLOCK_RATIO: f64 = 30.0;
const HYST: f64 = 0.05;
const ATC_RATIO: f64 = 3.0;
const LOCK_FRAMES: i32 = 5;
const UNLOCK_FRAMES: i32 = 12;
const RELINK_FRAMES: i32 = 4;

pub const BAUDS: [f64; 4] = [45.45, 50.0, 75.0, 100.0];
pub const SHIFTS: [f64; 6] = [170.0, 200.0, 425.0, 450.0, 850.0, 85.0];
const BAUD_NAMES: [&str; 4] = ["45.45", "50", "75", "100"];
const SHIFT_NAMES: [&str; 6] = ["170", "200", "425", "450", "850", "85"];

const LETTERS: [u8; 32] = [
    0, b'E', b'\n', b'A', b' ', b'S', b'I', b'U', b'\r', b'D', b'R', b'J', b'N', b'F', b'C', b'K',
    b'T', b'Z', b'L', b'W', b'H', b'Y', b'P', b'Q', b'O', b'B', b'G', 0, b'M', b'X', b'V', 0,
];
const FIGURES: [u8; 32] = [
    0, b'3', b'\n', b'-', b' ', b'\'', b'8', b'7', b'\r', b'$', b'4', 0, b',', b'!', b':', b'(',
    b'5', b'"', b')', b'2', b'#', b'6', b'0', b'1', b'9', b'?', b'&', 0, b'.', b'/', b';', 0,
];
const FIGS: usize = 27;
const LTRS: usize = 31;
/// What the test transmission sends in one loop.
pub const TEST_TEXT: &str = "RYRYRY CQ CQ DE ONAIR TEST 0123456789 1/2 -.:? THE QUICK BROWN FOX\n";

/// The RTTY decoder on 8 kHz audio.
pub struct RttyDecoder {
    pub baud_idx: usize,
    pub shift_idx: usize,
    pub reverse: bool,
    pub unshift: bool,
    baud: f64,
    shift: f64,
    pos: u64,
    last_char_at: u64,
    win: Vec<f32>,
    ring: Vec<f32>,
    ring_pos: usize,
    since_frame: usize,
    pw: Vec<f32>,
    scratch: Vec<f32>,
    fft: FftC,
    fbuf: Vec<Complex32>,
    frames: u32,
    pub locked: bool,
    lo_hz: f64,
    hi_hz: f64,
    weak_frames: i32,
    relink_frames: i32,
    relink_lo: f64,
    cand_lo: f64,
    cand_frames: i32,
    ratio: f64,
    len: usize,
    bit_samples: f64,
    bmi: Vec<f64>,
    bmq: Vec<f64>,
    bsi: Vec<f64>,
    bsq: Vec<f64>,
    smi: f64,
    smq: f64,
    ssi: f64,
    ssq: f64,
    bidx: usize,
    ph_m: (f64, f64),
    ph_s: (f64, f64),
    st_m: (f64, f64),
    st_s: (f64, f64),
    renorm: u32,
    max_m: f64,
    max_s: f64,
    mark: bool,
    fsm: u8,
    cnt: f64,
    bit: u32,
    code: usize,
    soft: f64,
    figs: bool,
    eye: f32,
    /// New text since the caller last took it.
    pub out: String,
    pub chars: u64,
    pub framing_errors: u64,
    pub mark_hz: f64,
    pub space_hz: f64,
}

impl Default for RttyDecoder {
    fn default() -> Self {
        Self::new()
    }
}

fn cmul(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}

mod decoder;
mod receiver;

pub use decoder::*;
pub use receiver::*;

#[cfg(test)]
mod tests;
