// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Link 11 CLEW (the conventional parallel-tone waveform): message detector and frame-structure reader, and a test
//! generator (port of core/src/hfutil/hfu_link11.cpp).
//!
//! The normative document (MIL-STD-188-203-1A) is not public, so this follows the published summaries (Wavecom's
//! Link 11 notes, sigidwiki): a 605 Hz Doppler tone that is never modulated, 14 data tones from 935 Hz spaced 110 Hz
//! and a data / sync tone at 2915 Hz (15 data tones, 2 bits each by differential QPSK), fast frames of 13.33 ms and
//! slow frames of 22 ms, a preamble of the Doppler and sync tones alone, then a phase reference frame and the data
//! frames. What is read: the start and end of each message, its frame rate, the Doppler offset, the number of frames,
//! and each frame's 15 phase changes as raw quarter turns (0..3). The bit mapping, the error code and the addresses
//! are not public: no bits, words or addresses are shown. SLEW is not covered. Input: complex baseband at 24 kHz,
//! the dial at 0 Hz, the tones at positive frequencies. A receiver tuned elsewhere (to the middle of the signal, as
//! one does on a waterfall) is followed: the preamble's two tones are searched 3.5 kHz either side.

use num_complex::Complex64 as Cd;
use rusty_air_sdr_core::{
    Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_mode_hfutil::common::{LoopGen, LoopOpt, RATE24, level_db, push_text};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("link_11_clew");
pub const DOPPLER: f64 = 605.0;
pub const SYNC: f64 = 2915.0;

const FS: f64 = RATE24;
const FAST_F: i64 = 320;
const SLOW_F: i64 = 528;
const FAST_W: i64 = 218;
const SLOW_W: i64 = 436;
const HOP: i64 = 40;
const TONES: usize = 15;
/// The noise of the preamble: in the middle between its two tones, where the turn-overs of the sync tone splash least.
const NOISE_HZ: [f64; 4] = [1430.0, 1650.0, 1870.0, 2090.0];
/// The noise of a data frame: where no tone is, on the grid of the tones (odd multiples of 55 Hz). A window of
/// 1/110 s inside one frame holds none of the 16 tones there. (At `NOISE_HZ`, half way between two data tones, it
/// holds a third of each: the C++ measured the tones themselves as the noise.)
const FRAME_NOISE_HZ: [f64; 6] = [715.0, 825.0, 2475.0, 2585.0, 2695.0, 2805.0];
const EVENTS_MAX: usize = 200;
const SEARCH_N: usize = 1024;

/// Data tone k (0..14): 935 + 110 k, the last one the sync tone.
pub fn data_tone(k: usize) -> f64 {
    if k < 14 {
        935.0 + 110.0 * k as f64
    } else {
        SYNC
    }
}

#[derive(Clone, Debug, Default)]
pub struct Link11Msg {
    /// 75 frames/s (13.33 ms) or 45.45 (22 ms).
    pub fast: bool,
    pub doppler_hz: f64,
    pub preamble_frames: i32,
    pub frames: usize,
    pub start_sec: f64,
    pub duration_sec: f64,
    pub snr_db: f64,
    /// Where the phase changes sit (0 or 45 degrees off the axes).
    pub offset_deg: f64,
    /// Per frame and tone: the phase change in quarter turns (0..3), raw.
    pub phases: Vec<[u8; TONES]>,
}

#[derive(Clone, Debug)]
pub struct Link11GenCfg {
    pub fast: bool,
    pub preamble_frames: usize,
    pub offset_deg: f64,
    pub lead_sec: f64,
    pub tail_sec: f64,
}

impl Default for Link11GenCfg {
    fn default() -> Self {
        Link11GenCfg {
            fast: true,
            preamble_frames: 5,
            offset_deg: 45.0,
            lead_sec: 0.1,
            tail_sec: 0.1,
        }
    }
}

/// A message of the given phase changes (each 0..3) at 24 kHz, no noise.
pub fn gen_link11(c: &Link11GenCfg, frames: &[[u8; TONES]]) -> Vec<Complex32> {
    let f = if c.fast { FAST_F } else { SLOW_F } as usize;
    let lead = (c.lead_sec * FS) as usize;
    let tail = (c.tail_sec * FS) as usize;
    let n_pre = c.preamble_frames;
    let n_all = n_pre + 1 + frames.len();
    let mut out = vec![Complex32::default(); lead + n_all * f + tail];
    let mut ph: [f64; TONES] = std::array::from_fn(|k| 0.7 * k as f64);
    let off = c.offset_deg * PI / 180.0;
    for fr in 0..n_all {
        if fr > n_pre {
            for k in 0..TONES {
                ph[k] += off + PI / 2.0 * frames[fr - n_pre - 1][k] as f64;
            }
        }
        for i in 0..f {
            let n = lead + fr * f + i;
            let t = n as f64 / FS;
            let mut v = Cd::from_polar(1.4, 2.0 * PI * DOPPLER * t);
            if fr < n_pre {
                let a = 2.0 * PI * SYNC * t + if fr & 1 == 1 { PI } else { 0.0 };
                v += Cd::from_polar(1.4, a);
            } else {
                for k in 0..TONES {
                    v += Cd::from_polar(1.0, 2.0 * PI * data_tone(k) * t + ph[k]);
                }
            }
            out[n] = Complex32::new(v.re as f32 * 0.1, v.im as f32 * 0.1);
        }
    }
    out
}

/// The message detector and frame reader.
pub struct Link11Rx {
    x: Vec<Complex32>,
    x0: i64,
    nx: i64,
    pos: i64,
    state: u8,
    pre_hops: i32,
    sync_seen: i32,
    dop_sum: f64,
    dop_n: i32,
    dop: f64,
    /// Where the tones were found when they are not at their dial frequencies (Hz), see `search_tune`.
    tune: f64,
    /// The last `tune` that a preamble was received with: a find of the search that leads to nothing is dropped for it.
    tune_ok: f64,
    fft: std::sync::Arc<dyn rustfft::Fft<f64>>,
    last_dop: Cd,
    have_last_dop: bool,
    pre_start: i64,
    fast: bool,
    b0: i64,
    frame: i64,
    prev_x: [Cd; TONES + 1],
    ref_em: f64,
    low_run: i32,
    msg: Link11Msg,
    dph: Vec<[f32; TONES]>,
    sig_acc: f64,
    noise_acc: f64,
    n_msg: u64,
    pub events: Vec<String>,
    pub msgs: Vec<Link11Msg>,
}

impl Default for Link11Rx {
    fn default() -> Self {
        Self::new()
    }
}

mod gen_impl;
mod rx;
mod search;

pub use gen_impl::*;
pub use rx::*;

#[cfg(test)]
mod tests;
