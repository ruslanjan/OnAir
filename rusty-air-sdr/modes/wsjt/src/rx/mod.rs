// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The receiver of every mode of the crate: complex baseband at 12 kHz -> USB audio -> slots of the UTC grid -> the slot
//! decoder (on a worker thread) -> one `Decode` per message and a table of the stations heard.
//!
//! Port of the slot part of core/src/hfdig/hfdig_ftx.cpp (`HfdigFtx::Impl::feed`, `schedule`, `worker`): the audio is
//! kept in a bounded buffer with the UTC time of its first sample; a slot is cut out once the audio has passed its window
//! (start offsets searched, the transmission, a guard of two symbols) and queued for the worker. The scheduler never
//! loops more than [`MAX_JOBS`] times per block, however far the clock jumps (the C++ fix "bound the FT8 slot
//! scheduler"), the queue holds at most [`MAX_JOBS`] slots (a slow computer gives up the oldest) and the buffer at most
//! the longest of five minutes and one period and a minute.
//!
//! The slot clock is the computer's clock by default, followed as the audio comes in (a jump of more than 2 s moves the
//! anchor at once, a smaller error is followed slowly). [`SlotClock`] lets a test or a file put sample 0 at a known UTC
//! time, or give its own clock function.

use crate::common::{AUDIO_RATE, DecState, FtxDecode, Slot, decode_slot};
use crate::msg77::grid_to_lat_lon;
use crate::wave::{FST4_PERIODS, Mode, Q65_PERIODS, dt_low, dt_range, spec_cfg};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
    TextOut,
};
use rusty_air_sdr_dsp::{Sideband, SsbDemod};
use std::collections::VecDeque;
use std::fmt;
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

/// Most slots waiting for the decoder, and most slots queued from one block of audio.
pub const MAX_JOBS: usize = 6;
/// Most decodes waiting to be collected from the worker.
const MAX_DONE: usize = 1000;
/// Most rows of the table of stations heard.
pub const MAX_STATIONS: usize = 300;
/// The USB audio band kept, Hz.
const AUDIO_LO: f32 = 100.0;
const AUDIO_HI: f32 = 4000.0;

/// Where the slot clock comes from.
#[derive(Clone, Default)]
pub enum SlotClock {
    /// The computer's clock (UTC), followed as the audio comes in.
    #[default]
    System,
    /// Sample 0 of the stream is at this UTC time (s); no clock is read (a recording, a test).
    StreamStart(f64),
    /// A clock function giving UTC seconds, followed like the system clock.
    Func(Arc<dyn Fn() -> f64 + Send + Sync>),
}

impl fmt::Debug for SlotClock {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SlotClock::System => f.write_str("System"),
            SlotClock::StreamStart(t) => write!(f, "StreamStart({t})"),
            SlotClock::Func(_) => f.write_str("Func"),
        }
    }
}

fn system_utc() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// The settings of one receiver: mode, sub-mode, period.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Cfg {
    mode: Mode,
    sub: usize,
    period: f64,
    mirrored: bool,
}

impl Cfg {
    fn period(&self) -> f64 {
        spec_cfg(self.mode, self.sub, self.period).period
    }

    /// The window of a slot against its start (s), and the start offsets searched.
    fn window(&self) -> (f64, f64, f64, f64) {
        let s = spec_cfg(self.mode, self.sub, self.period);
        let len = s.nn as f64 * s.sym_sec;
        let dt_max = dt_range(self.mode, s.period);
        let dt_min = -dt_low(self.mode, s.period);
        let guard = 2.0 * s.sym_sec;
        (
            s.t0 + dt_min - guard,
            s.t0 + len + dt_max + guard,
            dt_min,
            dt_max,
        )
    }

    fn label(&self) -> String {
        let s = spec_cfg(self.mode, self.sub, self.period);
        let letter = (b'A' + self.sub.min(25) as u8) as char;
        match self.mode {
            Mode::Jt65 | Mode::Jt4 => format!("{}{letter}", self.mode.name()),
            Mode::Q65 => format!("Q65-{}{letter}", s.period),
            Mode::Fst4 | Mode::Fst4w => format!("{}-{}", self.mode.name(), s.period),
            Mode::Msk144 if s.period > 20.0 => "MSK144 30 s".to_owned(),
            m => m.name().to_owned(),
        }
    }
}

/// What the worker thread and the receiver share.
#[derive(Default)]
struct Shared {
    jobs: VecDeque<Slot>,
    done: VecDeque<FtxDecode>,
    busy: bool,
    quit: bool,
    clear: bool,
}

type SharedRef = Arc<(Mutex<Shared>, Condvar)>;

fn lock(sh: &SharedRef) -> MutexGuard<'_, Shared> {
    sh.0.lock().unwrap_or_else(|e| e.into_inner())
}

/// Decodes one slot, never letting a panic out (a decoder bug loses the slot and the hash tables, not the receiver).
fn decode_guarded(s: &Slot, st: &mut DecState) -> Vec<FtxDecode> {
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| decode_slot(s, st))) {
        Ok(d) => d,
        Err(_) => {
            log::warn!(
                "wsjt: the {:?} decoder failed on a slot; slot dropped",
                s.mode
            );
            *st = DecState::default();
            Vec::new()
        }
    }
}

fn worker(sh: SharedRef) {
    let mut st = DecState::default();
    loop {
        let job = {
            let mut g = lock(&sh);
            g.busy = false;
            sh.1.notify_all();
            while !g.quit && g.jobs.is_empty() {
                g = sh.1.wait(g).unwrap_or_else(|e| e.into_inner());
            }
            if g.quit {
                return;
            }
            if g.clear {
                g.clear = false;
                st = DecState::default();
            }
            g.busy = true;
            match g.jobs.pop_front() {
                Some(j) => j,
                None => continue,
            }
        };
        let res = decode_guarded(&job, &mut st);
        let mut g = lock(&sh);
        if g.clear {
            continue;
        }
        for d in res {
            if g.done.len() >= MAX_DONE {
                g.done.pop_front();
            }
            g.done.push_back(d);
        }
    }
}

/// The decoder: on a worker thread, or (tests, or when no thread can be started) in `process` itself.
enum Engine {
    Thread(SharedRef),
    Inline(Box<DecState>, VecDeque<FtxDecode>),
}

impl Drop for Engine {
    fn drop(&mut self) {
        if let Engine::Thread(sh) = self {
            lock(sh).quit = true;
            sh.1.notify_all();
        }
    }
}

/// One row of the table of stations heard.
#[derive(Clone, Debug)]
struct StationRow {
    call: String,
    grid: String,
    snr: f32,
    hz: f32,
    slot_utc: f64,
    count: u32,
    msg: String,
    seq: u64,
}

/// The receiver of one mode of the crate.
pub struct WsjtRx {
    id: ModeId,
    cfg: Cfg,
    clock: SlotClock,
    threaded: bool,
    demod: SsbDemod,
    /// Output samples of the demodulator lag its input by this many samples.
    delay: f64,
    tmp: Vec<Complex32>,
    audio: Vec<f32>,
    /// Audio (12 kHz); `base` is the stream index of buf[0].
    buf: Vec<f32>,
    base: i64,
    n_audio: i64,
    first: bool,
    follow: bool,
    anchor_utc: f64,
    err_ema: f64,
    /// Start (UTC) of the next slot to decode; NaN until the clock is known.
    next_slot: f64,
    engine: Option<Engine>,
    stations: Vec<StationRow>,
    seq: u64,
    tuned: Option<Hz>,
    decodes: u64,
    dropped: u64,
    last_snr: Option<f32>,
    last_decode_utc: f64,
    level_db: f32,
}

mod wsjt_rx;
mod wsjt_rx_impl;

use wsjt_rx::*;
