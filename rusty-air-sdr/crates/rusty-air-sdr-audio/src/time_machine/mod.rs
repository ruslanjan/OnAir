// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Time machine" (port of the C++ `time_machine`): a rolling memory of the
//! last seconds of the radio's IQ, so the signal from just BEFORE an event
//! can be saved too. The engine tap converts each block to 8 bits and copies
//! it into a ring that is allocated in advance (no lock, no allocation,
//! never waits). A trigger names how much to keep before it and how much to
//! wait after it; a save thread copies that window out of the ring and
//! writes one `.cs8` file with SigMF metadata. A memory budget limits the
//! ring; a decimation (boxcar mean of 2, 4, 8 or 16) stretches it. A retune
//! throws the history away (it was at another centre frequency).

use crate::iqrec::{SigmfInfo, write_sigmf_beside};
use crate::timefmt::Utc;
use rusty_air_sdr_core::{Complex32, Hz};
use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, TapMask};
use rusty_air_sdr_source::IqFormat;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU16, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

mod machine;

#[cfg(test)]
use machine::q8;

/// A saved file never gets bigger than this.
pub const MAX_FILE_BYTES: u64 = 4 << 30;

struct Ring {
    /// One stored sample per entry: I in the low byte, Q in the high byte.
    data: Box<[AtomicU16]>,
    decim: u32,
    rate: f64,
    /// Stored samples written so far (the position of the next one).
    head: AtomicU64,
    /// History older than this is not valid (a retune).
    base: AtomicU64,
    cancel: AtomicBool,
}

/// What the time machine holds and did.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TimeMachineStats {
    pub enabled: bool,
    /// The ring's rate: the radio's rate divided by the decimation.
    pub stored_rate: f64,
    /// The radio's rate the ring was made for.
    pub radio_rate: f64,
    /// How far back the ring reaches when full.
    pub window_seconds: f64,
    /// History in the ring now.
    pub filled_seconds: f64,
    /// Memory the ring holds.
    pub bytes: u64,
    /// A save waits for its "after" part, or writes.
    pub saving: bool,
    /// Progress of the save, 0..100.
    pub save_pct: f64,
    /// Files written since the ring was made.
    pub saves: u32,
    pub last_path: PathBuf,
    pub last_seconds: f64,
    /// Samples of the window that were overwritten before they were saved.
    pub last_missing: u64,
    /// Why the last save failed.
    pub error: String,
}

#[derive(Default)]
struct Results {
    saves: u32,
    last_path: PathBuf,
    last_seconds: f64,
    last_missing: u64,
    error: String,
}

#[derive(Default)]
struct Shared {
    ring: Mutex<Option<Arc<Ring>>>,
    /// Changes each time the ring is replaced.
    generation: AtomicU64,
    /// The radio rate of the ring (f64 bits).
    radio_rate: AtomicU64,
    busy: AtomicBool,
    save_pos: AtomicU64,
    save_span: AtomicU64,
    results: Mutex<Results>,
}

/// The engine side: fills the ring.
pub struct TimeMachineTap {
    shared: Arc<Shared>,
    generation: u64,
    ring: Option<Arc<Ring>>,
    acc: Complex32,
    acc_n: u32,
    center: Hz,
    rate: f64,
}

/// The UI side of the time machine.
pub struct TimeMachine {
    shared: Arc<Shared>,
    worker: Option<JoinHandle<()>>,
}

#[cfg(test)]
mod tests;
