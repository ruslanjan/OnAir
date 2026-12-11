// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The scanner: an engine tap that steps through the channels of a scan
//! list (C++ `scan/`, the retune-and-listen part of `fastscan/hunt.cpp`
//! and the channel loop of `engine/scanner.cpp`).
//!
//! Per channel:
//! 1. **Tune.** A channel inside the source's band moves only the offset
//!    (fast). A channel outside it retunes the centre to a quarter of the
//!    rate below the channel (away from the DC spike). A channel with its own
//!    mode sends `SetMode` first.
//! 2. **Settle.** Wait for the `Tuned` event, then `settle_s` and the first
//!    `settle_frames` spectrum frames of the new frequency.
//! 3. **Listen.** Each spectrum frame gives the channel level: the mean power
//!    of the bins inside the channel width, against the median of the frame
//!    (the floor). The squelch opens when the level is `squelch_db` or more
//!    above the floor. A closed channel is left after `dwell_s`.
//! 4. **Hold.** An open channel is held while the signal stays (3 dB of
//!    hysteresis) and for `hang_s` after it went. A decode or a receiver lock
//!    during the hold is the "proof" of the hit.
//! 5. **Log.** The closed hit goes to the hit log; an open with no proof
//!    counts towards the automatic lockout ([`LockoutBook`]).
//!
//! The tap never blocks: the panel sends [`ScanCmd`]s through a bounded
//! queue and reads [`ScanStatus`] and [`ScanEvent`]s.

use crate::hitlog::{HitRecord, OpenHit};
use crate::lists::{Channel, PriorityClock};
use crate::lockout::{LockKind, LockRow, LockoutBook};
use crate::util::wall_now;
use rusty_air_sdr_core::{Decode, Hz, ModeId, RxStatus};
use rusty_air_sdr_engine::{Command, Tap, TapCtx, TapEvent, TapMask, Tuning};
use serde::{Deserialize, Serialize};
use std::sync::{Arc, Mutex};

mod events;
mod scanning;

pub use events::channel_level;
pub use scanning::steady_clock;

/// The scanner settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ScanSettings {
    /// Squelch: dB above the floor of the spectrum frame.
    pub squelch_db: f64,
    /// Time on a closed channel before the next one, seconds.
    pub dwell_s: f64,
    /// Time an open channel is held after the signal went, seconds.
    pub hang_s: f64,
    /// Wait after the tune is confirmed, seconds.
    pub settle_s: f64,
    /// Spectrum frames dropped after the settle time.
    pub settle_frames: u32,
    /// Longest hold of one channel (0: no limit).
    pub max_hold_s: f64,
    /// Width of a channel for the level, Hz.
    pub bandwidth_hz: f64,
    /// Visit a priority channel this often (0: never).
    pub priority_every_s: f64,
    /// Lock a channel that opens three times with no proof.
    pub auto_lockout: bool,
    /// Go on when no `Tuned` event comes in this time.
    pub tune_timeout_s: f64,
    /// Stay on a hit until the user resumes (in place of the hang).
    pub stop_on_hit: bool,
    /// The proof filter: leave a hit that has no proof (no decode, no
    /// receiver lock) after this time, seconds (0: off).
    pub proof_wait_s: f64,
}

/// What the panel asks of the scanner.
#[derive(Debug, Clone)]
pub enum ScanCmd {
    /// Scan these channels (in this order) from the first.
    Start {
        channels: Vec<Channel>,
        settings: ScanSettings,
    },
    /// Stop, close the open hit, tune back to where the engine was.
    Stop,
    /// Stay on the present channel.
    Hold,
    Resume,
    /// Go to the next channel now.
    Skip,
    /// Lock a frequency (whole Hz). `Timed` needs `seconds`.
    Lock {
        freq_hz: i64,
        kind: LockKind,
        seconds: f64,
    },
    Unlock(i64),
    ClearLockouts,
    /// Change the settings while scanning.
    Settings(ScanSettings),
    /// Replace the lockout book (a saved one).
    LoadLockouts(LockoutBook),
}

/// What the scanner is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Phase {
    #[default]
    Idle,
    Tuning,
    Settling,
    Listening,
    /// The squelch is open (or in its hang time).
    Open,
    /// Every channel is locked out.
    AllLocked,
}

/// The state the panel shows.
#[derive(Debug, Clone, Default)]
pub struct ScanStatus {
    pub running: bool,
    pub held: bool,
    pub phase: Phase,
    pub index: usize,
    pub total: usize,
    pub channel: Option<Channel>,
    /// Channel level, floor and their difference of the last frame, dB.
    pub level_db: f64,
    pub floor_db: f64,
    pub snr_db: f64,
    pub passes: u64,
    pub hits: u64,
    /// Locked frequencies (at most 1000).
    pub locks: Vec<LockRow>,
    /// The tuning before the scan started.
    pub before: Option<Tuning>,
    pub note: String,
}

/// Things that happened, for the panel's log.
#[derive(Debug, Clone, PartialEq)]
pub enum ScanEvent {
    /// The squelch opened on a channel.
    Opened { freq_hz: Hz, snr_db: f64 },
    /// A hit ended (the record has its duration).
    Hit(HitRecord),
    /// A channel was locked out automatically.
    AutoLocked(i64),
    /// One pass over the list ended.
    Pass(u64),
}

/// A clock in seconds (monotonic in normal use; a fake one in the tests).
pub type Clock = Arc<dyn Fn() -> f64 + Send + Sync>;

/// The panel's side of the scanner.
#[derive(Clone)]
pub struct ScanHandle {
    cmd: crossbeam_channel::Sender<ScanCmd>,
    events: crossbeam_channel::Receiver<ScanEvent>,
    status: Arc<Mutex<ScanStatus>>,
    lockouts: Arc<Mutex<LockoutBook>>,
}

const CMD_QUEUE: usize = 64;
const EVENT_QUEUE: usize = 4096;
/// Hysteresis of the squelch, dB.
const HYSTERESIS_DB: f64 = 3.0;

#[derive(Debug, Clone, Copy)]
enum State {
    Idle,
    Tuning {
        since: f64,
        center: Hz,
        offset: Hz,
        retried: bool,
    },
    Settling {
        since: f64,
    },
    Listening {
        since: f64,
        frames: u32,
        last_frame: f64,
    },
    AllLocked {
        since: f64,
    },
}

#[derive(Debug, Clone)]
struct Hold {
    opened_at: f64,
    last_above: f64,
    proven: bool,
    peak_snr: f64,
}

/// The scanner tap (see the module text).
pub struct ScannerTap {
    clock: Clock,
    cmd_rx: crossbeam_channel::Receiver<ScanCmd>,
    ev_tx: crossbeam_channel::Sender<ScanEvent>,
    shared: Arc<Mutex<ScanStatus>>,
    shared_book: Arc<Mutex<LockoutBook>>,
    settings: ScanSettings,
    channels: Vec<Channel>,
    /// The channel tuned now.
    idx: usize,
    /// The position in the normal order (a priority visit leaves it).
    pos: usize,
    prio_next: usize,
    state: State,
    held: bool,
    hold: Option<Hold>,
    open_hit: OpenHit,
    book: LockoutBook,
    book_dirty: bool,
    prio: PriorityClock,
    tuning: Option<Tuning>,
    before: Option<Tuning>,
    want_mode: Option<ModeId>,
    status: ScanStatus,
    /// Wall time (ms) at clock time 0, for the hit times.
    wall0_ms: f64,
    t0: f64,
    dropped_events: u64,
}

/// The level of a channel in one spectrum frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChannelLevel {
    /// Mean power of the bins in the channel, dBFS.
    pub level_db: f64,
    /// Median of the frame, dBFS.
    pub floor_db: f64,
    pub snr_db: f64,
}

#[cfg(test)]
mod tests;
