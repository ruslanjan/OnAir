// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One transmission (port of `TxSession` in `core/src/tx/tx.cpp`): a thread takes blocks from a payload, puts
//! them through the output stage (key-up and key-down fades, trim, soft limiter) and writes them to a sink.
//! It adds the CW identification, ends at the time limit, and stops at once on [`TxSession::stop`],
//! [`StopHandle::stop`] or [`stop_all`]. Nothing here starts by itself or starts again.
//!
//! Use [`start_checked`] to run the safety check first: it is the one way to a radio.

use crate::measure::{level, soft_limit};
use crate::payload::{CwId, Payload, Placed};
use crate::safety::{self, AuditEntry, AuditLog, Refusal, SafetyConfig, Target, TxPlan};
use rusty_air_sdr_core::{Complex32, Sink};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime};

mod worker;

pub use worker::{start_checked, stop_all};

/// Each block is at most this long, so that a stop acts within it.
pub const BLOCK_S: f64 = 0.01;

static STOP_EPOCH: AtomicU64 = AtomicU64::new(0);

/// The station identification of a session.
#[derive(Debug, Clone, PartialEq)]
pub struct IdConfig {
    pub callsign: String,
    pub wpm: f64,
    /// At most this many seconds between two identifications.
    pub interval_s: f64,
    /// The CW tone from the signal's centre, Hz (0: a carrier at the centre).
    pub tone_hz: f64,
}

/// How a session runs.
#[derive(Debug, Clone)]
pub struct SessionConfig {
    pub target: Target,
    /// For the log ("pocsag", "NFM voice").
    pub label: String,
    /// The signal is put this far from the sink's centre, Hz.
    pub offset_hz: f64,
    /// The transmission ends after this many seconds (None: when the payload ends or on stop).
    pub time_limit_s: Option<f64>,
    /// Key-up and key-down fade, ms.
    pub ramp_ms: f64,
    /// Level trim, dB (at most +6).
    pub trim_db: f64,
    pub id: Option<IdConfig>,
    /// Where the attempt is written (None: nowhere).
    pub audit: Option<Arc<AuditLog>>,
    pub callsign: String,
}

/// What the panel shows of a running or ended session.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Stats {
    pub samples: u64,
    pub seconds: f64,
    pub rate_hz: f64,
    pub peak: f32,
    pub rms: f32,
    pub limited_pct: f64,
    pub ids_sent: u32,
    pub sending_id: bool,
    pub running: bool,
    pub finished: bool,
    pub stopped: bool,
    pub timed_out: bool,
    pub error: Option<String>,
}

struct Shared {
    stop: AtomicBool,
    stats: Mutex<Stats>,
    log: Mutex<Vec<String>>,
    tap: Mutex<Vec<Complex32>>,
}

/// A clonable stop button for a session (for another thread or the panel).
#[derive(Clone)]
pub struct StopHandle(Arc<Shared>);

/// A running (or ended) transmission. Dropping it stops it.
pub struct TxSession {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
    rate: f64,
}

enum Phase {
    Main,
    Id { then_end: bool },
}

#[cfg(test)]
mod tests;
