// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The store thread and its engine tap.
//!
//! [`HistoryStore::open`] starts one thread that owns the history folder and
//! the sessions file. [`HistoryStore::feed`] gives a [`StoreFeed`] for the
//! engine: on the engine thread it only copies a decode into a bounded queue
//! (a full queue drops it and counts it) and keeps track of the session. The
//! thread writes the queue in batches (every `flush_ms` or `flush_items`),
//! runs the retention, and applies the user's edits. Queries run on their
//! own short thread ([`HistoryStore::query_async`]), never on the UI thread.

use crate::history::{self, History, Page, Query, Record, Retention};
use crate::session::{Session, SessionBook};
use crate::util::{self, DAY_MS};
use crossbeam_channel::{Receiver, RecvTimeoutError, Sender, bounded};
use rusty_air_sdr_core::Decode;
use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

mod writer;

/// Settings of the store thread.
#[derive(Debug, Clone)]
pub struct StoreConfig {
    /// The data folder: `history/` and `sessions.jsonl` go in it.
    pub root: PathBuf,
    /// Places in the queue from the engine (decodes and session changes).
    pub queue: usize,
    pub flush_ms: u64,
    pub flush_items: usize,
    pub retention: Retention,
    /// How often the retention runs (it also runs at the start).
    pub retention_every: Duration,
}

/// Counters of the store (read them from any thread).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StoreStats {
    /// Items the queue took.
    pub enqueued: u64,
    /// Items dropped because the queue was full.
    pub dropped: u64,
    /// Decodes written to disk.
    pub written: u64,
    pub write_errors: u64,
    /// Records and bytes on disk.
    pub records: u64,
    pub bytes: u64,
}

enum Msg {
    Rec(Record),
    Sess(Session),
    Edit {
        id: u64,
        note: Option<String>,
        starred: Option<bool>,
    },
    Delete {
        ids: Vec<u64>,
        with_decodes: bool,
    },
    SetRetention(Retention),
    ClearAll,
    Flush(Sender<()>),
    Stop,
}

#[derive(Default)]
struct Shared {
    enqueued: AtomicU64,
    dropped: AtomicU64,
    written: AtomicU64,
    write_errors: AtomicU64,
    records: AtomicU64,
    bytes: AtomicU64,
    /// Changes when the history or the sessions changed.
    generation: AtomicU64,
    next_id: AtomicU64,
    logging: AtomicBool,
    sessions: Mutex<Arc<Vec<Session>>>,
    error: Mutex<String>,
}

/// The decode history and sessions of the data folder, written on the
/// store's own thread.
pub struct HistoryStore {
    root: PathBuf,
    tx: Sender<Msg>,
    shared: Arc<Shared>,
    thread: Option<std::thread::JoinHandle<()>>,
}

struct Writer {
    cfg: StoreConfig,
    hist: History,
    book: SessionBook,
    shared: Arc<Shared>,
    batch: Vec<Record>,
    touched: HashSet<u64>,
    deadline: Option<Instant>,
    next_retention: Instant,
}

/// The engine side of a [`HistoryStore`]: an engine tap calls these from
/// the engine thread. They copy only, and never block.
pub struct StoreFeed {
    tx: Sender<Msg>,
    shared: Arc<Shared>,
    mode: Option<String>,
    hz: Option<f64>,
    running: bool,
    cur: Option<Session>,
}

#[cfg(test)]
mod tests;
