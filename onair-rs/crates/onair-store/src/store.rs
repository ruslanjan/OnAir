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
use onair_core::Decode;
use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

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

impl StoreConfig {
    pub fn new(root: &Path) -> StoreConfig {
        StoreConfig {
            root: root.to_owned(),
            queue: 8192,
            flush_ms: 250,
            flush_items: 512,
            retention: Retention::default(),
            retention_every: Duration::from_secs(3600),
        }
    }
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

impl Shared {
    fn send(&self, tx: &Sender<Msg>, m: Msg) -> bool {
        match tx.try_send(m) {
            Ok(()) => {
                self.enqueued.fetch_add(1, Ordering::Relaxed);
                true
            }
            Err(_) => {
                self.dropped.fetch_add(1, Ordering::Relaxed);
                false
            }
        }
    }

    /// A new session id: the time in milliseconds, or one more than the last.
    fn new_id(&self) -> u64 {
        let now = util::now_ms().max(1) as u64;
        let mut cur = self.next_id.load(Ordering::Relaxed);
        loop {
            let id = now.max(cur);
            match self.next_id.compare_exchange_weak(
                cur,
                id + 1,
                Ordering::Relaxed,
                Ordering::Relaxed,
            ) {
                Ok(_) => return id,
                Err(c) => cur = c,
            }
        }
    }
}

/// The decode history and sessions of the data folder, written on the
/// store's own thread.
pub struct HistoryStore {
    root: PathBuf,
    tx: Sender<Msg>,
    shared: Arc<Shared>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl HistoryStore {
    /// Open the folder and start the thread.
    pub fn open(cfg: StoreConfig) -> std::io::Result<HistoryStore> {
        let hist = History::open(&cfg.root.join("history"))?;
        let book = SessionBook::open(&cfg.root.join("sessions.jsonl"));
        let shared = Arc::new(Shared::default());
        shared.logging.store(true, Ordering::Relaxed);
        shared
            .next_id
            .store(book.max_id().saturating_add(1), Ordering::Relaxed);
        let (tx, rx) = bounded(cfg.queue.max(16));
        let root = cfg.root.clone();
        // the readers see the state at once; the retention runs on the thread
        let mut w = Writer::new(cfg, hist, book, shared.clone());
        w.publish();
        let thread = std::thread::Builder::new()
            .name("onair-store".into())
            .spawn(move || {
                w.retention();
                w.publish();
                w.run(rx)
            })?;
        Ok(HistoryStore {
            root,
            tx,
            shared,
            thread: Some(thread),
        })
    }

    pub fn root(&self) -> &Path {
        &self.root
    }

    pub fn history_dir(&self) -> PathBuf {
        self.root.join("history")
    }

    /// What an engine tap calls (one per engine).
    pub fn feed(&self) -> StoreFeed {
        StoreFeed {
            tx: self.tx.clone(),
            shared: self.shared.clone(),
            mode: None,
            hz: None,
            running: false,
            cur: None,
        }
    }

    /// Put a decode into the queue from any thread (the CLI, a test). False
    /// when the queue is full.
    pub fn add(&self, r: Record) -> bool {
        self.shared.send(&self.tx, Msg::Rec(r))
    }

    /// "Keep history": when off, the tap stores nothing (sessions included).
    pub fn set_logging(&self, on: bool) {
        self.shared.logging.store(on, Ordering::Relaxed);
    }

    pub fn logging(&self) -> bool {
        self.shared.logging.load(Ordering::Relaxed)
    }

    pub fn set_retention(&self, r: Retention) -> bool {
        self.shared.send(&self.tx, Msg::SetRetention(r))
    }

    pub fn stats(&self) -> StoreStats {
        let s = &self.shared;
        StoreStats {
            enqueued: s.enqueued.load(Ordering::Relaxed),
            dropped: s.dropped.load(Ordering::Relaxed),
            written: s.written.load(Ordering::Relaxed),
            write_errors: s.write_errors.load(Ordering::Relaxed),
            records: s.records.load(Ordering::Relaxed),
            bytes: s.bytes.load(Ordering::Relaxed),
        }
    }

    /// The last write error ("" when none).
    pub fn last_error(&self) -> String {
        self.shared
            .error
            .lock()
            .map(|e| e.clone())
            .unwrap_or_default()
    }

    /// Changes whenever the history or the sessions changed.
    pub fn generation(&self) -> u64 {
        self.shared.generation.load(Ordering::Relaxed)
    }

    /// The sessions, newest first (a cheap shared copy).
    pub fn sessions(&self) -> Arc<Vec<Session>> {
        self.shared
            .sessions
            .lock()
            .map(|s| s.clone())
            .unwrap_or_default()
    }

    pub fn edit_session(&self, id: u64, note: Option<String>, starred: Option<bool>) -> bool {
        self.shared.send(&self.tx, Msg::Edit { id, note, starred })
    }

    /// Delete sessions; with `with_decodes` also their decodes in the history.
    pub fn delete_sessions(&self, ids: Vec<u64>, with_decodes: bool) -> bool {
        self.shared
            .send(&self.tx, Msg::Delete { ids, with_decodes })
    }

    /// Delete the whole history and all sessions.
    pub fn clear_all(&self) -> bool {
        self.shared.send(&self.tx, Msg::ClearAll)
    }

    /// Wait (at most `timeout`) until everything queued so far is on disk.
    pub fn flush(&self, timeout: Duration) -> bool {
        let (tx, rx) = bounded(1);
        if self.tx.send_timeout(Msg::Flush(tx), timeout).is_err() {
            return false;
        }
        rx.recv_timeout(timeout).is_ok()
    }

    /// Run a query now, on this thread (not on the UI thread).
    pub fn query(&self, q: &Query) -> Page {
        history::query(&self.history_dir(), q)
    }

    /// Run a query on a short thread; the answer comes on the receiver.
    pub fn query_async(&self, q: Query) -> Receiver<Page> {
        let (tx, rx) = bounded(1);
        let dir = self.history_dir();
        let _ = std::thread::Builder::new()
            .name("onair-store-query".into())
            .spawn(move || {
                let _ = tx.send(history::query(&dir, &q));
            });
        rx
    }
}

impl Drop for HistoryStore {
    fn drop(&mut self) {
        let _ = self.tx.send_timeout(Msg::Stop, Duration::from_secs(2));
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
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

impl Writer {
    fn new(cfg: StoreConfig, hist: History, book: SessionBook, shared: Arc<Shared>) -> Writer {
        Writer {
            next_retention: Instant::now() + cfg.retention_every,
            cfg,
            hist,
            book,
            shared,
            batch: Vec::new(),
            touched: HashSet::new(),
            deadline: None,
        }
    }

    fn error(&self, e: impl std::fmt::Display) {
        self.shared.write_errors.fetch_add(1, Ordering::Relaxed);
        if let Ok(mut s) = self.shared.error.lock() {
            *s = e.to_string();
        }
        log::warn!("store: {e}");
    }

    /// Show the new state to the readers.
    fn publish(&mut self) {
        let mut v: Vec<Session> = self.book.all().cloned().collect();
        v.reverse();
        if let Ok(mut s) = self.shared.sessions.lock() {
            *s = Arc::new(v);
        }
        let (n, b) = self.hist.totals();
        self.shared.records.store(n, Ordering::Relaxed);
        self.shared.bytes.store(b, Ordering::Relaxed);
        self.shared.generation.fetch_add(1, Ordering::Relaxed);
    }

    fn flush(&mut self) {
        self.deadline = None;
        if self.batch.is_empty() && self.touched.is_empty() {
            return;
        }
        if !self.batch.is_empty() {
            match self.hist.append(&self.batch) {
                Ok(()) => {
                    self.shared
                        .written
                        .fetch_add(self.batch.len() as u64, Ordering::Relaxed);
                }
                Err(e) => self.error(format!("writing the history: {e}")),
            }
            self.batch.clear();
        }
        for id in std::mem::take(&mut self.touched) {
            if let Some(s) = self.book.get(id).cloned()
                && let Err(e) = self.book.put(s)
            {
                self.error(format!("writing the sessions: {e}"));
            }
        }
        self.publish();
    }

    fn retention(&mut self) {
        let now = util::now_ms();
        let r = self.cfg.retention;
        self.hist.apply_retention(&r, now);
        if r.max_days > 0 {
            for id in self.book.expired(now - r.max_days as i64 * DAY_MS) {
                self.book.delete(id);
            }
        }
        self.next_retention = Instant::now() + self.cfg.retention_every;
    }

    fn run(mut self, rx: Receiver<Msg>) {
        loop {
            let wait = self
                .deadline
                .map(|d| d.saturating_duration_since(Instant::now()))
                .unwrap_or(Duration::from_secs(1))
                .min(
                    self.next_retention
                        .saturating_duration_since(Instant::now()),
                );
            match rx.recv_timeout(wait) {
                Ok(Msg::Rec(r)) => {
                    if r.sess != 0
                        && let Some(s) = self.book.get(r.sess)
                    {
                        let mut s = s.clone();
                        s.decodes += 1;
                        s.last = s.last.max(r.t);
                        // in memory now; written at the flush
                        self.book.set_in_memory(s);
                        self.touched.insert(r.sess);
                    }
                    self.batch.push(r);
                    if self.deadline.is_none() {
                        self.deadline =
                            Some(Instant::now() + Duration::from_millis(self.cfg.flush_ms));
                    }
                    if self.batch.len() >= self.cfg.flush_items {
                        self.flush();
                    }
                }
                Ok(Msg::Sess(mut s)) => {
                    // the tap does not count decodes: keep the thread's count
                    if let Some(old) = self.book.get(s.id) {
                        s.decodes = s.decodes.max(old.decodes);
                        s.last = s.last.max(old.last);
                        s.note = old.note.clone();
                        s.starred = old.starred;
                    }
                    if let Err(e) = self.book.put(s) {
                        self.error(format!("writing the sessions: {e}"));
                    }
                    self.publish();
                }
                Ok(Msg::Edit { id, note, starred }) => {
                    self.flush();
                    self.book.edit(id, note, starred);
                    self.publish();
                }
                Ok(Msg::Delete { ids, with_decodes }) => {
                    self.flush();
                    for id in &ids {
                        self.book.delete(*id);
                    }
                    if with_decodes && let Err(e) = self.hist.remove_sessions(&ids) {
                        self.error(format!("deleting decodes: {e}"));
                    }
                    self.publish();
                }
                Ok(Msg::SetRetention(r)) => {
                    self.cfg.retention = r;
                    self.flush();
                    self.retention();
                    self.publish();
                }
                Ok(Msg::ClearAll) => {
                    self.batch.clear();
                    self.touched.clear();
                    if let Err(e) = self.hist.clear() {
                        self.error(e);
                    }
                    if let Err(e) = self.book.clear() {
                        self.error(e);
                    }
                    self.publish();
                }
                Ok(Msg::Flush(done)) => {
                    self.flush();
                    let _ = done.send(());
                }
                Ok(Msg::Stop) | Err(RecvTimeoutError::Disconnected) => {
                    self.flush();
                    let _ = self.hist.save_index();
                    return;
                }
                Err(RecvTimeoutError::Timeout) => {}
            }
            if self.deadline.is_some_and(|d| Instant::now() >= d) {
                self.flush();
            }
            if Instant::now() >= self.next_retention {
                self.flush();
                self.retention();
                self.publish();
            }
        }
    }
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

impl StoreFeed {
    fn begin(&mut self) {
        if !self.shared.logging.load(Ordering::Relaxed) {
            return;
        }
        let s = Session {
            id: self.shared.new_id(),
            start: util::now_ms(),
            mode: self.mode.clone().unwrap_or_default(),
            hz: self.hz.unwrap_or(0.0),
            ..Default::default()
        };
        self.shared.send(&self.tx, Msg::Sess(s.clone()));
        self.cur = Some(s);
    }

    fn end(&mut self) {
        if let Some(mut s) = self.cur.take() {
            s.end = util::now_ms().max(s.start);
            self.shared.send(&self.tx, Msg::Sess(s));
        }
    }

    /// A decode (stored with the current session and frequency).
    pub fn decode(&mut self, d: &Decode) {
        if !self.shared.logging.load(Ordering::Relaxed) {
            return;
        }
        let sess = self.cur.as_ref().map(|s| s.id).unwrap_or(0);
        let r = Record::from_decode(d, sess, self.hz);
        self.shared.send(&self.tx, Msg::Rec(r));
    }

    /// The engine tuned: the mode id and the channel frequency (centre +
    /// offset). A change of mode while running starts a new session.
    pub fn tuned(&mut self, mode: &str, hz: f64) {
        let changed = self.mode.as_deref().is_some_and(|m| m != mode);
        self.mode = Some(mode.to_owned());
        self.hz = hz.is_finite().then_some(hz);
        if self.running && (changed || self.cur.is_none()) {
            self.end();
            self.begin();
        }
    }

    /// The engine started reading a source.
    pub fn started(&mut self) {
        self.running = true;
        self.end();
        self.begin();
    }

    /// The engine stopped, or a file ended.
    pub fn stopped(&mut self) {
        self.running = false;
        self.end();
    }
}

impl Drop for StoreFeed {
    fn drop(&mut self) {
        self.end();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::TempDir;
    use onair_core::ModeId;

    #[test]
    fn tap_sessions_and_decodes() {
        let d = TempDir::new("store");
        let store = HistoryStore::open(StoreConfig::new(d.path())).unwrap();
        let mut tap = store.feed();
        tap.tuned("ais", 161.975e6);
        tap.started();
        for k in 0..5 {
            let dec = Decode::new(ModeId("ais"), format!("ship {k}")).field("mmsi", k);
            tap.decode(&dec);
        }
        tap.tuned("adsb", 1090e6);
        let dec = Decode::new(ModeId("adsb"), "plane");
        tap.decode(&dec);
        tap.stopped();
        assert!(store.flush(Duration::from_secs(5)));

        let sess = store.sessions();
        assert_eq!(sess.len(), 2);
        assert_eq!(sess[1].mode, "ais");
        assert_eq!(sess[1].decodes, 5);
        assert!(!sess[1].active());
        assert_eq!(sess[0].mode, "adsb");
        assert_eq!(sess[0].decodes, 1);
        assert!((sess[1].hz - 161.975e6).abs() < 1.0);

        let p = store.query(&Query {
            session: sess[1].id,
            ..Default::default()
        });
        assert_eq!(p.total, 5);
        assert_eq!(p.records[0].hz, Some(161.975e6));
        assert_eq!(store.stats().written, 6);

        // star, note, delete with decodes
        store.edit_session(sess[1].id, Some("harbour".into()), Some(true));
        store.delete_sessions(vec![sess[0].id], true);
        assert!(store.flush(Duration::from_secs(5)));
        let s2 = store.sessions();
        assert_eq!(s2.len(), 1);
        assert_eq!(s2[0].note, "harbour");
        assert_eq!(store.query(&Query::default()).total, 5);

        // logging off: nothing is kept
        store.set_logging(false);
        tap.started();
        tap.decode(&dec);
        assert!(store.flush(Duration::from_secs(5)));
        assert_eq!(store.query(&Query::default()).total, 5);
        drop(tap);
        drop(store);

        // a new open sees the same, and the async query works
        let store = HistoryStore::open(StoreConfig::new(d.path())).unwrap();
        assert_eq!(store.sessions().len(), 1);
        let rx = store.query_async(Query::default());
        let p = rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(p.total, 5);
        assert_eq!(store.stats().records, 5);
    }

    #[test]
    fn full_queue_drops_and_counts() {
        let d = TempDir::new("storeq");
        let mut cfg = StoreConfig::new(d.path());
        cfg.queue = 16;
        let store = HistoryStore::open(cfg).unwrap();
        let mut tap = store.feed();
        let dec = Decode::new(ModeId("ais"), "x");
        let t0 = Instant::now();
        for _ in 0..20_000 {
            tap.decode(&dec);
        }
        // the tap never waits for the disk
        assert!(t0.elapsed() < Duration::from_secs(2));
        assert!(store.flush(Duration::from_secs(10)));
        let s = store.stats();
        assert_eq!(s.enqueued + s.dropped, 20_000);
        assert_eq!(s.written, s.enqueued);
    }
}
