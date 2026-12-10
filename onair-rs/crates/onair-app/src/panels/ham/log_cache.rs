// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Results from the shared log that the pages show each frame: kept until
//! the log (`HamHub::log_version`), the contest or the asked call changes,
//! so that no page reads the full log each frame.

use super::hub::HamHub;
use onair_ham::band::base_call;
use onair_ham::contest::{ContestSession, Score, score};
use std::collections::HashMap;

/// The most calls one [`DupeCache`] keeps (it starts again when full).
const MAX_CALLS: usize = 4096;

/// Contest dupes of calls on one band and mode.
#[derive(Default)]
pub(super) struct DupeCache {
    /// (log version, contest id, band, mode) of `calls`.
    key: Option<(u64, &'static str, String, String)>,
    calls: HashMap<String, bool>,
    /// The log was read this many times (for the tests).
    pub reads: u64,
}

impl DupeCache {
    /// True when `call` is a dupe of the contest on `band` and `mode`
    /// (also when contest mode is off).
    pub fn dupe(&mut self, hub: &HamHub, call: &str, band: &str, mode: &str) -> bool {
        if call.is_empty() {
            return false;
        }
        let id = hub.contest.contest_id();
        let same = self
            .key
            .as_ref()
            .is_some_and(|k| k.0 == hub.log_version && k.1 == id && k.2 == band && k.3 == mode);
        if !same || self.calls.len() >= MAX_CALLS {
            self.key = Some((hub.log_version, id, band.to_owned(), mode.to_owned()));
            self.calls.clear();
        }
        if let Some(&d) = self.calls.get(call) {
            return d;
        }
        self.reads += 1;
        let d = hub.contest.dupe(&hub.log, call, band, mode);
        self.calls.insert(call.to_owned(), d);
        d
    }
}

/// The band of the last QSO with a station ("Worked before").
#[derive(Default)]
pub(super) struct WorkedBefore {
    /// (log version, base call) of `band`.
    key: Option<(u64, String)>,
    band: Option<String>,
    /// The log was read this many times (for the tests).
    pub reads: u64,
}

impl WorkedBefore {
    /// The band of the last QSO with `call` (any suffix or prefix), or None.
    pub fn band(&mut self, hub: &HamHub, call: &str) -> Option<&str> {
        let bc = base_call(call);
        if self
            .key
            .as_ref()
            .is_none_or(|k| k.0 != hub.log_version || k.1 != bc)
        {
            self.reads += 1;
            self.band = hub
                .log
                .iter()
                .rev()
                .find(|q| base_call(&q.call) == bc)
                .map(|q| q.band.clone());
            self.key = Some((hub.log_version, bc));
        }
        self.band.as_deref()
    }
}

/// The score and the dupe sheet of the Contest page.
#[derive(Default)]
pub(super) struct ContestCache {
    /// (log version, contest id) of the values.
    key: Option<(u64, &'static str)>,
    pub score: Score,
    pub sheet: Vec<(String, Vec<String>)>,
    /// The log was read this many times (for the tests).
    pub reads: u64,
}

impl ContestCache {
    /// Make the values again when the log or the contest changed.
    pub fn update(
        &mut self,
        log_version: u64,
        contest: &ContestSession,
        log: &[onair_ham::adif::LogQso],
    ) {
        let key = (log_version, contest.contest_id());
        if self.key != Some(key) {
            self.reads += 1;
            self.score = score(&contest.contest_log(log));
            self.sheet = contest.sheet(log);
            self.key = Some(key);
        }
    }
}
