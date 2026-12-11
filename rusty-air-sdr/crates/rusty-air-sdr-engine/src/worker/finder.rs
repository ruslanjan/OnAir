// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Station search (the station finder of `core/src/fm/fm_rx.cpp`, moved to
//! the engine because it needs the whole capture): for a receiver with a
//! `station_width` (FM broadcast), a recording whose channel holds no
//! station is searched, and the channel is moved to the strongest one. As
//! in the C++ app it is off for a live radio (the frequency the user tuned
//! is the station, however weak), and it stops when the user tunes by hand.

use super::*;
use rusty_air_sdr_dsp::StationFinder;

/// Seconds without a lock after which the search runs again.
const SEARCH_AGAIN_S: f64 = 2.0;

/// The state of the search.
#[derive(Default)]
pub(crate) struct Search {
    /// `Command::SetStationSearch` (on by default).
    pub on: bool,
    /// The user tuned since the source or the mode changed.
    pub hand_tuned: bool,
    /// A search is due.
    pub armed: bool,
    finder: Option<StationFinder>,
    unlocked_s: f64,
}

impl Search {
    pub fn new() -> Search {
        Search {
            on: true,
            armed: true,
            ..Search::default()
        }
    }

    /// A new source or mode: search again.
    pub fn arm(&mut self) {
        self.armed = true;
        self.hand_tuned = false;
        self.finder = None;
        self.unlocked_s = 0.0;
    }

    /// The user tuned: no more search until the next source or mode.
    pub fn hand_tune(&mut self) {
        self.hand_tuned = true;
        self.armed = false;
        self.finder = None;
    }
}

impl Worker {
    /// One block of the search (`n` samples in `self.buf`).
    pub(super) fn find_station(&mut self, n: usize, realtime: bool) {
        let s = &mut self.search;
        if !s.on || realtime || s.hand_tuned || self.rate <= 0.0 {
            return;
        }
        let Some(p) = self.pipeline.as_ref() else {
            return;
        };
        let rx = &p.rx;
        let Ok(Some(width)) = catch_unwind(AssertUnwindSafe(|| rx.station_width())) else {
            return;
        };
        if !s.armed {
            if self.status_stale {
                self.status_stale = false;
                self.status = catch_unwind(AssertUnwindSafe(|| rx.status())).unwrap_or_default();
            }
            s.unlocked_s = if self.status.locked {
                0.0
            } else {
                s.unlocked_s + n as f64 / self.rate
            };
            if s.unlocked_s < SEARCH_AGAIN_S {
                return;
            }
            s.armed = true;
            s.unlocked_s = 0.0;
        }
        let rate = self.rate;
        let f = s
            .finder
            .get_or_insert_with(|| StationFinder::new(rate, width));
        let Some(found) = f.feed(&self.buf[..n], self.offset) else {
            return;
        };
        s.armed = false;
        s.finder = None;
        if let Some(hz) = found.filter(|h| h.abs() <= rate * 0.45) {
            self.tune_seq += 1;
            self.dirty = true;
            if let Some(p) = self.pipeline.as_mut() {
                let rx = &mut p.rx;
                let _ = catch_unwind(AssertUnwindSafe(|| rx.reset()));
            }
            self.move_offset(hz);
        }
    }
}
