// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The hunt and the radio pool: with more than one radio in use, the
//! hunt of the receiver whose radio scans gives each catch to the pool
//! (`pool_bus`). When another radio takes it, the hunt goes on at once
//! (C++ `twoRadioAct`); when no other radio is free, the scanning radio
//! parks on it as with one radio, and lets it go when the hit closes.

use super::super::sdr::inventory;
use super::pool_bus::board;
use rusty_air_sdr_core::SourceKind;
use rusty_air_sdr_scan::radiopool::{Dispatch, RadioRole};

/// What the hunt does with a catch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Act {
    /// One radio, or this radio does not scan: hold as usual.
    Hold,
    /// Another radio took it: skip on.
    Skip,
}

/// The squelch of the hunt opened on `freq_hz`.
pub(super) fn on_open(source: Option<&SourceKind>, freq_hz: f64, mode: &str) -> Act {
    let Some(key) = source.and_then(inventory::key_of) else { return Act::Hold };
    let mut b = board();
    if !b.several() || b.role_of(&key) != Some(RadioRole::Scan) {
        return Act::Hold;
    }
    let me = b.id_of(&key);
    let at_ms = (rusty_air_sdr_scan::util::wall_now() * 1000.0) as i64;
    match b.hand_out(freq_hz, mode, at_ms) {
        Dispatch::Assigned(id) if id != me => Act::Skip,
        Dispatch::Queued => Act::Skip,
        _ => Act::Hold,
    }
}

/// The hunt's hit closed: the scanning radio is free again.
pub(super) fn on_close(source: Option<&SourceKind>) {
    let Some(key) = source.and_then(inventory::key_of) else { return };
    let mut b = board();
    let me = b.id_of(&key);
    if b.pool.find(me).is_some_and(|r| r.role == RadioRole::Scan && r.task.is_some()) {
        b.pool.release(me);
    }
}
