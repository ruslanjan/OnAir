// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The radio pool of the app (C++ `radiosvm::Board`): one for the whole
//! program, because each receiver (RX 1, RX 2 ...) has its own panels and
//! its own radio. The Radios tab of each receiver keeps it in step with
//! the radios found and the radios in use; the hunt of the scanning
//! receiver gives its catches to it; the Radios tab of a listening
//! receiver takes the catch of its radio and tunes there.
//!
//! Only a radio that a receiver has open is in the pool (a radio with no
//! receiver cannot listen). The others are shown as free.

use super::super::sdr::inventory::{self, RadioRow};
use rusty_air_sdr_core::SourceKind;
use rusty_air_sdr_scan::fastscan::{radio_for_source, radio_profile};
use rusty_air_sdr_scan::radiopool::{Catch, Dispatch, RadioCaps, RadioPool, RadioRole};
use std::collections::HashMap;
use std::sync::{Mutex, MutexGuard, OnceLock};

/// The board: the pool and the radios as found.
#[derive(Default)]
pub(super) struct Board {
    pub pool: RadioPool,
    /// The latest list (USB and in use).
    pub rows: Vec<RadioRow>,
    /// Pool id of each radio key.
    ids: HashMap<String, u64>,
    next: u64,
    /// The radios of the last USB scan.
    pub found_rtl: Vec<(u32, String)>,
    pub found_sdr: Vec<rusty_air_sdr_sdr::DeviceInfo>,
    /// Increments with each catch handed out (the listeners look for new
    /// tasks by it).
    pub seq: u64,
}

pub(super) fn board() -> MutexGuard<'static, Board> {
    board_cell().lock().unwrap_or_else(|e| e.into_inner())
}

#[cfg(not(test))]
fn board_cell() -> &'static Mutex<Board> {
    static B: OnceLock<Mutex<Board>> = OnceLock::new();
    B.get_or_init(Default::default)
}

/// Tests: one board for each test thread, so that tests that run at the
/// same time do not see the radios of each other.
#[cfg(test)]
fn board_cell() -> &'static Mutex<Board> {
    thread_local! {
        static B: OnceLock<&'static Mutex<Board>> = const { OnceLock::new() };
    }
    B.with(|b| *b.get_or_init(|| Box::leak(Box::default())))
}

/// The caps the pool plans with (C++ `radiosvm::capsOf`).
pub(super) fn caps_of(src: &SourceKind) -> RadioCaps {
    let p = radio_for_source(src);
    let p = if p.id == "bandsim" { radio_profile("generic") } else { p };
    RadioCaps {
        bandwidth_hz: p.rate_hz * p.usable_frac,
        hop_latency_ms: p.settle_s * 1e3,
        lo_hz: if p.min_hz > 0.0 { p.min_hz } else { 1e3 },
        hi_hz: if p.max_hz > 0.0 { p.max_hz } else { 6e9 },
    }
}

impl Board {
    /// The pool id of a radio key (made on first use).
    pub fn id_of(&mut self, key: &str) -> u64 {
        if let Some(id) = self.ids.get(key) {
            return *id;
        }
        self.next += 1;
        self.ids.insert(key.to_owned(), self.next);
        self.next
    }

    pub fn key_of_id(&self, id: u64) -> Option<&str> {
        self.ids.iter().find(|(_, v)| **v == id).map(|(k, _)| k.as_str())
    }

    /// Keep the pool in step with the radios that receivers use: new ones
    /// are added, gone ones removed.
    pub fn sync(&mut self, used: &[(u64, SourceKind, String, bool)]) {
        self.rows = inventory::rows(&self.found_rtl, &self.found_sdr, used);
        let in_use: Vec<(String, SourceKind)> = self.rows.iter().filter(|r| !r.users.is_empty()).map(|r| (r.key.clone(), r.source.clone())).collect();
        let want: Vec<u64> = in_use.iter().map(|(k, _)| self.id_of(k)).collect();
        let gone: Vec<u64> = self.pool.radios().iter().map(|r| r.id).filter(|id| !want.contains(id)).collect();
        for id in gone {
            self.pool.remove_radio(id);
        }
        for ((_, src), id) in in_use.iter().zip(want) {
            self.pool.add_radio(id, caps_of(src));
        }
    }

    /// The role of the radio with this key (None: not in the pool).
    pub fn role_of(&mut self, key: &str) -> Option<RadioRole> {
        let id = *self.ids.get(key)?;
        self.pool.find(id).map(|r| r.role)
    }

    /// The scanning receiver caught a signal. True when another radio
    /// took it (the hunt then goes on).
    pub fn hand_out(&mut self, freq_hz: f64, mode: &str, at_ms: i64) -> Dispatch {
        let data = rusty_air_sdr_modes::registry::lookup(mode).is_some_and(|d| !d.info.audio);
        let c = Catch { freq_hz, mode: mode.to_owned(), bandwidth_hz: 12_500.0, data_mode: data, priority: 0, at_ms };
        let d = self.pool.on_catch(c);
        if matches!(d, Dispatch::Assigned(_) | Dispatch::Parked(_)) {
            self.seq += 1;
        }
        d
    }

    /// More than one radio is in the pool (else the hunt works alone).
    pub fn several(&self) -> bool {
        self.pool.radios().iter().filter(|r| r.enabled).count() > 1
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_board_follows_the_receivers_and_hands_out_catches() {
        let mut b = Board::default();
        let rtl = SourceKind::RtlUsb { index: 0 };
        let hack = SourceKind::Device { driver: "hackrf".into(), args: "serial=1".into() };
        b.found_rtl = vec![(0, "RTL-SDR Blog V4".into()), (1, "RTL-SDR (free)".into())];
        b.sync(&[(1, rtl.clone(), String::new(), true), (2, hack.clone(), "HackRF One".into(), true)]);
        assert_eq!(b.rows.len(), 3);
        assert_eq!(b.pool.radios().len(), 2, "the free dongle is not in the pool");
        assert!(b.several());
        // the HackRF hops faster: it scans; the dongle listens
        assert_eq!(b.role_of("rtl|0"), Some(RadioRole::Listen));
        assert_eq!(b.role_of(&inventory::key_of(&hack).unwrap()), Some(RadioRole::Scan));
        assert_eq!(b.role_of("rtl|1"), None);
        let d = b.hand_out(446.00625e6, "nfm", 1);
        let rtl_id = b.id_of("rtl|0");
        assert_eq!(d, Dispatch::Assigned(rtl_id));
        assert_eq!(b.seq, 1);
        assert_eq!(b.key_of_id(rtl_id), Some("rtl|0"));
        // the HackRF receiver closes: the dongle scans alone
        b.sync(&[(1, rtl, String::new(), true)]);
        assert!(!b.several());
        assert_eq!(b.pool.radios().len(), 1);
    }
}
