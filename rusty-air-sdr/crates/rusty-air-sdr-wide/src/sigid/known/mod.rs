// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The table of signals that the identifier knows (port of the C++
//! `sig_known.cpp`, `sig_known_gen.cpp`): one row per signal, what it
//! looks like. The rows are converted from the C++ source by a script.
//! [`signatures`] adds a row for each mode of `rusty_air_sdr_modes::registry` that
//! no row covers (known only by its width and its usual frequency).

use super::Mod;
use rusty_air_sdr_core::ModeId;
use std::sync::LazyLock;

mod extra;
mod measured;
mod plugin;

pub use extra::EXTRA;
pub use measured::MEASURED;

/// A frame sync that the identifier can look for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sync {
    None,
    Dmr,
    P25,
    Nxdn,
    Dpmr,
    Pocsag,
    Ais,
    /// The ROS tone grid (not ported: the rows with it are never proposed).
    Ros,
    /// The speech envelope of single sideband voice.
    Ssb,
}

/// A modulation class in a mask.
pub const fn mb(m: Mod) -> u32 {
    1 << m as u32
}

/// One row of the table.
#[derive(Debug, Clone, Copy)]
pub struct Known {
    pub name: &'static str,
    /// The C++ mode id ("pager", "packet"); see [`Known::mode`] for the Rust one.
    pub mode_id: &'static str,
    pub sub_id: &'static str,
    /// The group of the accuracy table ("Digital voice", "Aviation").
    pub family: &'static str,
    /// The classes the signal may show as.
    pub mods: u32,
    /// The class it should show as.
    pub module: Mod,
    /// Symbol rates; OFDM: useful symbol lengths in seconds.
    pub rates: &'static [f64],
    /// Usual occupied widths (99 %), Hz; for AM / FM / carriers an upper limit.
    pub bw: &'static [f64],
    /// FSK outer deviation, Hz (0: not FSK).
    pub dev_outer: f64,
    /// 0 either, 1 continuous, 2 bursty.
    pub duty: u8,
    pub burst_ms: f64,
    pub period_ms: f64,
    pub sync: Sync,
    /// MHz (low, high) pairs; empty: anywhere.
    pub bands: &'static [f64],
    pub note: &'static str,
    /// MFSK: the number of tones and their spacing.
    pub tones: u32,
    pub tone_hz: f64,
    /// 0 hand-written, 1 measured on the test signal, 2 from the mode list only.
    pub source: u8,
}

/// A row with the registry data of a mode without a row of its own.
#[derive(Debug, Clone)]
pub struct Signature {
    pub k: Known,
    /// The Rust mode that decodes it, if there is one.
    pub mode: Option<ModeId>,
    /// The usual frequency, MHz (0: not known).
    pub def_mhz: f64,
}

impl Known {
    /// The Rust mode that decodes this signal: the sub-mode id, then the
    /// mode id, looked up in the registry (ids and names, any letter case).
    pub fn mode(&self) -> Option<ModeId> {
        let look = |s: &str| {
            if s.is_empty() {
                None
            } else {
                rusty_air_sdr_modes::registry::lookup(s).map(|d| d.info.id)
            }
        };
        look(self.sub_id)
            .or_else(|| look(self.mode_id))
            .or_else(|| look(self.name))
    }
}

/// The whole table: the hand-written rows, the measured rows of signals
/// without a hand-written one, and a row from the registry for every mode
/// that neither covers. Built once.
pub fn signatures() -> &'static [Signature] {
    static T: LazyLock<Vec<Signature>> = LazyLock::new(|| {
        let mut v: Vec<Signature> = Vec::new();
        let covered = |v: &[Signature], k: &Known| {
            v.iter().any(|s| {
                s.k.mode_id == k.mode_id && (k.sub_id.is_empty() || s.k.sub_id == k.sub_id)
            })
        };
        for k in HAND.iter().chain(EXTRA) {
            v.push(Signature {
                k: *k,
                mode: k.mode(),
                def_mhz: 0.0,
            });
        }
        for k in MEASURED {
            if !covered(&v, k) {
                v.push(Signature {
                    k: *k,
                    mode: k.mode(),
                    def_mhz: 0.0,
                });
            }
        }
        // the rows of the plugins (docs/PLUGINS.md); they are scored as the hand-written rows
        for d in rusty_air_sdr_core::extend::take_signatures() {
            let k = plugin::known(&d);
            v.push(Signature {
                k,
                mode: k.mode(),
                def_mhz: 0.0,
            });
        }
        for d in rusty_air_sdr_modes::registry::all() {
            let i = &d.info;
            if v.iter().any(|s| s.mode == Some(i.id)) {
                continue;
            }
            v.push(Signature {
                k: Known {
                    name: i.name,
                    mode_id: i.id.0,
                    sub_id: "",
                    family: "Other modes",
                    mods: 0,
                    module: Mod::Unknown,
                    rates: &[],
                    bw: &[],
                    dev_outer: 0.0,
                    duty: 0,
                    burst_ms: 0.0,
                    period_ms: 0.0,
                    sync: Sync::None,
                    bands: &[],
                    note: "from the mode list: no signature measured for it yet",
                    tones: 0,
                    tone_hz: 0.0,
                    source: 2,
                },
                mode: Some(i.id),
                def_mhz: i.default_frequency / 1e6,
            });
        }
        // rows without bands: the mode's usual frequency is their prior
        for s in &mut v {
            if s.k.bands.is_empty()
                && s.def_mhz <= 0.0
                && let Some(m) = s.mode.and_then(rusty_air_sdr_modes::registry::info)
            {
                s.def_mhz = m.default_frequency / 1e6;
            }
        }
        v
    });
    &T
}

// Converted from core/src/engine/sig_known.cpp and sig_known_gen.cpp by a script; do not edit by hand.
pub const HAND: &[Known] = include!("hand.in");
