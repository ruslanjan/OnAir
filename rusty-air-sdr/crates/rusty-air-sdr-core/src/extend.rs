// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What plugins add to the program (`docs/PLUGINS.md`): modes and rows of
//! the signal identifier. The plugin loader (`rusty-air-sdr-plugin`) puts them here
//! at the start of the program. The mode list (`rusty_air_sdr_modes::registry`) and
//! the identifier (`rusty_air_sdr_wide::sigid`) read them when they build their
//! tables, one time. Thus those crates do not depend on the plugin loader.
//!
//! The order is important: add first, then use the mode list. An item that
//! is added after the tables were built is refused (the function returns
//! false) and the plugin screen tells the user to start the program again.

use crate::ModeDef;
use std::sync::Mutex;

/// The names of the modulation classes that a signature can use.
pub const MODULATIONS: &[&str] = &[
    "carrier", "am", "fm", "fsk2", "fsk4", "gmsk", "bpsk", "qpsk", "pi4dqpsk", "psk8", "qam",
    "ofdm", "chirp", "pulse",
];

/// One row of the signal identifier from a plugin: how the signal looks.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SignatureDef {
    /// The name that Identify shows.
    pub name: String,
    /// The id of the mode that decodes the signal; empty when there is none.
    pub mode: String,
    /// The group of the signal ("Plugins", "Digital voice").
    pub family: String,
    /// The class the signal usually shows as (one of [`MODULATIONS`]).
    pub modulation: String,
    /// Other classes it can show as.
    pub also: Vec<String>,
    /// Symbol rates, Bd. For OFDM: useful symbol lengths in seconds.
    pub rates: Vec<f64>,
    /// Usual occupied widths (99 %), Hz.
    pub bandwidth: Vec<f64>,
    /// The outer FSK deviation, Hz (0: not FSK).
    pub deviation: f64,
    /// 0 continuous or bursty, 1 continuous, 2 bursty.
    pub duty: u8,
    /// The usual length of a burst, ms (0: not known).
    pub burst_ms: f64,
    /// The usual time from burst start to burst start, ms (0: not known).
    pub period_ms: f64,
    /// Frequency ranges (low, high), MHz; empty: all frequencies.
    pub bands: Vec<(f64, f64)>,
    /// One line that Identify shows with the candidate.
    pub note: String,
}

struct Shelf<T> {
    items: Vec<T>,
    taken: bool,
}

static MODES: Mutex<Shelf<ModeDef>> = Mutex::new(Shelf {
    items: Vec::new(),
    taken: false,
});
static SIGNATURES: Mutex<Shelf<SignatureDef>> = Mutex::new(Shelf {
    items: Vec::new(),
    taken: false,
});

fn add<T>(shelf: &Mutex<Shelf<T>>, items: Vec<T>) -> bool {
    let mut s = shelf.lock().unwrap_or_else(|e| e.into_inner());
    if s.taken {
        return false;
    }
    s.items.extend(items);
    true
}

fn take<T: Clone>(shelf: &Mutex<Shelf<T>>) -> Vec<T> {
    let mut s = shelf.lock().unwrap_or_else(|e| e.into_inner());
    s.taken = true;
    s.items.clone()
}

/// Adds modes to the mode list. False: the list was built before, the modes are not added.
pub fn add_modes(modes: Vec<ModeDef>) -> bool {
    add(&MODES, modes)
}

/// The added modes. The mode list calls this one time; later [`add_modes`] calls are refused.
pub fn take_modes() -> Vec<ModeDef> {
    take(&MODES)
}

/// Adds rows to the signal identifier. False: its table was built before, the rows are not added.
pub fn add_signatures(rows: Vec<SignatureDef>) -> bool {
    add(&SIGNATURES, rows)
}

/// The added rows. The identifier calls this one time; later [`add_signatures`] calls are refused.
pub fn take_signatures() -> Vec<SignatureDef> {
    take(&SIGNATURES)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn items_are_refused_after_the_table_was_built() {
        let shelf = Mutex::new(Shelf {
            items: Vec::new(),
            taken: false,
        });
        assert!(add(&shelf, vec![1, 2]));
        assert!(add(&shelf, vec![3]));
        assert_eq!(take(&shelf), [1, 2, 3]);
        assert!(!add(&shelf, vec![4]));
        assert_eq!(take(&shelf), [1, 2, 3]);
    }
}
