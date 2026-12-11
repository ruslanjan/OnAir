// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The SNR that each mode needs to decode, for the margin readout ("how
//! many dB to spare"). The numbers are measured with the receivers of this
//! program: `data/decode_thresholds.tsv` is written by the example
//! `decode_thresholds` of `rusty-air-sdr-cli`, which gives each mode's test signal
//! to its receiver in white noise and finds the lowest SNR at which half of
//! the decodes still come. They are thresholds for a clean signal in white
//! noise: a real signal with fading or interference needs more.
//!
//! The weak-signal modes decode in fixed time slots that the tool does not
//! keep. Those of [`SLOT_MEASURED`] have the threshold measured slot by slot
//! with the example `wsjt_sens` of `rusty-air-sdr-mode-wsjt`; those of
//! [`PUBLISHED`] have the one that their authors publish. A mode with no decode to count (it only makes sound, or it is
//! a meter or an analyser) has no threshold and [`threshold`] gives None.

use rusty_air_sdr_core::ModeId;
use std::collections::HashMap;
use std::sync::LazyLock;

/// What the threshold of a mode stands for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Basis {
    /// Half of the decodes of the test signal still come.
    Decodes,
    /// Half of the text of the test signal still comes.
    Text,
    /// The receiver still holds its lock.
    Lock,
    /// The threshold that the authors of the mode publish.
    Published,
}

/// The threshold of one mode.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Threshold {
    /// The SNR needed, dB, in the mode's bandwidth (`ModeInfo::bandwidth`).
    pub required_db: f32,
    /// What the receiver's own SNR estimate (`RxStatus::snr_db`) read at
    /// that point. The estimates of the receivers differ (some read the
    /// symbols, some the spectrum), so a margin from the receiver's SNR is
    /// taken against this number. None: the receiver gives no estimate, or
    /// one that does not follow the SNR, and no margin can come from it.
    pub receiver_db: Option<f32>,
    pub basis: Basis,
}

/// The weak-signal modes: the SNR in 2500 Hz at which they still decode.
/// FT8 is the number measured for RustyAirSDR (`rusty_air_sdr_prop::mode_snr`); JT4
/// is from the WSJT-X user guide ("Thresholds for decodability are around
/// ... -23 dB for JT4"). The receivers report their SNR in the same 2500 Hz.
pub const PUBLISHED: &[(&str, f32)] = &[("ft8", -21.0), ("jt4", -23.0)];

/// The weak-signal modes measured with `wsjt_sens`: the SNR in 2500 Hz at
/// which this program decodes half of the single transmissions in white
/// noise (JT65A, JT9, WSPR, Q65-60A, FST4-60; whole dB, rounded up). The
/// WSJT-X user guide gives -25 dB for JT65, -27 for JT9 and "as low as
/// -31" for WSPR.
pub const SLOT_MEASURED: &[(&str, f32)] = &[("jt65", -24.0), ("jt9", -26.0), ("wspr", -29.0), ("q65", -27.0), ("fst4", -26.0)];

const TABLE: &str = include_str!("../data/decode_thresholds.tsv");

static ALL: LazyLock<HashMap<&'static str, Threshold>> = LazyLock::new(|| {
    let mut map = HashMap::new();
    for (id, db) in PUBLISHED {
        map.insert(*id, Threshold { required_db: *db, receiver_db: Some(*db), basis: Basis::Published });
    }
    for (id, db) in SLOT_MEASURED {
        map.insert(*id, Threshold { required_db: *db, receiver_db: Some(*db), basis: Basis::Decodes });
    }
    map.extend(TABLE.lines().filter_map(parse_line));
    map
});

/// One line of the table: id, required dB, receiver SNR (or "-", "x"), rule.
fn parse_line(line: &'static str) -> Option<(&'static str, Threshold)> {
    if line.starts_with('#') {
        return None;
    }
    let mut f = line.split('\t');
    let id = f.next().filter(|s| !s.is_empty())?;
    let required_db: f32 = f.next()?.parse().ok().filter(|v: &f32| v.is_finite())?;
    let receiver_db = f.next()?.parse().ok().filter(|v: &f32| v.is_finite());
    let basis = match f.next()? {
        "decodes" | "count" => Basis::Decodes,
        "text" => Basis::Text,
        "lock" => Basis::Lock,
        _ => return None,
    };
    Some((id, Threshold { required_db, receiver_db, basis }))
}

/// The threshold of a mode, if one is known.
pub fn threshold(id: ModeId) -> Option<Threshold> {
    ALL.get(id.0).copied()
}

/// How many modes have a threshold.
pub fn count() -> usize {
    ALL.len()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_reads() {
        // every line of the table is a row or a comment
        let rows = TABLE.lines().filter(|l| !l.starts_with('#')).count();
        assert_eq!(rows, TABLE.lines().filter_map(parse_line).count());
        assert!(rows >= 100, "{rows} rows");
        for (id, t) in ALL.iter() {
            assert!((-35.0..30.0).contains(&t.required_db), "{id}: {t:?}");
        }
        assert_eq!(threshold(ModeId("ft8")).map(|t| (t.basis, t.receiver_db)), Some((Basis::Published, Some(-21.0))));
        assert_eq!(threshold(ModeId("fst4")).map(|t| (t.basis, t.receiver_db)), Some((Basis::Decodes, Some(-26.0))));
        assert!(threshold(ModeId("no such mode")).is_none());
        assert!(parse_line("x\t5\t-\tlock").is_some_and(|(_, t)| t.receiver_db.is_none() && t.basis == Basis::Lock));
        assert!(parse_line("x\t5\tx\tcount").is_some_and(|(_, t)| t.receiver_db.is_none() && t.basis == Basis::Decodes));
        assert!(parse_line("x\t5\t7.5\ttext").is_some_and(|(_, t)| t.receiver_db == Some(7.5) && t.basis == Basis::Text));
        assert!(parse_line("x\tnan\t-\tlock").is_none() && parse_line("x\t5").is_none());
    }

    #[cfg(feature = "digital-voice")]
    #[test]
    fn digital_voice_has_thresholds() {
        for id in ["dmr", "tetra", "p25"] {
            let t = threshold(ModeId(id)).unwrap_or_else(|| panic!("{id} has no threshold"));
            assert!((-5.0..=15.0).contains(&t.required_db), "{id}: {t:?}");
        }
    }
}
