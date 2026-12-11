// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Known frequencies (N)" of the tuner panel (port of `freqdbKnownCombo` /
//! `freqForMode` of the C++ app): the entries of the built-in frequency
//! database for the mode on screen.
//!
//! The data files use the C++ mode keys. Most are the ids of the Rust
//! registry; [`ALIASES`] gives the others. The C++ "general" receiver had
//! one entry per demodulator; here an entry of "general" goes to the
//! analog mode that its note names (NFM, AM, USB, LSB, SSB, FM).

use crate::freqdb::{FreqEntry, builtin};

/// Data key -> the registry ids that show its entries.
pub const ALIASES: [(&str, &[&str]); 28] = [
    ("aero", &["inmarsat_aero"]),
    ("ant", &["ant_sensors"]),
    ("astro", &["radio_astronomy"]),
    ("cell", &["lte", "umts"]),
    ("cubesat", &["cubesat_telemetry"]),
    ("dect", &["dect_cordless_phones", "dect_nr"]),
    ("dpmr", &["dpmr_pmr446"]),
    ("dstar", &["d_star"]),
    ("elektro", &["elektro_l"]),
    ("goes", &["goes_hrit", "goes_grb", "goes_dcs"]),
    ("halow", &["wi_fi_halow_802_11ah"]),
    ("hdr", &["hd_radio"]),
    ("hell", &["hellschreiber"]),
    ("horus", &["horus_balloons"]),
    ("hrpt", &["hrpt_ahrpt", "fy_3_ahrpt"]),
    ("inmc", &["inmarsat_c"]),
    ("ism", &["ism_sensors"]),
    ("js8", &["js8call"]),
    ("loraaprs", &["lora_aprs"]),
    ("loraraw", &["lora_raw"]),
    ("meteor", &["meteor_m_lrpt"]),
    ("packet", &["aprs"]),
    ("psk", &["psk31"]),
    ("qo100", &["qo_100"]),
    ("same", &["noaa_weather_radio_same"]),
    ("sonde", &["radiosonde"]),
    ("time", &["time_signals"]),
    ("wefax", &["weather_fax"]),
];

/// The analog mode of a "general" entry, from the start of its note.
fn general_mode(e: &FreqEntry) -> Option<&'static str> {
    let n = e.notes.trim_start();
    let word: String = n
        .chars()
        .take_while(|c| c.is_ascii_alphanumeric())
        .collect();
    Some(match word.as_str() {
        "NFM" => "nfm",
        "AM" => "am",
        "USB" => "usb",
        "LSB" => "lsb",
        // the amateur rule: LSB below 10 MHz, USB above
        "SSB" if e.hz < 10_000_000 => "lsb",
        "SSB" => "usb",
        "FM" | "WFM" => "fm",
        _ => return None,
    })
}

/// True when `e` belongs to the registry mode `mode`.
pub fn entry_is_for(e: &FreqEntry, mode: &str) -> bool {
    if e.mode == mode {
        return true;
    }
    if e.mode == "general" {
        return general_mode(e) == Some(mode);
    }
    ALIASES
        .iter()
        .any(|(k, ids)| *k == e.mode && ids.contains(&mode))
}

/// The known frequencies of a registry mode, sorted by frequency.
pub fn known_for_mode(mode: &str) -> Vec<&'static FreqEntry> {
    let mut v: Vec<&FreqEntry> = builtin().iter().filter(|e| entry_is_for(e, mode)).collect();
    v.sort_by_key(|e| e.hz);
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn modes_get_their_frequencies() {
        let dmr = known_for_mode("dmr");
        assert!(!dmr.is_empty());
        assert!(dmr.iter().all(|e| e.mode == "dmr"));
        let nfm = known_for_mode("nfm");
        assert!(
            nfm.iter().any(|e| e.name.contains("PMR446")),
            "{}",
            nfm.len()
        );
        assert!(nfm.windows(2).all(|w| w[0].hz <= w[1].hz));
        assert!(known_for_mode("am").iter().any(|e| e.name.contains("CB")));
        // the channel presets of the C++ two-way radio and AM broadcast screens
        for hz in [
            446_006_250,
            446_093_750,
            446_193_750,
            462_562_500,
            467_562_500,
        ] {
            assert!(nfm.iter().any(|e| e.hz == hz), "nfm {hz}");
        }
        for hz in [
            462_550_000,
            462_675_000,
            151_820_000,
            154_570_000,
            52_525_000,
        ] {
            assert!(nfm.iter().any(|e| e.hz == hz), "nfm {hz}");
        }
        let am = known_for_mode("am");
        for hz in [531_000, 999_000, 1_368_000, 1_566_000, 6_050_000, 9_650_000] {
            assert!(am.iter().any(|e| e.hz == hz), "am {hz}");
        }
        assert_eq!(
            am.iter()
                .filter(|e| e.name.starts_with("Shortwave"))
                .count(),
            14
        );
        assert!(!known_for_mode("d_star").is_empty());
        assert!(!known_for_mode("time_signals").is_empty());
        assert!(known_for_mode("no-such-mode").is_empty());
        let ssb = known_for_mode("usb");
        assert!(ssb.iter().any(|e| e.hz == 144_300_000));
    }
}
