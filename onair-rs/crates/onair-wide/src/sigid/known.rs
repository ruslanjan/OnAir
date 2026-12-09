// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The table of signals that the identifier knows (port of the C++
//! `sig_known.cpp`, `sig_known_gen.cpp`): one row per signal, what it
//! looks like. The rows are converted from the C++ source by a script.
//! [`signatures`] adds a row for each mode of `onair_modes::registry` that
//! no row covers (known only by its width and its usual frequency).

use super::Mod;
use onair_core::ModeId;
use std::sync::LazyLock;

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
                onair_modes::registry::lookup(s).map(|d| d.info.id)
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
            v.iter()
                .any(|s| s.k.mode_id == k.mode_id && (k.sub_id.is_empty() || s.k.sub_id == k.sub_id))
        };
        for k in HAND {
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
        for d in onair_modes::registry::all() {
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
                && let Some(m) = s.mode.and_then(onair_modes::registry::info)
            {
                s.def_mhz = m.default_frequency / 1e6;
            }
        }
        v
    });
    &T
}

// Converted from core/src/engine/sig_known.cpp and sig_known_gen.cpp by a script; do not edit by hand.
pub const HAND: &[Known] = &[
    Known { name: "DVB-T / T2", mode_id: "dvbt", sub_id: "", family: "Broadcast", mods: mb(Mod::Ofdm), module: Mod::Ofdm, rates: &[0.000112, 0.000224, 0.000448, 0.000896, 0.001792, 0.003584, 0.000128, 0.000256, 0.000512, 0.001024, 0.002048, 0.004096, 0.0001493, 0.0002987, 0.0005973, 0.0011947, 0.002389, 0.004779], bw: &[8270000.0, 7240000.0, 6200000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[174.0, 230.0, 470.0, 862.0], note: "OFDM, 6 / 7 / 8 MHz channel, 1k to 32k FFT", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "ATSC 1.0", mode_id: "atsc", sub_id: "", family: "Broadcast", mods: mb(Mod::Qam) | mb(Mod::Am) | mb(Mod::Psk8), module: Mod::Qam, rates: &[], bw: &[5550000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[54.0, 88.0, 174.0, 216.0, 470.0, 698.0], note: "8-VSB, 6 MHz channel, pilot carrier near the lower edge", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "ATSC 3.0", mode_id: "atsc3", sub_id: "", family: "Broadcast", mods: mb(Mod::Ofdm), module: Mod::Ofdm, rates: &[0.0013333, 0.0026667, 0.0053333], bw: &[5150000.0, 5550000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[174.0, 216.0, 470.0, 698.0], note: "OFDM, 6 MHz channel, bootstrap symbols", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "ISDB-T", mode_id: "isdbt", sub_id: "", family: "Broadcast", mods: mb(Mod::Ofdm), module: Mod::Ofdm, rates: &[0.000252, 0.000504, 0.001008], bw: &[5550000.0, 6500000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[470.0, 806.0], note: "OFDM, 13 segments, 6 / 7 / 8 MHz channel", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "DTMB", mode_id: "dtmb", sub_id: "", family: "Broadcast", mods: mb(Mod::Ofdm) | mb(Mod::Qam), module: Mod::Ofdm, rates: &[0.0005, 0.000555, 0.000625], bw: &[7560000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[470.0, 862.0], note: "OFDM 3780 carriers (or single carrier), 8 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "DVB-C", mode_id: "dvbc", sub_id: "", family: "Broadcast", mods: mb(Mod::Qam) | mb(Mod::Ofdm), module: Mod::Qam, rates: &[6875000.0, 6900000.0, 5217000.0], bw: &[7300000.0, 8000000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[110.0, 862.0], note: "16 to 256-QAM, 6.9 MBd, 8 MHz cable channel", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "DVB-S / S2", mode_id: "dvbs", sub_id: "", family: "Broadcast", mods: mb(Mod::Qpsk) | mb(Mod::Psk8), module: Mod::Qpsk, rates: &[], bw: &[5850000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[950.0, 2150.0, 10700.0, 12750.0], note: "QPSK / 8PSK, 1 to 45 MBd, roll-off 0.20 to 0.35", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Analog TV", mode_id: "atv", sub_id: "", family: "Broadcast", mods: mb(Mod::Am) | mb(Mod::Carrier) | mb(Mod::Pulse) | mb(Mod::Fm), module: Mod::Am, rates: &[15625.0], bw: &[6000000.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[47.0, 68.0, 174.0, 230.0, 470.0, 862.0], note: "vestigial sideband AM picture, 15.625 kHz lines, FM sound", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "MAC television", mode_id: "mac", sub_id: "", family: "Broadcast", mods: mb(Mod::Fm), module: Mod::Fm, rates: &[], bw: &[13000000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[10700.0, 12750.0], note: "wide FM satellite TV, packet sound", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "DAB / DAB+", mode_id: "dab", sub_id: "", family: "Broadcast", mods: mb(Mod::Ofdm), module: Mod::Ofdm, rates: &[0.001, 0.00025, 0.000125, 0.0005], bw: &[1530000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[174.0, 240.0, 1452.0, 1492.0], note: "OFDM, 1.536 MHz, Tu 1 ms (mode I)", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "FM broadcast", mode_id: "fm", sub_id: "", family: "Broadcast", mods: mb(Mod::Fm), module: Mod::Fm, rates: &[], bw: &[140000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[65.8, 74.0, 76.0, 108.0], note: "wide FM, 200 kHz, stereo pilot at 19 kHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "DRM", mode_id: "drm", sub_id: "", family: "Broadcast", mods: mb(Mod::Ofdm), module: Mod::Ofdm, rates: &[0.02133, 0.024, 0.01467, 0.00933], bw: &[9800.0, 4500.0, 18000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[0.1, 30.0], note: "OFDM, 4.5 to 20 kHz, Tu 9 to 24 ms", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "DRM+", mode_id: "drm", sub_id: "", family: "Broadcast", mods: mb(Mod::Ofdm), module: Mod::Ofdm, rates: &[0.00225], bw: &[96000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[47.0, 108.0], note: "OFDM, 96 kHz, Tu 2.25 ms", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "HD Radio", mode_id: "hdr", sub_id: "", family: "Broadcast", mods: mb(Mod::Gmsk) | mb(Mod::Ofdm) | mb(Mod::Fm) | mb(Mod::Carrier), module: Mod::Ofdm, rates: &[], bw: &[105000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[88.0, 108.0, 0.5, 1.7], note: "OFDM sidebands beside an FM or AM carrier", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "CDR", mode_id: "cdr", sub_id: "", family: "Broadcast", mods: mb(Mod::Ofdm), module: Mod::Ofdm, rates: &[], bw: &[96800.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[87.0, 108.0], note: "OFDM, 100 kHz, in the FM band", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "AM broadcast", mode_id: "general", sub_id: "am", family: "Broadcast", mods: mb(Mod::Am) | mb(Mod::Gmsk) | mb(Mod::Carrier), module: Mod::Am, rates: &[], bw: &[9000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[0.15, 30.0], note: "AM, 9 / 10 kHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "DMR", mode_id: "dmr", sub_id: "", family: "Digital voice", mods: mb(Mod::Fsk4), module: Mod::Fsk4, rates: &[4800.0], bw: &[7700.0], dev_outer: 1944.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::Dmr, bands: &[136.0, 174.0, 403.0, 470.0, 806.0, 870.0], note: "4FSK 4800 Bd, +-648 / +-1944 Hz, 12.5 kHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "P25 Phase 1", mode_id: "p25", sub_id: "", family: "Digital voice", mods: mb(Mod::Fsk4), module: Mod::Fsk4, rates: &[4800.0], bw: &[6600.0], dev_outer: 1800.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::P25, bands: &[136.0, 174.0, 380.0, 512.0, 764.0, 870.0], note: "C4FM 4800 Bd, +-600 / +-1800 Hz, 12.5 kHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "NXDN96", mode_id: "nxdn", sub_id: "", family: "Digital voice", mods: mb(Mod::Fsk4), module: Mod::Fsk4, rates: &[4800.0], bw: &[8500.0], dev_outer: 2400.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::Nxdn, bands: &[136.0, 174.0, 400.0, 520.0], note: "4FSK 4800 Bd, +-800 / +-2400 Hz, 12.5 kHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "NXDN48", mode_id: "nxdn", sub_id: "", family: "Digital voice", mods: mb(Mod::Fsk4), module: Mod::Fsk4, rates: &[2400.0], bw: &[4500.0], dev_outer: 1050.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::Nxdn, bands: &[136.0, 174.0, 400.0, 520.0], note: "4FSK 2400 Bd, +-350 / +-1050 Hz, 6.25 kHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "dPMR", mode_id: "dpmr", sub_id: "", family: "Digital voice", mods: mb(Mod::Fsk4), module: Mod::Fsk4, rates: &[2400.0], bw: &[4100.0], dev_outer: 1050.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::Dpmr, bands: &[136.0, 174.0, 400.0, 470.0], note: "4FSK 2400 Bd, +-350 / +-1050 Hz, 6.25 kHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "M17", mode_id: "m17", sub_id: "", family: "Digital voice", mods: mb(Mod::Fsk4), module: Mod::Fsk4, rates: &[4800.0], bw: &[9100.0], dev_outer: 2400.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[144.0, 148.0, 420.0, 450.0], note: "4FSK 4800 Bd, +-800 / +-2400 Hz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "D-STAR", mode_id: "dstar", sub_id: "", family: "Digital voice", mods: mb(Mod::Gmsk) | mb(Mod::Fsk2), module: Mod::Gmsk, rates: &[4800.0], bw: &[4900.0], dev_outer: 1200.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[144.0, 148.0, 420.0, 450.0, 1240.0, 1300.0], note: "GMSK 4800 Bd, 6.25 kHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "TETRA", mode_id: "tetra", sub_id: "", family: "Digital voice", mods: mb(Mod::Pi4Dqpsk) | mb(Mod::Qpsk) | mb(Mod::Qam), module: Mod::Pi4Dqpsk, rates: &[18000.0], bw: &[20900.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[380.0, 400.0, 410.0, 430.0, 450.0, 470.0, 870.0, 876.0, 915.0, 921.0], note: "pi/4-DQPSK 18 kBd, 25 kHz, continuous downlink", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "TETRAPOL", mode_id: "tetrapol", sub_id: "", family: "Digital voice", mods: mb(Mod::Gmsk) | mb(Mod::Fsk2) | mb(Mod::Fsk4), module: Mod::Gmsk, rates: &[8000.0], bw: &[7500.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[380.0, 400.0, 410.0, 430.0, 450.0, 470.0], note: "GMSK 8 kBd, 10 / 12.5 kHz, TDMA frames of 40 ms", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "DECT", mode_id: "dect", sub_id: "", family: "Digital voice", mods: mb(Mod::Gmsk) | mb(Mod::Fsk2) | mb(Mod::Ofdm) | mb(Mod::Pulse) | mb(Mod::Fm), module: Mod::Gmsk, rates: &[1152000.0], bw: &[1400000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.417, period_ms: 0.0, sync: Sync::None, bands: &[1880.0, 1900.0, 1920.0, 1930.0], note: "GFSK 1.152 MBd, 10 ms TDMA frame, 24 slots of 0.417 ms", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "GSM-R / GSM", mode_id: "gsmr", sub_id: "", family: "Cellular", mods: mb(Mod::Gmsk) | mb(Mod::Fsk2) | mb(Mod::Chirp), module: Mod::Gmsk, rates: &[270833.0], bw: &[245000.0], dev_outer: 67708.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[876.0, 880.0, 921.0, 960.0, 1805.0, 1880.0], note: "GMSK 270.833 kBd, 200 kHz, TDMA slots of 0.577 ms", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "ADS-B / Mode S", mode_id: "adsb", sub_id: "", family: "Aviation", mods: mb(Mod::Pulse) | mb(Mod::Am) | mb(Mod::Ofdm), module: Mod::Pulse, rates: &[1000000.0, 2000000.0], bw: &[2750000.0, 2600000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.12, period_ms: 0.0, sync: Sync::None, bands: &[1089.0, 1091.0], note: "PPM pulses 1 Mbit/s, 120 us messages on 1090 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Mode S uplink", mode_id: "uplink", sub_id: "", family: "Aviation", mods: mb(Mod::Pulse) | mb(Mod::Bpsk) | mb(Mod::Qam), module: Mod::Pulse, rates: &[1000000.0], bw: &[96000.0, 6000000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1029.0, 1031.0], note: "1030 MHz interrogations", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "UAT", mode_id: "uat", sub_id: "", family: "Aviation", mods: mb(Mod::Gmsk) | mb(Mod::Fsk2) | mb(Mod::Pulse), module: Mod::Fsk2, rates: &[1040000.0], bw: &[1200000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[977.0, 979.0], note: "CPFSK 1.041 MBd bursts on 978 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "ADS-L", mode_id: "adsl", sub_id: "", family: "Aviation", mods: mb(Mod::Gmsk) | mb(Mod::Fsk2) | mb(Mod::Ofdm) | mb(Mod::Pulse) | mb(Mod::Fm), module: Mod::Fsk2, rates: &[100000.0, 38400.0, 200000.0], bw: &[360000.0, 60000.0, 280000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[868.0, 869.7], note: "GFSK / GMSK bursts on 868.2, 868.4 and 869.525 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "FLARM", mode_id: "flarm", sub_id: "", family: "Aviation", mods: mb(Mod::Gmsk) | mb(Mod::Fsk2) | mb(Mod::Ofdm) | mb(Mod::Pulse) | mb(Mod::Fm), module: Mod::Fsk2, rates: &[100000.0], bw: &[360000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[868.0, 869.0], note: "GFSK 100 kBd bursts on 868 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "ACARS", mode_id: "acars", sub_id: "", family: "Aviation", mods: mb(Mod::Am) | mb(Mod::Pulse) | mb(Mod::Gmsk) | mb(Mod::Fsk2), module: Mod::Am, rates: &[2400.0, 4800.0], bw: &[5300.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[129.0, 137.0], note: "AM-MSK 2400 bit/s, bursts", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "VDL Mode 2", mode_id: "vdl2", sub_id: "", family: "Aviation", mods: mb(Mod::Psk8) | mb(Mod::Qpsk) | mb(Mod::Qam), module: Mod::Psk8, rates: &[10500.0], bw: &[12100.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[136.6, 137.0], note: "D8PSK 10.5 kBd, 25 kHz, bursts", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "VDL Mode 3", mode_id: "vdl3", sub_id: "", family: "Aviation", mods: mb(Mod::Psk8) | mb(Mod::Qpsk) | mb(Mod::Qam), module: Mod::Psk8, rates: &[10500.0], bw: &[12100.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[118.0, 137.0], note: "D8PSK 10.5 kBd, 25 kHz, TDMA bursts", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "CP16", mode_id: "cp16", sub_id: "", family: "Amateur digital", mods: mb(Mod::Pulse) | mb(Mod::Unknown), module: Mod::Pulse, rates: &[8.5], bw: &[300.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "16 on-off carriers 10 to 20 Hz apart: Chinese characters on a waterfall (CRAC)", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "VDL Mode 4", mode_id: "vdl4", sub_id: "", family: "Aviation", mods: mb(Mod::Gmsk) | mb(Mod::Fsk2) | mb(Mod::Ofdm) | mb(Mod::Pulse), module: Mod::Gmsk, rates: &[19200.0], bw: &[18800.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[118.0, 137.0], note: "GFSK 19.2 kBd, STDMA slots", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "HFDL", mode_id: "hfdl", sub_id: "", family: "Aviation", mods: mb(Mod::Bpsk) | mb(Mod::Qpsk) | mb(Mod::Psk8), module: Mod::Bpsk, rates: &[1800.0], bw: &[2130.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[2.8, 22.0], note: "PSK 1800 Bd, 2.4 kHz SSB channel", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "SSB voice", mode_id: "general", sub_id: "", family: "Analog voice", mods: mb(Mod::Pulse) | mb(Mod::Am) | mb(Mod::Qam) | mb(Mod::Fm) | mb(Mod::Carrier) | mb(Mod::Unknown) | mb(Mod::Bpsk) | mb(Mod::Fsk2) | mb(Mod::Gmsk), module: Mod::Am, rates: &[], bw: &[2400.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::Ssb, bands: &[1.8, 30.0, 50.0, 54.0, 144.0, 148.0, 420.0, 450.0], note: "single sideband speech: 2 to 3 kHz of one sideband, no carrier, syllabic envelope; the General receiver in USB / LSB", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "NFM voice", mode_id: "general", sub_id: "", family: "Analog voice", mods: mb(Mod::Fm), module: Mod::Fm, rates: &[], bw: &[9000.0, 5000.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[30.0, 50.0, 136.0, 174.0, 400.0, 470.0], note: "narrow FM speech, 12.5 / 25 kHz; the General receiver in NFM", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Airband voice", mode_id: "airband", sub_id: "", family: "Aviation", mods: mb(Mod::Am) | mb(Mod::Carrier) | mb(Mod::Pulse), module: Mod::Am, rates: &[], bw: &[6300.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[108.0, 137.0], note: "AM voice, 8.33 / 25 kHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "VOR", mode_id: "vorils", sub_id: "vor", family: "Aviation", mods: mb(Mod::Carrier) | mb(Mod::Am), module: Mod::Carrier, rates: &[], bw: &[250.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[108.0, 118.0], note: "AM carrier with 30 Hz and 9960 Hz FM subcarrier", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "ILS localizer", mode_id: "vorils", sub_id: "ils", family: "Aviation", mods: mb(Mod::Carrier) | mb(Mod::Am), module: Mod::Carrier, rates: &[], bw: &[320.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[108.1, 112.0, 329.0, 335.0], note: "AM carrier with 90 and 150 Hz tones", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "NDB", mode_id: "ndb", sub_id: "", family: "Aviation", mods: mb(Mod::Carrier) | mb(Mod::Am), module: Mod::Am, rates: &[], bw: &[840.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[0.19, 0.535], note: "keyed carrier or 400 / 1020 Hz tone", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Drone Remote ID", mode_id: "rid", sub_id: "", family: "Aviation", mods: mb(Mod::Ofdm) | mb(Mod::Pi4Dqpsk) | mb(Mod::Fsk2) | mb(Mod::Gmsk) | mb(Mod::Qam), module: Mod::Gmsk, rates: &[1000000.0], bw: &[13000000.0, 2000000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[2400.0, 2484.0, 5725.0, 5875.0], note: "Bluetooth LE advertising and Wi-Fi beacons", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "DJI DroneID", mode_id: "dji", sub_id: "", family: "Aviation", mods: mb(Mod::Ofdm), module: Mod::Ofdm, rates: &[6.667e-05], bw: &[9000000.0], dev_outer: 0.0, duty: 2, burst_ms: 1.0, period_ms: 0.0, sync: Sync::None, bands: &[2400.0, 2484.0, 5725.0, 5875.0], note: "OFDM bursts, 10 MHz, LTE-like", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "AIS", mode_id: "ais", sub_id: "", family: "Marine", mods: mb(Mod::Gmsk) | mb(Mod::Fsk2) | mb(Mod::Pulse), module: Mod::Gmsk, rates: &[9600.0], bw: &[9900.0], dev_outer: 2400.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::Ais, bands: &[156.0, 163.0], note: "GMSK 9600 Bd, 25 kHz, bursts", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "VDES", mode_id: "vdes", sub_id: "", family: "Marine", mods: mb(Mod::Qpsk) | mb(Mod::Pi4Dqpsk) | mb(Mod::Qam) | mb(Mod::Gmsk) | mb(Mod::Pulse), module: Mod::Qam, rates: &[], bw: &[93600.0, 50000.0, 100000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[157.0, 163.0], note: "VDE-TER pi/4-QPSK 25 to 100 kHz, ASM GMSK 9600", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "NAVTEX", mode_id: "marine", sub_id: "navtex", family: "Marine", mods: mb(Mod::Fsk2) | mb(Mod::Gmsk), module: Mod::Fsk2, rates: &[100.0], bw: &[360.0], dev_outer: 85.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[0.4, 0.6], note: "FSK 100 Bd, 170 Hz shift (SITOR-B)", tones: 2, tone_hz: 170.0, source: 0 },
    Known { name: "DSC", mode_id: "marine", sub_id: "dsc", family: "Marine", mods: mb(Mod::Fsk2) | mb(Mod::Gmsk), module: Mod::Fsk2, rates: &[100.0], bw: &[411.0], dev_outer: 85.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[2.1, 2.2, 156.5, 156.6], note: "FSK 100 Bd, 170 Hz shift", tones: 2, tone_hz: 170.0, source: 0 },
    Known { name: "Weather fax", mode_id: "marine", sub_id: "wefax", family: "Marine", mods: mb(Mod::Carrier) | mb(Mod::Fm), module: Mod::Carrier, rates: &[], bw: &[172.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[3.0, 30.0], note: "FM of a 1500 - 2300 Hz audio subcarrier, 120 lpm", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Inmarsat-C", mode_id: "inmc", sub_id: "", family: "Satellite", mods: mb(Mod::Bpsk) | mb(Mod::Qpsk), module: Mod::Bpsk, rates: &[1200.0], bw: &[1980.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1525.0, 1560.0], note: "BPSK 1200 Bd", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Inmarsat Aero", mode_id: "aero", sub_id: "", family: "Satellite", mods: mb(Mod::Bpsk) | mb(Mod::Qpsk) | mb(Mod::Gmsk), module: Mod::Bpsk, rates: &[600.0, 1200.0, 5250.0, 10500.0], bw: &[8700.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1525.0, 1560.0], note: "A/O-QPSK 600 to 10500 Bd", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Iridium", mode_id: "iridium", sub_id: "", family: "Satellite", mods: mb(Mod::Qpsk) | mb(Mod::Qam) | mb(Mod::Bpsk) | mb(Mod::Pi4Dqpsk) | mb(Mod::Fm), module: Mod::Qpsk, rates: &[25000.0, 12500.0], bw: &[29600.0], dev_outer: 0.0, duty: 2, burst_ms: 20.9, period_ms: 90.0, sync: Sync::None, bands: &[1616.0, 1626.5], note: "DE-QPSK 25 kBd bursts, 90 ms frame", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Globalstar", mode_id: "globalstar", sub_id: "", family: "Satellite", mods: mb(Mod::Pulse) | mb(Mod::Qam) | mb(Mod::Qpsk) | mb(Mod::Bpsk), module: Mod::Qam, rates: &[], bw: &[1440000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1610.0, 1627.0, 2483.0, 2500.0], note: "CDMA, 1.23 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Orbcomm", mode_id: "orbcomm", sub_id: "", family: "Satellite", mods: mb(Mod::Fsk2) | mb(Mod::Gmsk), module: Mod::Fsk2, rates: &[4800.0], bw: &[5700.0], dev_outer: 1900.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[137.0, 138.0], note: "SDPSK 4800 Bd downlink on 137 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Meteor-M LRPT", mode_id: "meteor", sub_id: "", family: "Satellite", mods: mb(Mod::Qpsk) | mb(Mod::Gmsk) | mb(Mod::Fsk2) | mb(Mod::Psk8), module: Mod::Qpsk, rates: &[72000.0, 80000.0, 144000.0], bw: &[96600.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[137.0, 138.0], note: "QPSK / OQPSK 72 or 80 kBd on 137.1 / 137.9 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "GOES HRIT/LRIT", mode_id: "goes", sub_id: "", family: "Satellite", mods: mb(Mod::Bpsk) | mb(Mod::Qpsk), module: Mod::Bpsk, rates: &[927000.0, 293883.0], bw: &[1180000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1691.0, 1695.0], note: "BPSK 927 kBd (HRIT) or 293.9 kBd (LRIT) near 1694 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "HRPT", mode_id: "hrpt", sub_id: "", family: "Satellite", mods: mb(Mod::Qpsk) | mb(Mod::Bpsk), module: Mod::Qpsk, rates: &[2330000.0, 665400.0], bw: &[3130000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1698.0, 1710.0], note: "BPSK 665 kBd (NOAA) or QPSK 2.33 MBd (MetOp AHRPT) near 1700 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Elektro-L LRIT", mode_id: "elektro", sub_id: "", family: "Satellite", mods: mb(Mod::Bpsk) | mb(Mod::Qpsk), module: Mod::Bpsk, rates: &[665400.0], bw: &[845000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1690.0, 1695.0], note: "BPSK 665.4 kBd near 1691 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "FengYun-4 LRIT", mode_id: "fy4lrit", sub_id: "", family: "Satellite", mods: mb(Mod::Qpsk), module: Mod::Qpsk, rates: &[90000.0, 120000.0], bw: &[112500.0, 150000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1695.0, 1699.0], note: "DVB-S2 QPSK 2/5 (FY-4A, 90 kBd) or 8/9 (FY-4B, 120 kBd) near 1697 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "FengYun-4A HRIT", mode_id: "fy4ahrit", sub_id: "", family: "Satellite", mods: mb(Mod::Qpsk), module: Mod::Qpsk, rates: &[1000000.0], bw: &[1250000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1677.0, 1681.0], note: "DVB-S2 QPSK 5/6, 1 MBd near 1679 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "FengYun-2 S-VISSR", mode_id: "fy2svissr", sub_id: "", family: "Satellite", mods: mb(Mod::Bpsk), module: Mod::Bpsk, rates: &[660000.0], bw: &[990000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1686.0, 1689.0], note: "BPSK 660 kBd (NRZ-M) near 1687.5 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "CubeSat telemetry", mode_id: "cubesat", sub_id: "", family: "Satellite", mods: mb(Mod::Fsk2) | mb(Mod::Fsk4) | mb(Mod::Gmsk), module: Mod::Fsk2, rates: &[1200.0, 4800.0, 9600.0], bw: &[9500.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[144.0, 146.0, 435.0, 438.0], note: "GFSK / AFSK 1200 to 9600 Bd amateur satellites", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "QO-100", mode_id: "qo100", sub_id: "", family: "Satellite", mods: mb(Mod::Qam) | mb(Mod::Qpsk) | mb(Mod::Ofdm) | mb(Mod::Am) | mb(Mod::Bpsk) | mb(Mod::Carrier) | mb(Mod::Fm), module: Mod::Qam, rates: &[], bw: &[1650000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[10489.0, 10499.0, 2400.0, 2401.0], note: "narrowband transponder, SSB / digital 2.7 kHz to 2 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "POCSAG", mode_id: "pager", sub_id: "pocsag", family: "Data and IoT", mods: mb(Mod::Fsk2) | mb(Mod::Gmsk) | mb(Mod::Chirp), module: Mod::Fsk2, rates: &[512.0, 1200.0, 2400.0], bw: &[10100.0], dev_outer: 4500.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::Pocsag, bands: &[25.0, 1000.0], note: "2FSK 512 / 1200 / 2400 Bd, +-4.5 kHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "FLEX", mode_id: "pager", sub_id: "flex", family: "Data and IoT", mods: mb(Mod::Fsk2) | mb(Mod::Fsk4), module: Mod::Fsk2, rates: &[1600.0, 3200.0, 6400.0], bw: &[11000.0], dev_outer: 4800.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[929.0, 932.0, 138.0, 174.0], note: "2/4FSK 1600 / 3200 Bd, +-4.8 kHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "APRS / packet", mode_id: "packet", sub_id: "", family: "Data and IoT", mods: mb(Mod::Fm) | mb(Mod::Fsk2) | mb(Mod::Fsk4) | mb(Mod::Am), module: Mod::Fm, rates: &[], bw: &[9000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[144.39, 144.8, 136.0, 174.0, 26.0, 30.0], note: "narrow FM, AFSK 1200 Bd (APRS, packet), G3RUH 9600", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "ISM sensors", mode_id: "ism", sub_id: "", family: "Data and IoT", mods: mb(Mod::Pulse) | mb(Mod::Fsk2) | mb(Mod::Am), module: Mod::Pulse, rates: &[], bw: &[17000.0, 90000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[433.05, 434.79, 868.0, 868.6, 902.0, 928.0], note: "OOK / FSK bursts of weather sensors, remotes, meters", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Same alerts", mode_id: "same", sub_id: "", family: "Data and IoT", mods: mb(Mod::Fsk2) | mb(Mod::Gmsk), module: Mod::Fsk2, rates: &[520.83, 3125.0], bw: &[8600.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[162.4, 162.55], note: "NOAA weather radio, SAME AFSK 520.83 Bd", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "LBJ railway", mode_id: "lbj", sub_id: "", family: "Data and IoT", mods: mb(Mod::Fm) | mb(Mod::Fsk2), module: Mod::Fm, rates: &[1200.0], bw: &[25000.0], dev_outer: 1200.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[821.0], note: "FM, 1200 bit/s FSK (Chinese railway)", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Multitone", mode_id: "multitone", sub_id: "", family: "Data and IoT", mods: mb(Mod::Carrier) | mb(Mod::Chirp) | mb(Mod::Am) | mb(Mod::Fm), module: Mod::Carrier, rates: &[], bw: &[5600.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "tone-sequence paging and selcall", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "ANT+", mode_id: "ant", sub_id: "", family: "Data and IoT", mods: mb(Mod::Gmsk) | mb(Mod::Fsk2) | mb(Mod::Pulse), module: Mod::Gmsk, rates: &[1000000.0], bw: &[1200000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[2457.0, 2458.0], note: "GFSK 1 Mbit/s, bursts, 2457 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Bluetooth LE", mode_id: "ble", sub_id: "", family: "Data and IoT", mods: mb(Mod::Gmsk) | mb(Mod::Fsk2) | mb(Mod::Ofdm) | mb(Mod::Pulse) | mb(Mod::Fm), module: Mod::Gmsk, rates: &[1000000.0, 2000000.0], bw: &[1040000.0], dev_outer: 250000.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[2400.0, 2484.0], note: "GFSK 1 Mbit/s, bursts", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Zigbee / 802.15.4", mode_id: "zigbee", sub_id: "", family: "Data and IoT", mods: mb(Mod::Fsk2) | mb(Mod::Gmsk) | mb(Mod::Qpsk) | mb(Mod::Pulse), module: Mod::Qpsk, rates: &[2000000.0, 1000000.0, 500000.0], bw: &[2200000.0], dev_outer: 0.0, duty: 2, burst_ms: 1.1, period_ms: 0.0, sync: Sync::None, bands: &[2405.0, 2480.0, 868.0, 915.0], note: "O-QPSK 2 MChip/s, 5 MHz channel", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Wi-Fi", mode_id: "wifi", sub_id: "", family: "Data and IoT", mods: mb(Mod::Ofdm) | mb(Mod::Qam) | mb(Mod::Fsk2) | mb(Mod::Pulse), module: Mod::Ofdm, rates: &[3.2e-06], bw: &[13800000.0, 17000000.0], dev_outer: 0.0, duty: 2, burst_ms: 1.0, period_ms: 0.0, sync: Sync::None, bands: &[2400.0, 2500.0, 5150.0, 5900.0, 5925.0, 7125.0], note: "OFDM bursts, 20 to 160 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Wi-Fi HaLow", mode_id: "halow", sub_id: "", family: "Data and IoT", mods: mb(Mod::Ofdm) | mb(Mod::Qam), module: Mod::Ofdm, rates: &[3.2e-05], bw: &[1940000.0, 1000000.0, 2000000.0], dev_outer: 0.0, duty: 2, burst_ms: 1.5, period_ms: 0.0, sync: Sync::None, bands: &[863.0, 928.0], note: "OFDM 1 / 2 / 4 MHz, sub-GHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Wi-SUN", mode_id: "wisun", sub_id: "", family: "Data and IoT", mods: mb(Mod::Fsk2) | mb(Mod::Qam) | mb(Mod::Gmsk) | mb(Mod::Pulse), module: Mod::Fsk2, rates: &[50000.0, 100000.0, 150000.0, 300000.0], bw: &[155000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[863.0, 870.0, 902.0, 928.0], note: "2FSK 50 to 300 kBd", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "LoRa", mode_id: "loraraw", sub_id: "", family: "Data and IoT", mods: mb(Mod::Chirp) | mb(Mod::Ofdm) | mb(Mod::Fm), module: Mod::Chirp, rates: &[], bw: &[125000.0, 250000.0, 500000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[433.0, 435.0, 863.0, 870.0, 902.0, 928.0], note: "chirp spread spectrum", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Meshtastic", mode_id: "mesh", sub_id: "meshtastic", family: "Data and IoT", mods: mb(Mod::Chirp), module: Mod::Chirp, rates: &[], bw: &[250000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[433.0, 435.0, 868.0, 870.0, 902.0, 928.0], note: "LoRa, long-fast preset 250 kHz SF11", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "MeshCore", mode_id: "mesh", sub_id: "meshcore", family: "Data and IoT", mods: mb(Mod::Chirp), module: Mod::Chirp, rates: &[], bw: &[62500.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[868.0, 870.0], note: "LoRa 62.5 kHz SF8", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "LoRa APRS", mode_id: "mesh", sub_id: "loraaprs", family: "Data and IoT", mods: mb(Mod::Chirp), module: Mod::Chirp, rates: &[], bw: &[125000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[433.7, 433.9], note: "LoRa 125 kHz SF12 on 433.775 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "MeshCom", mode_id: "mesh", sub_id: "meshcom", family: "Data and IoT", mods: mb(Mod::Fsk4) | mb(Mod::Fsk2) | mb(Mod::Gmsk), module: Mod::Fsk4, rates: &[], bw: &[248000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[433.0, 434.0], note: "GFSK / LoRa hybrid on 433.175 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "LoRaWAN", mode_id: "mesh", sub_id: "lorawan", family: "Data and IoT", mods: mb(Mod::Chirp), module: Mod::Chirp, rates: &[], bw: &[125000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[863.0, 870.0, 902.0, 928.0], note: "LoRa 125 kHz uplinks on the 868 MHz channels", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "LoRaWAN FSK", mode_id: "lorawanwide", sub_id: "", family: "Data and IoT", mods: mb(Mod::Fsk2) | mb(Mod::Gmsk) | mb(Mod::Pulse), module: Mod::Fsk2, rates: &[50000.0], bw: &[110000.0], dev_outer: 25000.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[868.7, 868.9, 924.7, 924.9], note: "GFSK 50 kbit/s, +-25 kHz, BT 1, bursts on 868.8 MHz (EU868 DR7)", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "LTE", mode_id: "cell", sub_id: "", family: "Cellular", mods: mb(Mod::Ofdm), module: Mod::Ofdm, rates: &[6.6667e-05], bw: &[1080000.0, 2700000.0, 4500000.0, 8850000.0, 13400000.0, 17900000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[700.0, 960.0, 1710.0, 2170.0, 2500.0, 2700.0], note: "OFDM, 15 kHz carriers, 1.4 to 20 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "NB-IoT", mode_id: "nbiot", sub_id: "", family: "Cellular", mods: mb(Mod::Ofdm), module: Mod::Ofdm, rates: &[6.6667e-05], bw: &[229000.0, 180000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[700.0, 960.0, 1710.0, 1880.0], note: "OFDM 180 kHz carrier, in-band or guard-band of LTE", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "5G NR", mode_id: "nr", sub_id: "", family: "Cellular", mods: mb(Mod::Ofdm), module: Mod::Ofdm, rates: &[3.333e-05, 6.667e-05], bw: &[4300000.0, 8900000.0, 17800000.0, 35600000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[700.0, 960.0, 1710.0, 2700.0, 3300.0, 4200.0], note: "OFDM, 30 / 15 kHz carriers", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "CW", mode_id: "cw", sub_id: "", family: "HF and utility", mods: mb(Mod::Carrier) | mb(Mod::Am) | mb(Mod::Pulse) | mb(Mod::Psk8) | mb(Mod::Fm), module: Mod::Carrier, rates: &[], bw: &[200.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "keyed carrier", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "RTTY", mode_id: "hfdig", sub_id: "rtty", family: "HF and utility", mods: mb(Mod::Fsk2) | mb(Mod::Gmsk), module: Mod::Fsk2, rates: &[45.45, 50.0, 75.0, 100.0], bw: &[350.0], dev_outer: 85.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "FSK 45.45 Bd, 170 Hz shift", tones: 2, tone_hz: 170.0, source: 0 },
    Known { name: "PSK31", mode_id: "psk", sub_id: "", family: "HF and utility", mods: mb(Mod::Bpsk) | mb(Mod::Pulse) | mb(Mod::Carrier), module: Mod::Bpsk, rates: &[31.25], bw: &[954.0, 62.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "BPSK 31.25 Bd, 62 Hz wide", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "SSTV", mode_id: "hfdig", sub_id: "sstv", family: "HF and utility", mods: mb(Mod::Fm) | mb(Mod::Carrier) | mb(Mod::Gmsk), module: Mod::Fm, rates: &[], bw: &[1300.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[3.7, 30.0, 144.5], note: "audio FM 1200 to 2300 Hz on SSB", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "FreeDV", mode_id: "hfdig", sub_id: "freedv", family: "HF and utility", mods: mb(Mod::Qam) | mb(Mod::Qpsk) | mb(Mod::Ofdm) | mb(Mod::Fm), module: Mod::Qam, rates: &[], bw: &[1160.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[3.5, 30.0], note: "OFDM voice, 1.25 kHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "FT8", mode_id: "hfdig", sub_id: "ft8", family: "HF and utility", mods: mb(Mod::Qam) | mb(Mod::Pulse) | mb(Mod::Fm) | mb(Mod::Am), module: Mod::Qam, rates: &[6.25], bw: &[2370.0, 50.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0, 50.0, 52.0, 144.0, 146.0], note: "8-GFSK, 6.25 Bd, 50 Hz wide, 15 s slots", tones: 8, tone_hz: 6.25, source: 0 },
    Known { name: "FT4", mode_id: "hfdig", sub_id: "ft4", family: "HF and utility", mods: mb(Mod::Am) | mb(Mod::Pulse) | mb(Mod::Qam) | mb(Mod::Fm), module: Mod::Am, rates: &[20.83], bw: &[2050.0, 90.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "4-GFSK, 20.83 Bd, 83 Hz wide, 7.5 s slots", tones: 4, tone_hz: 20.833, source: 0 },
    Known { name: "FT2", mode_id: "hfdig", sub_id: "ft2", family: "HF and utility", mods: mb(Mod::Qam) | mb(Mod::Pulse) | mb(Mod::Am) | mb(Mod::Fm), module: Mod::Qam, rates: &[41.67], bw: &[1650.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "4-GFSK, 41.67 Bd, 3.8 s slots", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "WSPR", mode_id: "hfdig", sub_id: "wspr", family: "HF and utility", mods: mb(Mod::Pulse) | mb(Mod::Fm) | mb(Mod::Carrier) | mb(Mod::Am), module: Mod::Pulse, rates: &[1.4648], bw: &[270.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[0.4742, 0.4743, 1.8366, 1.8367, 3.5686, 3.5687, 7.0386, 7.0387, 10.1387, 14.0956], note: "4-FSK 1.4648 Bd, 6 Hz wide, 2 minute slots", tones: 4, tone_hz: 1.4648, source: 0 },
    Known { name: "JT65", mode_id: "hfdig", sub_id: "jt65", family: "HF and utility", mods: mb(Mod::Pulse) | mb(Mod::Fm) | mb(Mod::Am) | mb(Mod::Qam), module: Mod::Pulse, rates: &[2.69], bw: &[1400.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "65-FSK 2.69 Bd, 177 Hz wide, 1 minute slots", tones: 65, tone_hz: 2.69, source: 0 },
    Known { name: "JT9", mode_id: "hfdig", sub_id: "jt9", family: "HF and utility", mods: mb(Mod::Pulse) | mb(Mod::Fm) | mb(Mod::Am) | mb(Mod::Qam), module: Mod::Pulse, rates: &[1.736], bw: &[1400.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "9-FSK 1.736 Bd, 15.6 Hz wide, 1 minute slots", tones: 9, tone_hz: 1.736, source: 0 },
    Known { name: "Q65", mode_id: "hfdig", sub_id: "q65", family: "HF and utility", mods: mb(Mod::Pulse) | mb(Mod::Fm) | mb(Mod::Am) | mb(Mod::Qam), module: Mod::Pulse, rates: &[], bw: &[1700.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0, 144.0, 146.0], note: "65-FSK, 15 / 30 / 60 s slots", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "FST4", mode_id: "hfdig", sub_id: "fst4", family: "HF and utility", mods: mb(Mod::Pulse) | mb(Mod::Fm) | mb(Mod::Am) | mb(Mod::Qam), module: Mod::Pulse, rates: &[], bw: &[1980.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[0.136, 30.0], note: "4-GFSK, 15 to 1800 s slots", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "MSK144", mode_id: "hfdig", sub_id: "msk144", family: "HF and utility", mods: mb(Mod::Gmsk) | mb(Mod::Fsk2), module: Mod::Gmsk, rates: &[2000.0], bw: &[2350.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[50.0, 52.0, 144.0, 146.0], note: "MSK 2000 Bd meteor scatter bursts", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "HamDRM", mode_id: "hfdig", sub_id: "hamdrm", family: "HF and utility", mods: mb(Mod::Ofdm) | mb(Mod::Qam) | mb(Mod::Pulse), module: Mod::Ofdm, rates: &[], bw: &[2520.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[3.5, 30.0], note: "DRM in 2.5 kHz for digital SSTV", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Olivia", mode_id: "hfdig", sub_id: "olivia", family: "HF and utility", mods: mb(Mod::Fm) | mb(Mod::Qam) | mb(Mod::Ofdm), module: Mod::Fm, rates: &[], bw: &[1040.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "32-tone MFSK 31.25 Bd, 1 kHz", tones: 32, tone_hz: 31.25, source: 0 },
    Known { name: "Contestia", mode_id: "hfdig", sub_id: "contestia", family: "HF and utility", mods: mb(Mod::Fm) | mb(Mod::Qam) | mb(Mod::Ofdm), module: Mod::Fm, rates: &[], bw: &[990.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "MFSK, Olivia family", tones: 32, tone_hz: 31.25, source: 0 },
    Known { name: "MFSK", mode_id: "hfdig", sub_id: "mfsk", family: "HF and utility", mods: mb(Mod::Fm) | mb(Mod::Gmsk) | mb(Mod::Qam), module: Mod::Gmsk, rates: &[15.625], bw: &[322.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "16-tone MFSK 15.625 Bd", tones: 16, tone_hz: 15.625, source: 0 },
    Known { name: "THOR", mode_id: "hfdig", sub_id: "thor", family: "HF and utility", mods: mb(Mod::Fm) | mb(Mod::Gmsk) | mb(Mod::Qam), module: Mod::Fm, rates: &[], bw: &[364.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "incremental MFSK with FEC", tones: 18, tone_hz: 15.625, source: 0 },
    Known { name: "DominoEX", mode_id: "hfdig", sub_id: "dominoex", family: "HF and utility", mods: mb(Mod::Fm) | mb(Mod::Gmsk) | mb(Mod::Qam), module: Mod::Fm, rates: &[], bw: &[299.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "IFK+ MFSK 18 tones", tones: 18, tone_hz: 15.625, source: 0 },
    Known { name: "Hellschreiber", mode_id: "hfdig", sub_id: "hell", family: "HF and utility", mods: mb(Mod::Qam) | mb(Mod::Pulse) | mb(Mod::Am) | mb(Mod::Carrier), module: Mod::Pulse, rates: &[122.5], bw: &[438.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "keyed carrier 122.5 Bd (Feld Hell)", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "JS8Call", mode_id: "js8", sub_id: "", family: "HF and utility", mods: mb(Mod::Fm) | mb(Mod::Pulse) | mb(Mod::Carrier) | mb(Mod::Am), module: Mod::Fm, rates: &[6.25], bw: &[184.0, 50.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.8, 30.0], note: "8-GFSK, 15 s slots", tones: 8, tone_hz: 6.25, source: 0 },
    Known { name: "ROS", mode_id: "general", sub_id: "", family: "HF and utility", mods: mb(Mod::Fm) | mb(Mod::Qam) | mb(Mod::Gmsk) | mb(Mod::Fsk2) | mb(Mod::Fsk4) | mb(Mod::Pulse) | mb(Mod::Am) | mb(Mod::Carrier) | mb(Mod::Ofdm), module: Mod::Fm, rates: &[], bw: &[2250.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::Ros, bands: &[1.8, 30.0, 50.0, 54.0, 144.0, 146.0], note: "single-tone MFSK on a ~15.6 Hz grid, about 2.25 kHz, 4 / 8 / 16 Bd; identification only (ROS is proprietary)", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "ALE", mode_id: "ale", sub_id: "", family: "HF and utility", mods: mb(Mod::Fsk4) | mb(Mod::Fsk2) | mb(Mod::Psk8) | mb(Mod::Fm), module: Mod::Psk8, rates: &[125.0], bw: &[2000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[2.0, 30.0], note: "8-FSK 125 Bd (MIL-STD-188-141)", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "HF beacons", mode_id: "hfbeacon", sub_id: "", family: "HF and utility", mods: mb(Mod::Carrier) | mb(Mod::Pulse) | mb(Mod::Am), module: Mod::Carrier, rates: &[], bw: &[200.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[14.1, 14.11, 18.11, 18.12, 21.15, 21.16, 24.93, 24.94, 28.2, 28.3], note: "NCDXF/IARU beacons, 100 W to 1 W in 10 s slots", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "CODAR", mode_id: "codar", sub_id: "", family: "HF and utility", mods: mb(Mod::Chirp) | mb(Mod::Fsk4) | mb(Mod::Fm) | mb(Mod::Qam), module: Mod::Chirp, rates: &[], bw: &[49800.0, 25000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[4.4, 5.4, 12.0, 14.0, 24.0, 27.0, 41.0, 43.0], note: "FMCW sweep, ocean radar", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Time signals", mode_id: "time", sub_id: "", family: "HF and utility", mods: mb(Mod::Carrier) | mb(Mod::Am), module: Mod::Carrier, rates: &[], bw: &[40.0], dev_outer: 0.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[0.06, 0.078, 2.5, 25.0], note: "WWV, DCF77, MSF, JJY seconds markers", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Ionosonde", mode_id: "iono", sub_id: "", family: "HF and utility", mods: mb(Mod::Chirp) | mb(Mod::Carrier), module: Mod::Chirp, rates: &[], bw: &[25000.0, 15000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1.0, 30.0], note: "chirp sounders", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Datawell buoy", mode_id: "datawell", sub_id: "", family: "Marine", mods: mb(Mod::Gmsk) | mb(Mod::Fsk2) | mb(Mod::Carrier), module: Mod::Fsk2, rates: &[246.0], bw: &[229.0], dev_outer: 65.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[27.9, 28.0, 29.5, 30.0, 433.0, 434.0], note: "HF buoy link FSK ~250 Bd, 65 Hz shift", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Horus Binary", mode_id: "horus", sub_id: "", family: "Instruments", mods: mb(Mod::Fsk4), module: Mod::Fsk4, rates: &[100.0], bw: &[1000.0], dev_outer: 405.0, duty: 0, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[431.0, 438.0], note: "4FSK 100 Bd, 270 Hz tone spacing, amateur balloons on 70 cm", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Radiosonde", mode_id: "sonde", sub_id: "", family: "Instruments", mods: mb(Mod::Fsk2) | mb(Mod::Gmsk), module: Mod::Fsk2, rates: &[4800.0, 2500.0, 1200.0], bw: &[7900.0], dev_outer: 2100.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[400.0, 406.0], note: "2FSK 4800 Bd (RS41) and others, 400-406 MHz", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Weather radio / wideband", mode_id: "wb", sub_id: "", family: "Instruments", mods: mb(Mod::Fm) | mb(Mod::Carrier), module: Mod::Fm, rates: &[], bw: &[20000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[162.4, 162.55], note: "wideband measurement", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "Radio astronomy", mode_id: "astro", sub_id: "", family: "Instruments", mods: mb(Mod::Noise), module: Mod::Noise, rates: &[], bw: &[], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1420.0, 1421.0], note: "hydrogen line, below the noise floor", tones: 0, tone_hz: 0.0, source: 0 },
    Known { name: "GNSS", mode_id: "gnss", sub_id: "", family: "Instruments", mods: mb(Mod::Noise), module: Mod::Noise, rates: &[1023000.0], bw: &[2000000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[1164.0, 1610.0], note: "CDMA below the noise floor", tones: 0, tone_hz: 0.0, source: 0 },
];
pub const MEASURED: &[Known] = &[
    Known { name: "e-Czas (225 kHz, Poland)", mode_id: "eczas", sub_id: "", family: "Other modes", mods: mb(Mod::Carrier), module: Mod::Carrier, rates: &[], bw: &[43.13], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: carrier, 43 Hz wide, continuous", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "Wireless M-Bus (meters)", mode_id: "wmbus", sub_id: "", family: "Other modes", mods: mb(Mod::Fsk2), module: Mod::Fsk2, rates: &[32767.0], bw: &[113000.0], dev_outer: 33192.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: 2FSK, 32.77 kBd, +-33192 Hz, 113 kHz wide, bursts (6 % on, 24 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "Tone decoders (CTCSS, DCS, DTMF, selcall)", mode_id: "tones", sub_id: "", family: "Other modes", mods: mb(Mod::Gmsk), module: Mod::Gmsk, rates: &[246.0], bw: &[1573.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: GMSK / MSK, 246 Bd, 1.57 kHz wide, continuous", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "COSPAS-SARSAT 406 MHz", mode_id: "sarsat", sub_id: "", family: "Other modes", mods: mb(Mod::Fsk2), module: Mod::Fsk2, rates: &[800.0], bw: &[4383.0], dev_outer: 555.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: 2FSK, 800 Bd, +-555 Hz, 4.38 kHz wide, bursts (21 % on, 418 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "MT63", mode_id: "mt63", sub_id: "", family: "Other modes", mods: mb(Mod::Pulse), module: Mod::Pulse, rates: &[], bw: &[1052.0], dev_outer: 0.0, duty: 2, burst_ms: 1.61, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: pulses (OOK / PPM), 1.05 kHz wide, bursts (55 % on, 1.61 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "Z-Wave", mode_id: "zwave", sub_id: "", family: "Other modes", mods: mb(Mod::Fsk4), module: Mod::Fsk4, rates: &[19200.0], bw: &[92300.0], dev_outer: 30991.0, duty: 2, burst_ms: 5.55, period_ms: 45.4, sync: Sync::None, bands: &[], note: "measured on its test signal: 4FSK, 19.2 kBd, +-9057 / +-30991 Hz, 92.3 kHz wide, bursts (24 % on, 5.55 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "FPV video (analog)", mode_id: "fpv", sub_id: "", family: "Other modes", mods: mb(Mod::Gmsk), module: Mod::Gmsk, rates: &[500000.0], bw: &[16430000.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: GMSK / MSK, 500 kBd, 16.4 MHz wide, continuous", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "Meteor scatter", mode_id: "mscatter", sub_id: "", family: "Other modes", mods: mb(Mod::Carrier), module: Mod::Carrier, rates: &[], bw: &[173.5], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: carrier, 174 Hz wide, continuous", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "AM stereo (C-QUAM)", mode_id: "cquam", sub_id: "", family: "Other modes", mods: mb(Mod::Am), module: Mod::Am, rates: &[], bw: &[1452.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: AM, 1.45 kHz wide, continuous", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "FSQ", mode_id: "fsq", sub_id: "", family: "Other modes", mods: mb(Mod::Carrier), module: Mod::Carrier, rates: &[], bw: &[177.5], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: carrier, 177 Hz wide, bursts (38 % on, 545 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "IFKP", mode_id: "ifkp", sub_id: "", family: "Other modes", mods: mb(Mod::Gmsk), module: Mod::Gmsk, rates: &[], bw: &[402.9], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: GMSK / MSK, 403 Hz wide, bursts (38 % on, 558 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "KAAL", mode_id: "kaal", sub_id: "", family: "Other modes", mods: mb(Mod::Ofdm), module: Mod::Ofdm, rates: &[0.02], bw: &[9599.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: OFDM, Tu 2e+04 us, guard 1/77, 9.6 kHz wide, continuous", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "KAVB", mode_id: "kavb", sub_id: "", family: "Other modes", mods: mb(Mod::Pulse), module: Mod::Pulse, rates: &[700000.0], bw: &[768300.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: pulses (OOK / PPM), 700 kBd, 768 kHz wide, continuous", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "KAPP", mode_id: "kapp", sub_id: "", family: "Other modes", mods: mb(Mod::Qam), module: Mod::Qam, rates: &[80000.0], bw: &[87710.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: QAM, 80 kBd, 87.7 kHz wide, bursts (1 % on, 26.9 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "KAFT", mode_id: "kaft", sub_id: "", family: "Other modes", mods: mb(Mod::Fm), module: Mod::Fm, rates: &[80000.0], bw: &[176800.0], dev_outer: 0.0, duty: 2, burst_ms: 29.6, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: FM, 80 kBd, 177 kHz wide, bursts (24 % on, 29.6 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "KAIT", mode_id: "kait", sub_id: "", family: "Other modes", mods: mb(Mod::Bpsk), module: Mod::Bpsk, rates: &[158000.0], bw: &[170100.0], dev_outer: 0.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: BPSK, 158 kBd, 170 kHz wide, continuous", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "ARDOP", mode_id: "ardop", sub_id: "", family: "Other modes", mods: mb(Mod::Fsk4), module: Mod::Fsk4, rates: &[149.92], bw: &[320.8], dev_outer: 75.0, duty: 2, burst_ms: 18.2, period_ms: 20.0, sync: Sync::None, bands: &[], note: "measured on its test signal: 4FSK, 150 Bd, +-25 / +-75 Hz, 321 Hz wide, bursts (86 % on, 18.2 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "GOES DCS", mode_id: "goesdcs", sub_id: "", family: "Other modes", mods: mb(Mod::Carrier), module: Mod::Carrier, rates: &[], bw: &[87.57], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: carrier, 88 Hz wide, bursts (29 % on, 539 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "Mode A/C", mode_id: "modeac", sub_id: "", family: "Other modes", mods: mb(Mod::Pulse), module: Mod::Pulse, rates: &[], bw: &[2931000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.124, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: pulses (OOK / PPM), 2.93 MHz wide, bursts (1 % on, 0.124 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "BLE tracker detector", mode_id: "bletracker", sub_id: "", family: "Other modes", mods: mb(Mod::Qam), module: Mod::Qam, rates: &[332040.0], bw: &[1031000.0], dev_outer: 0.0, duty: 2, burst_ms: 0.262, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: QAM, 332 kBd, 1.03 MHz wide, bursts (5 % on, 0.262 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "TV sat beacon decoder", mode_id: "satbeacon", sub_id: "", family: "Other modes", mods: mb(Mod::Fsk2), module: Mod::Fsk2, rates: &[48000.0], bw: &[196800.0], dev_outer: 42278.0, duty: 1, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: 2FSK, 48 kBd, +-42278 Hz, 197 kHz wide, continuous", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "KLW", mode_id: "klw", sub_id: "", family: "Other modes", mods: mb(Mod::Fsk2), module: Mod::Fsk2, rates: &[2400.0], bw: &[7583.0], dev_outer: 1838.0, duty: 2, burst_ms: 420.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: 2FSK, 2400 Bd, +-1838 Hz, 7.58 kHz wide, bursts (58 % on, 420 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "TDCS", mode_id: "tdcs", sub_id: "", family: "Other modes", mods: mb(Mod::Fsk2), module: Mod::Fsk2, rates: &[2400.0], bw: &[7584.0], dev_outer: 1776.0, duty: 2, burst_ms: 557.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: 2FSK, 2400 Bd, +-1776 Hz, 7.58 kHz wide, bursts (70 % on, 557 ms)", tones: 0, tone_hz: 0.0, source: 1 },
    Known { name: "JT4", mode_id: "hfdig", sub_id: "jt4", family: "Other modes", mods: mb(Mod::Pulse), module: Mod::Pulse, rates: &[1191.3], bw: &[1392.0], dev_outer: 0.0, duty: 2, burst_ms: 0.0, period_ms: 0.0, sync: Sync::None, bands: &[], note: "measured on its test signal: pulses (OOK / PPM), 1191 Bd, 1.39 kHz wide, bursts (66 % on, 977 ms)", tones: 0, tone_hz: 0.0, source: 1 },
];
