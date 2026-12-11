// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The safety rules of every transmission (port of `core/src/ham/ham_safety.cpp`, the gate of `ham.cpp`
//! and the timeout of `tx_control.cpp`).
//!
//! The rules are stricter than in the C++ app, where most of them were only warnings:
//!
//! * The default output is a dummy load or an IQ file. These have no RF, so the rules below do not apply to them.
//! * Radio output is off by default ([`SafetyConfig::radio_output`]). The panel never saves it as on.
//! * A radio transmission needs a licence class, a valid call sign, a signal wholly inside one band of that class,
//!   a power at or below the band's limit, a duration at or below the time limit, and room in the duty-cycle window.
//! * The station identifies itself (a CW identification, see [`crate::payload::CwId`]) at most every
//!   [`SafetyConfig::id_interval_s`] seconds and at the end. A radio transmission cannot turn this off.
//! * The stop of a session always works (see [`crate::session`]).
//!
//! The band tables of the licence classes are examples. National rules differ: use [`LicenceClass::Custom`]
//! with the bands and powers of your own licence. RustyAirSDR does not make a transmission legal: the operator is
//! responsible for it.

use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::sync::Mutex;

mod rules;

pub use rules::{
    audit_clean, audit_line, call_valid, cb_band, check, duty_used, effective_time_limit,
    ham_band_at,
};

/// One amateur band, with the highest power that a licence class permits in it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BandLimit {
    /// The band name ("20m").
    pub name: String,
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// Highest transmit power (PEP), watts.
    pub max_power_w: f64,
}

/// The amateur bands: the union of the three ITU regions (`hamBands()` of `ham.cpp`).
pub const HAM_BANDS: &[(&str, f64, f64)] = &[
    ("160m", 1.8e6, 2.0e6),
    ("80m", 3.5e6, 4.0e6),
    ("60m", 5.3515e6, 5.3665e6),
    ("40m", 7.0e6, 7.3e6),
    ("30m", 10.1e6, 10.15e6),
    ("20m", 14.0e6, 14.35e6),
    ("17m", 18.068e6, 18.168e6),
    ("15m", 21.0e6, 21.45e6),
    ("12m", 24.89e6, 24.99e6),
    ("10m", 28.0e6, 29.7e6),
    ("6m", 50.0e6, 54.0e6),
    ("4m", 70.0e6, 70.5e6),
    ("2m", 144.0e6, 148.0e6),
    ("70cm", 420.0e6, 450.0e6),
    ("23cm", 1240.0e6, 1300.0e6),
];

/// The licence of the operator. The tables of the named classes are examples (a CEPT-style entry licence and a
/// full licence). Use `Custom` for the bands and powers of your own licence.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub enum LicenceClass {
    /// No licence: no radio transmission.
    #[default]
    None,
    /// An entry-level licence: 80 m (3.5 - 3.8 MHz), 15 m, 10 m, 2 m (144 - 146 MHz) and 70 cm (430 - 440 MHz), 10 W.
    Entry,
    /// An intermediate licence: every HF band except 60 m, 6 m, 2 m (144 - 146 MHz) and 70 cm (430 - 440 MHz), 50 W.
    Intermediate,
    /// A full licence: every band of [`HAM_BANDS`], 400 W on HF, 6 m and 2 m, 100 W from 70 cm up.
    Full,
    /// Bands and powers set by the operator.
    Custom(Vec<BandLimit>),
}

/// Where the samples go.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Target {
    /// Nowhere (a dry run). No RF.
    DummyLoad,
    /// An IQ file. No RF.
    IqFile,
    /// An IQ stream on the network. No RF.
    Network,
    /// A sound card (IQ on two channels or the audio of the signal). No RF from this program; a radio on the
    /// sound card is the operator's own setup.
    SoundCard,
    /// A radio: RF goes out of the antenna.
    Radio,
}

/// The operator's settings that the checks use.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SafetyConfig {
    pub licence: LicenceClass,
    /// The operator's call sign.
    pub callsign: String,
    /// Radio output is permitted. Off by default; never saved as on.
    #[serde(skip)]
    pub radio_output: bool,
    /// The longest radio transmission, seconds (the time-out timer). At most [`MAX_TIME_LIMIT_S`].
    pub time_limit_s: f64,
    /// The station identifies at least this often during a radio transmission, seconds.
    pub id_interval_s: f64,
    /// Morse speed of the identification, words per minute.
    pub id_wpm: f64,
    /// Duty cycle: at most this part of the window on air.
    pub duty_fraction: f64,
    /// Duty cycle window, seconds.
    pub duty_window_s: f64,
}

/// The highest time limit that can be set, seconds.
pub const MAX_TIME_LIMIT_S: f64 = 900.0;

/// What the operator wants to send.
#[derive(Debug, Clone, PartialEq)]
pub struct TxPlan {
    pub target: Target,
    /// The mode or payload ("pocsag", "voice NFM", "DTMF").
    pub label: String,
    /// The lowest and highest frequency of the signal, Hz.
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// Transmit power (PEP), watts. For a radio, the power the operator sets or measured.
    pub power_w: f64,
    /// Length, seconds; None for "until stopped" (the time limit then ends it).
    pub duration_s: Option<f64>,
}

/// Why a transmission is refused.
#[derive(Debug, Clone, PartialEq)]
pub enum Refusal {
    RadioOutputOff,
    NoLicence,
    BadCallsign,
    BadNumbers(String),
    OutOfBand(String),
    PowerTooHigh {
        band: String,
        max_w: f64,
        asked_w: f64,
    },
    TooLong {
        asked_s: f64,
        limit_s: f64,
    },
    DutyCycle {
        used_s: f64,
        allowed_s: f64,
    },
}

/// The result of a check that passed: the time limit that the session must apply (None: no limit, not RF) and
/// whether the station must identify.
#[derive(Debug, Clone, PartialEq)]
pub struct Clearance {
    pub time_limit_s: Option<f64>,
    pub must_identify: bool,
    pub band: Option<String>,
    pub warnings: Vec<String>,
}

// ---- the audit log -------------------------------------------------------------------------------------------

/// One attempt to transmit (`TxAuditEntry`). Never holds credentials: only the on-air text, which is public.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AuditEntry {
    /// Seconds since 1970, UTC.
    pub utc: f64,
    /// "radio", "file", "network", "dummy".
    pub path: String,
    pub mode: String,
    /// "sent", "stopped", "refused", "failed".
    pub result: String,
    pub reason: String,
    pub center_hz: f64,
    pub seconds: f64,
    pub call: String,
}

/// The audit log: the newest 1000 entries in memory, and a file when one is set.
#[derive(Debug, Default)]
pub struct AuditLog {
    inner: Mutex<(VecDeque<AuditEntry>, Option<std::path::PathBuf>)>,
}

#[cfg(test)]
mod tests;
