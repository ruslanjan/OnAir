// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Transmit: TX sessions, payloads, DTMF, voice, IQ file and network sinks, measurements, safety checks.
//!
//! Owned by the platform package `tx` (see `docs/PLATFORM_PLAN.md`). Port of `core/src/tx` and of the safety
//! layer `core/src/ham/ham_safety.cpp`.
//!
//! The way to transmit:
//! 1. Make a [`payload::Payload`]: a mode's test signal ([`payload::ModePayload`]), voice or DTMF
//!    ([`voice::VoicePayload`]), a carrier.
//! 2. Make a sink: [`sink::DummyLoad`] (the default), [`sink::IqFileSink`], [`sink::NetSink`], or a radio from
//!    `rusty_air_sdr_sdr::open_sink`.
//! 3. Describe it in a [`safety::TxPlan`] and call [`session::start_checked`]. A radio needs a licence class,
//!    a call sign, an enabled radio output and a signal inside a band of the class; the session ends at the
//!    time limit, identifies in CW and stops at once on stop.

pub mod dtmf;
pub mod measure;
pub mod mic;
pub mod msg;
pub mod payload;
pub mod preview;
pub mod radio;
pub mod safety;
pub mod session;
pub mod sink;
pub mod studio;
pub mod voice;

pub use payload::{ModePayload, Payload, Placed};
pub use safety::{LicenceClass, Refusal, SafetyConfig, Target, TxPlan};
pub use session::{SessionConfig, Stats, StopHandle, TxSession, start_checked, stop_all};
pub use sink::{DummyLoad, FileFormat, IqFileSink, NetMode, NetSink};

use rusty_air_sdr_core::{Hz, ModeInfo};

/// The plan of a mode's signal with the radio at `center_hz` and the signal `offset_hz` from it: the band
/// edges come from the mode's bandwidth and band centre.
pub fn mode_plan(info: &ModeInfo, target: Target, center_hz: Hz, offset_hz: Hz) -> TxPlan {
    let (lo, hi) = info.band();
    let f = center_hz + offset_hz;
    TxPlan {
        target,
        label: info.id.0.to_owned(),
        lo_hz: f + lo,
        hi_hz: f + hi,
        power_w: 0.0,
        duration_s: None,
    }
}
