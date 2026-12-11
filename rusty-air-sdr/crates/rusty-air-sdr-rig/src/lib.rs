// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Rig and rotator control without Hamlib: clients of Hamlib's network
//! daemons (`rigctld`, `rotctld`), RustyAirSDR's own CAT (Icom CI-V, Kenwood /
//! Elecraft / Yaesu text CAT), GS-232 rotators, the watched CAT link
//! ([`keeper::Keeper`]) and rotator calibration.
//!
//! Owned by the platform package `sdr` (see `docs/PLATFORM_PLAN.md`).
//! The UI talks to a rig or rotator through [`worker::RigWorker`] and
//! [`worker::RotatorWorker`]: the link runs on their own thread, commands go
//! through a bounded queue, and the status is a snapshot. Nothing blocks.

pub mod cal;
pub mod civ;
pub mod gs232;
pub mod keeper;
pub mod kenwood;
pub mod link;
pub mod mode;
pub mod rigctld;
pub mod rotctld;
pub mod spec;
pub mod worker;

pub use mode::Mode;
use rusty_air_sdr_core::Result;

/// A transceiver or receiver under CAT control. Every call waits for the
/// rig (up to about 1.5 s): call from a worker thread, not the UI.
pub trait Rig: Send {
    fn name(&self) -> String;
    /// The dial frequency (VFO A / the selected VFO) in Hz.
    fn freq(&mut self) -> Result<f64>;
    fn set_freq(&mut self, hz: f64) -> Result<()>;
    fn mode(&mut self) -> Result<Mode>;
    fn set_mode(&mut self, m: Mode) -> Result<()>;
    fn ptt(&mut self) -> Result<bool>;
    fn set_ptt(&mut self, on: bool) -> Result<()>;
    /// Split: receive on the dial, transmit on `tx_hz` (VFO B).
    fn set_split(&mut self, _on: bool, _tx_hz: f64) -> Result<()> {
        Err(rusty_air_sdr_core::Error::Unsupported(
            "this rig link has no split".into(),
        ))
    }
    fn split_freq(&mut self) -> Result<f64> {
        Err(rusty_air_sdr_core::Error::Unsupported(
            "this rig link has no split".into(),
        ))
    }
}

/// An antenna position (degrees); None when the rotator does not say.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Position {
    pub az: Option<f64>,
    pub el: Option<f64>,
}

/// An antenna rotator or mount (mechanical degrees).
pub trait Rotator: Send {
    fn name(&self) -> String;
    fn position(&mut self) -> Result<Position>;
    fn goto(&mut self, az: f64, el: f64) -> Result<()>;
    fn stop(&mut self) -> Result<()>;
    fn park(&mut self) -> Result<()>;
}

/// An azimuth in 0..360.
pub fn norm_az(a: f64) -> f64 {
    let a = a % 360.0;
    if a < 0.0 { a + 360.0 } else { a }
}

pub use spec::{open_rig, open_rotator};
