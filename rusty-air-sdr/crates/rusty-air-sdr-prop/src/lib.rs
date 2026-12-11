// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radio propagation for RustyAirSDR:
//!
//! * [`hf`]: HF sky-wave circuits after ITU-R P.533-14 (CCIR maps of
//!   P.1239-4), with hour x frequency charts.
//! * [`basics`]: free space, noise (P.372), line of sight, diffraction,
//!   ground wave, clutter and other simple terrestrial models.
//! * [`itu`]: the atmosphere: P.835, P.453, P.676-13 gases, P.838-3 and
//!   P.618-14 rain, scintillation.
//! * [`sat`]: earth-space look angles, Doppler and link budgets.
//! * [`mode_snr`]: the measured decode thresholds of the RustyAirSDR modes.
//!
//! All the work is pure maths on the calling thread. A full HF chart (240
//! predictions) takes some milliseconds: call it from a worker thread.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

pub mod basics;
pub mod hf;
pub mod itu;
pub mod mode_snr;
pub mod sat;
#[rustfmt::skip]
mod tables;
