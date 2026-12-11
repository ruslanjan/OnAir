// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Geography for RustyAirSDR: Maidenhead locators and coordinate text, distances
//! and bearings, derived kinematics, the tracks of the positions in the
//! decodes, map tiles (a disk cache and an optional downloader), satellite
//! passes and Doppler, and the airport table.

pub mod airports;
pub mod kin;
pub mod layers;
pub mod locator;
pub mod passes;
pub mod satnogs;
pub mod satnogs_fetch;
pub mod sched;
pub mod tiles;
pub mod track;
pub mod view;

pub use locator::{
    from_locator, great_circle, parse_coordinates, parse_position, to_dms, to_locator,
};
