// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR protocol frame layers in safe Rust. Everything is `forbid(unsafe_code)`, `no_std` and allocation free:
//! callers hand in slices and caller-owned output buffers, so there is no allocator, no dependencies, and all
//! indexing is bounds-checked.
#![cfg_attr(not(test), no_std)]

#[forbid(unsafe_code)]
pub mod bits;
#[forbid(unsafe_code)]
pub mod frame;
#[forbid(unsafe_code)]
pub mod mmsi;
#[forbid(unsafe_code)]
pub mod msg;
#[forbid(unsafe_code)]
pub mod nmea;

