// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR engine core: The engine threading core: lock-free ring buffer, worker threads, hand-off of sample blocks.
//! All code is safe (see rust/README.md).
#![cfg_attr(not(test), no_std)]
#![deny(unsafe_code)]

