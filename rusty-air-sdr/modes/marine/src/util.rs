// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Shared helpers: the deterministic random source, noise, text helpers and the test harness of the cw crate (read
//! only, by path dependency), and a few of our own.

pub use rusty_air_sdr_mode_cw::common::{
    Collected, Rng, abuse, add_noise, clean, db, feed_blocks, generate, keep_tail, push_text,
    sigma_for,
};
