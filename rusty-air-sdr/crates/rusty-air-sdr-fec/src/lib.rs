// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The shared channel coding of the mode crates. One copy of each coder, so that a correction reaches all modes.
//!
//! - [`bch`]: the shortened binary BCH codes of DVB-T2, DVB-S2 and ATSC 3.0.
//! - [`crc`]: CRC with parameters (bytes or bits), and the common models with tables.
//! - [`viterbi_k7`]: the soft Viterbi decoder of the K = 7 (171, 133) code with `i16` metrics.
//! - [`rs`], [`bch_tables`], [`gf`], [`ldpc`], [`viterbi`]: the modules of the older `rust/rusty_air_sdr_fec` crate.
#![forbid(unsafe_code)]
// The coders index several arrays with one counter, like the mode crates they come from.
#![allow(clippy::needless_range_loop)]

pub mod bch;
pub mod crc;
pub mod viterbi_k7;

pub use rusty_air_sdr_fec_base::{bch_tables, gf, ldpc, rs, viterbi};
