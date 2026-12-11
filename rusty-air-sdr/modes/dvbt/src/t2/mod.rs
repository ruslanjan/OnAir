// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T2 (ETSI EN 302 755).

pub use rusty_air_sdr_fec::bch;
pub mod fec;
pub mod l1;
pub mod ldpc;
pub mod modulator;
pub mod ofdm;
pub mod rx;
pub mod tables;
