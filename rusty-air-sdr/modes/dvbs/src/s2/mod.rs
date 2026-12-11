// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-S2 (EN 302 307-1): physical layer, FEC, transmitter and receiver.

pub use rusty_air_sdr_fec::bch;
pub mod fec;
pub mod hunt;
pub mod ldpc;
pub mod ldpc_tables;
pub mod phy;
pub mod rx;
pub mod track;
pub mod tx;
