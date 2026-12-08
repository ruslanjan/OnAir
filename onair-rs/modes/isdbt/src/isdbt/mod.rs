// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ISDB-T and ISDB-TSB (ARIB STD-B31, STD-B29): the shared parts, the transmitter, the demodulator and the receiver.

pub mod core;
pub mod demod;
pub mod fec;
pub mod ofdm;
pub mod resample;
pub mod rx;
pub mod tables;
pub mod tx;
