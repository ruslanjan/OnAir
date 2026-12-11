// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! EBICab / Eurobalise: the railway balise up-link (FSK around 4.234 MHz, 564.48 kbit/s) decoded to the long (1023 bit)
//! and short (341 bit) telegrams of UNISIG SUBSET-036 with the SUBSET-026 header and the common packets. EBICab 700 /
//! 900 formats are not published: such bursts are listed with their length and first bits only. Receive only;
//! untested on air (needs a user test).

pub mod proto;
pub mod rx;
pub mod table;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const EBICAB: ModeId = ModeId("ebicab");
/// The receiver's input rate: 4 Msps around 4.234 MHz (the up-link spans about +-0.9 MHz).
pub const EBICAB_RATE: f64 = 4.0e6;
