// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LBJ: Chinese railway train proximity warning broadcasts on about 821.2375 MHz (FM channel, 1200 bit/s POCSAG
//! numeric pages): train number, speed, kilometre post, direction, and in the long message locomotive, route and
//! position. Receive only.

pub mod loco;
pub mod modem;
pub mod pocsag;
pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const LBJ: ModeId = ModeId("lbj");
