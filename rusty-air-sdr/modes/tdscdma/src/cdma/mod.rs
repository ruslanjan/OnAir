// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! cdma2000 / IS-95 base stations: every pilot by PN offset (Ec/Io, level, carrier offset) and its Sync Channel
//! Message (system and network identity, pilot PN, protocol revision, system time, leap seconds, local time offset,
//! paging channel rate and frequency). Receive only: only what every base station broadcasts to all mobiles; the
//! paging, access and traffic channels are out of scope and the long code state is only shown, never used.

pub mod phy;
pub mod rx;
pub mod search;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const CDMA2000: ModeId = ModeId("cdma2000_cells");
