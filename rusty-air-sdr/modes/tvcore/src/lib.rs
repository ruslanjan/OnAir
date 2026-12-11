// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR TV core: the shared TV library of the TV receivers (DVB-T/T2, ATSC, ISDB-T, DVB-S/S2, DTMB, DVB-C, CMMB)
//! and the Internet TV mode. A demodulator pushes 188 byte packets into a [`TsSink`]; a [`TvFrontEnd`] turns them
//! into `RxOutput` (service list, guide, sound, pictures, subtitles). See README.md for the API.

pub mod audio;
pub mod bbunpack;
pub mod captions;
pub mod demux;
pub mod dvbsub;
pub mod epg;
pub mod frontend;
pub mod iptv;
pub mod mp2enc;
pub mod output;
pub mod player;
pub mod psip;
pub mod teletext;
pub mod text;
pub mod ts;
pub mod tsgen;
pub mod video;

#[cfg(test)]
mod tests;

pub use frontend::TvFrontEnd;
pub use ts::TsSink;

use rusty_air_sdr_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[iptv::MODE];
