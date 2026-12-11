// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radio-control and mesh links (port of core/src/rclink): Reticulum over RNode LoRa, ExpressLRS, MAVLink on SiK radios, FrSky D8 / D16,
//! FlySky AFHDS / 2A, Futaba S-FHSS and Spektrum DSM2 / DSMX. One mode per protocol, one shared receiver. Receive only.

pub mod dsm;
pub mod fsk;
mod fsk_fft;
pub mod mav_table;
pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_elrs;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const RETICULUM_ID: ModeId = ModeId("reticulum_rnode");
pub const ELRS_ID: ModeId = ModeId("expresslrs");
pub const SIK_ID: ModeId = ModeId("mavlink_sik_radio");
pub const FRSKY_ID: ModeId = ModeId("frsky_rc_d8_d16");
pub const FLYSKY_ID: ModeId = ModeId("flysky_rc_afhds_2a");
pub const SFHSS_ID: ModeId = ModeId("futaba_rc_s_fhss");
pub const DSM_ID: ModeId = ModeId("spektrum_rc_dsm2_dsmx");

/// Sample rates: 1 Msps holds the widest Reticulum LoRa channel (250 kHz) with room for offsets; the 2.4 GHz links hop, and
/// 8 Msps hears 8 of their 1 MHz channels at once (the C++ mode's rate; it also holds the whole EU868 ExpressLRS hop plan); SiK radios hop over a narrower band at lower rates.
pub const RETICULUM_RATE: f64 = 1.0e6;
pub const SIK_RATE: f64 = 2.4e6;
pub const WIDE_RATE: f64 = 8.0e6;

/// The protocol bit and sample rate of a mode.
pub fn proto_of(id: ModeId) -> (u32, f64) {
    match id {
        RETICULUM_ID => (proto::RETICULUM, RETICULUM_RATE),
        ELRS_ID => (proto::ELRS, WIDE_RATE),
        SIK_ID => (proto::SIK, SIK_RATE),
        FRSKY_ID => (proto::FRSKY, WIDE_RATE),
        FLYSKY_ID => (proto::FLYSKY, WIDE_RATE),
        SFHSS_ID => (proto::SFHSS, WIDE_RATE),
        _ => (proto::DSM, WIDE_RATE),
    }
}

pub fn receiver(id: ModeId) -> rx::RcReceiver {
    let (p, r) = proto_of(id);
    rx::RcReceiver::new(id, p, r)
}

pub fn generator(id: ModeId) -> testsig::RcGen {
    let (p, r) = proto_of(id);
    testsig::RcGen::new(id, testsig::GenCfg::new(p, r))
}
