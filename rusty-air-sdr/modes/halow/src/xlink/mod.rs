// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Extra links (port of core/src/xlink): wfb-ng / OpenHD (802.11n HT frames), mioty (TS-UNB uplink), DECT NR+ (control
//! channel), New Packet Radio NPR-70 (sync words) and WINMOR (frame pilots). One mode per protocol, one shared receiver.
//! Receive only; nothing is decrypted.

pub mod ht;
pub mod mioty;
pub mod npr;
pub mod nrplus;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod testsig;
pub mod wfb;
pub mod winmor;

use rusty_air_sdr_core::ModeId;

pub const WFB_ID: ModeId = ModeId("wfb_ng_openhd");
pub const MIOTY_ID: ModeId = ModeId("mioty");
pub const NRPLUS_ID: ModeId = ModeId("dect_nr");
pub const NPR_ID: ModeId = ModeId("new_packet_radio_npr_70");
pub const WINMOR_ID: ModeId = ModeId("winmor");

/// NPR-70: 2 Msps holds the fastest configuration (500 ksym/s at 4 samples per symbol).
pub const NPR_RATE: f64 = 2.0e6;

/// The receiver's input rate of a mode: each PHY's own working rate.
pub fn rate_of(id: ModeId) -> f64 {
    match id {
        WFB_ID => ht::RATE,
        MIOTY_ID => mioty::RATE,
        NRPLUS_ID => nrplus::RATE,
        NPR_ID => NPR_RATE,
        _ => winmor::RATE,
    }
}

pub fn receiver(id: ModeId) -> rx::XlinkReceiver {
    rx::XlinkReceiver::new(id)
}

pub fn generator(id: ModeId) -> testsig::XlGen {
    testsig::XlGen::new(id, testsig::GenCfg::new(id))
}
