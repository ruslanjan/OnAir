// SPDX-License-Identifier: GPL-3.0-or-later
//! Analog voice / broadcast receivers: FM broadcast (stereo, RDS), NFM, AM,
//! USB and LSB (voice or CW), with their test transmitters.

pub mod amss;
mod generator;
mod nfm;
pub mod rds;
mod rds_demod;
mod ssb;
mod voice;
mod wfm;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_afc;

pub use generator::{
    AM_TONE_HZ, AmGenerator, FmGenConfig, FmGenerator, NfmGenerator, SSB_TONES_HZ, SsbGenerator,
};
pub use nfm::{NfmConfig, NfmReceiver, Squelch};
pub use ssb::SsbReceiver;
pub use voice::AmReceiver;
pub use wfm::WfmReceiver;

use crate::ModeDef;
use rusty_air_sdr_core::{ModeId, ModeInfo};

pub const FM: ModeId = ModeId("fm");
pub const NFM: ModeId = ModeId("nfm");
pub const AM: ModeId = ModeId("am");
pub const USB: ModeId = ModeId("usb");
pub const LSB: ModeId = ModeId("lsb");

/// Input rate of the FM broadcast receiver.
pub const FM_RATE: f64 = 240_000.0;
/// Input rate of the NFM, AM and SSB receivers.
pub const VOICE_RATE: f64 = 48_000.0;

const SOURCE_RATE: f64 = 2_400_000.0;

pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: FM,
            name: "FM broadcast",
            group: "Broadcast Radio",
            blurb: "FM broadcast radio (87.5 - 108 MHz), stereo and RDS",
            default_frequency: 98.0e6,
            sample_rate: FM_RATE,
            source_rate: SOURCE_RATE,
            bandwidth: 200_000.0,
            band_center: 0.0,
            audio: true,
            keys: "wfm wideband fm radio stereo rds broadcast",
        },
        receiver: || Box::new(WfmReceiver::new()),
        generator: Some(|| Box::new(FmGenerator::new(FmGenConfig::default()))),
    },
    ModeDef {
        info: ModeInfo {
            id: NFM,
            name: "NFM",
            group: "Two-way Radio",
            blurb: "Narrow FM voice with noise squelch (two-way radio, PMR446, amateur simplex)",
            default_frequency: 145.5e6,
            sample_rate: VOICE_RATE,
            source_rate: SOURCE_RATE,
            bandwidth: 12_500.0,
            band_center: 0.0,
            audio: true,
            keys: "narrow fm voice squelch pmr446 frs gmrs simplex general receiver",
        },
        receiver: || Box::new(NfmReceiver::new()),
        generator: Some(|| Box::new(NfmGenerator::new())),
    },
    ModeDef {
        info: ModeInfo {
            id: AM,
            name: "AM",
            group: "Broadcast Radio",
            blurb: "AM broadcast and voice on medium wave and shortwave",
            default_frequency: 1.0e6,
            sample_rate: VOICE_RATE,
            source_rate: SOURCE_RATE,
            bandwidth: 10_000.0,
            band_center: 0.0,
            audio: true,
            keys: "am broadcast mw sw medium wave shortwave general receiver",
        },
        receiver: || Box::new(AmReceiver::new()),
        generator: Some(|| Box::new(AmGenerator::default())),
    },
    ModeDef {
        info: ModeInfo {
            id: USB,
            name: "USB",
            group: "Receivers & Analysers",
            blurb: "Upper sideband voice (HF amateur and utility)",
            default_frequency: 14.2e6,
            sample_rate: VOICE_RATE,
            source_rate: SOURCE_RATE,
            bandwidth: 2_800.0,
            band_center: 1_400.0,
            audio: true,
            keys: "ssb upper sideband hf voice general receiver",
        },
        receiver: || Box::new(SsbReceiver::new(USB)),
        generator: Some(|| Box::new(SsbGenerator::new(false))),
    },
    ModeDef {
        info: ModeInfo {
            id: LSB,
            name: "LSB",
            group: "Receivers & Analysers",
            blurb: "Lower sideband voice (HF amateur below 10 MHz)",
            default_frequency: 7.1e6,
            sample_rate: VOICE_RATE,
            source_rate: SOURCE_RATE,
            bandwidth: 2_800.0,
            band_center: -1_400.0,
            audio: true,
            keys: "ssb lower sideband hf voice general receiver",
        },
        receiver: || Box::new(SsbReceiver::new(LSB)),
        generator: Some(|| Box::new(SsbGenerator::new(true))),
    },
];
