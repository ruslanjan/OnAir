// SPDX-License-Identifier: GPL-3.0-or-later
//! Analog voice / broadcast receivers: FM broadcast (stereo, RDS), NFM, AM,
//! USB and LSB, with their test transmitters.

mod generator;
pub mod rds;
mod voice;
mod wfm;

#[cfg(test)]
mod tests;

pub use generator::{
    AM_TONE_HZ, AmGenerator, FmGenConfig, FmGenerator, NfmGenerator, SSB_TONES_HZ, SsbGenerator,
};
pub use voice::{AmReceiver, NfmReceiver, SsbReceiver};
pub use wfm::WfmReceiver;

use onair_core::{Generator, ModeId, Receiver};

/// The receiver of an analog mode (a non-analog mode gets the NFM receiver).
pub fn receiver(mode: ModeId) -> Box<dyn Receiver> {
    match mode {
        ModeId::FmBroadcast => Box::new(WfmReceiver::new()),
        ModeId::Am => Box::new(AmReceiver::new()),
        ModeId::Usb | ModeId::Lsb => Box::new(SsbReceiver::new(mode)),
        _ => Box::new(NfmReceiver::new()),
    }
}

/// The test transmitter of an analog mode (a non-analog mode gets the NFM one).
pub fn generator(mode: ModeId) -> Box<dyn Generator> {
    match mode {
        ModeId::FmBroadcast => Box::new(FmGenerator::new(FmGenConfig::default())),
        ModeId::Am => Box::new(AmGenerator::default()),
        ModeId::Usb => Box::new(SsbGenerator::new(false)),
        ModeId::Lsb => Box::new(SsbGenerator::new(true)),
        _ => Box::new(NfmGenerator::new()),
    }
}
