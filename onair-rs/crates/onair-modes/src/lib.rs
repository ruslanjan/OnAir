//! Receivers and test-signal generators of the OnAir Rust port.
//!
//! One module per mode group. Each module exposes `receiver(mode)` and
//! `generator(mode)` functions that return `None` for modes it does not own.

pub mod acars;
pub mod adsb;
pub mod ais;
pub mod analog; // FM broadcast, NFM, AM, USB, LSB
pub mod aprs;
pub mod pocsag;

use onair_core::{Generator, ModeId, Receiver};

/// Make the receiver of a mode.
pub fn receiver(mode: ModeId) -> Box<dyn Receiver> {
    match mode {
        ModeId::FmBroadcast | ModeId::Nfm | ModeId::Am | ModeId::Usb | ModeId::Lsb => {
            analog::receiver(mode)
        }
        ModeId::Ais => ais::receiver(),
        ModeId::Aprs => aprs::receiver(),
        ModeId::Adsb => adsb::receiver(),
        ModeId::Pocsag => pocsag::receiver(),
        ModeId::Acars => acars::receiver(),
    }
}

/// Make the test-signal generator of a mode (complex baseband at `mode.sample_rate()`).
pub fn generator(mode: ModeId) -> Box<dyn Generator> {
    match mode {
        ModeId::FmBroadcast | ModeId::Nfm | ModeId::Am | ModeId::Usb | ModeId::Lsb => {
            analog::generator(mode)
        }
        ModeId::Ais => ais::generator(),
        ModeId::Aprs => aprs::generator(),
        ModeId::Adsb => adsb::generator(),
        ModeId::Pocsag => pocsag::generator(),
        ModeId::Acars => acars::generator(),
    }
}
