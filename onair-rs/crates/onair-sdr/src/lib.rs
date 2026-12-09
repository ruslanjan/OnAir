// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radio drivers that are not in `onair-source`: USB radios (HackRF, Airspy,
//! Airspy HF+, RX888, Mirics) over `nusb`, and network radios (SpyServer,
//! KiwiSDR, OpenWebRX, HPSDR). A radio is named by a [`SourceKind::Device`]:
//! a driver key and an argument text.
//!
//! Owned by the platform package `sdr` (see `docs/PLATFORM_PLAN.md`). The
//! engine calls [`open`]; the app lists [`list_devices`] in the source picker.
//! Keep these four function signatures: other crates call them.
//!
//! [`SourceKind::Device`]: onair_core::SourceKind::Device

use onair_core::{Error, Result, Sink, Source};

/// A radio that [`list_devices`] found.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeviceInfo {
    /// Driver key, as in `SourceKind::Device::driver` ("hackrf").
    pub driver: String,
    /// The argument text that opens this radio ("serial=0000000000000000a06063c8234e925f").
    pub args: String,
    /// Name for the source picker ("HackRF One 925f").
    pub name: String,
}

/// The driver keys that [`open`] knows.
pub fn drivers() -> &'static [&'static str] {
    &[]
}

/// The radios connected now (USB) or announced (network). Never blocks for
/// more than about one second.
pub fn list_devices() -> Vec<DeviceInfo> {
    Vec::new()
}

/// Open a radio for receiving. `rate` is the sample rate the mode wants
/// (`ModeInfo::source_rate`); the driver uses the nearest rate the radio has
/// and reports it in `Source::sample_rate`.
pub fn open(driver: &str, args: &str, rate: f64) -> Result<Box<dyn Source>> {
    let _ = (args, rate);
    Err(Error::Unsupported(format!(
        "radio driver \"{driver}\" is not available"
    )))
}

/// Open a radio for transmitting (HackRF, ...).
pub fn open_sink(driver: &str, args: &str, rate: f64) -> Result<Box<dyn Sink>> {
    let _ = (args, rate);
    Err(Error::Unsupported(format!(
        "radio driver \"{driver}\" cannot transmit"
    )))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_driver_is_an_error() {
        assert!(matches!(open("nope", "", 2.4e6), Err(Error::Unsupported(_))));
        assert!(matches!(open_sink("nope", "", 2.4e6), Err(Error::Unsupported(_))));
        for d in list_devices() {
            assert!(drivers().contains(&d.driver.as_str()));
        }
    }
}
