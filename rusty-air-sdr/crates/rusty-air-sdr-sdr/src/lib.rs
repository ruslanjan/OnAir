// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radio drivers that are not in `rusty-air-sdr-source`: USB radios (HackRF, Airspy,
//! Airspy HF+, RX888, Mirics) over `nusb`, and network radios (SpyServer,
//! KiwiSDR, OpenWebRX, SDR++ server, TCI, HPSDR, IQ streams). A radio is
//! named by a [`SourceKind::Device`]: a driver key and an argument text
//! (see [`args::Args`]).
//!
//! Owned by the platform package `sdr` (see `docs/PLATFORM_PLAN.md`). The
//! engine calls [`open`]; the app lists [`list_devices`] in the source picker.
//! Keep these four function signatures: other crates call them.
//!
//! [`SourceKind::Device`]: rusty_air_sdr_core::SourceKind::Device

pub mod airspy;
pub mod airspyhf;
pub mod args;
pub mod audioif;
pub mod bluefile;
pub mod claims;
pub mod feed;
pub mod gain;
pub mod hackrf;
pub mod hpsdr;
pub mod iqstream;
pub mod kiwisdr;
pub mod mirics;
pub mod net;
pub mod openwebrx;
pub mod realiq;
pub mod rx888;
pub mod sdrpp;
pub mod soundcard;
pub mod spyserver;
pub mod tci;
pub mod usb;

use args::Args;
use rusty_air_sdr_core::{Error, Result, Sink, Source};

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
    &[
        "hackrf",
        "airspy",
        "airspyhf",
        "spyserver",
        "kiwisdr",
        "openwebrx",
        "sdrpp",
        "tci",
        "iqstream",
        "hermeslite2",
        "audio",
        "rx888",
        "mirics",
        "bluefile",
        "bandsim",
    ]
}

/// The radios connected now (USB) or announced (network). Never blocks for
/// more than about one second.
pub fn list_devices() -> Vec<DeviceInfo> {
    let mut v = Vec::new();
    for f in usb::find(&hackrf::IDS) {
        v.push(usb_info("hackrf", "HackRF", &f));
    }
    for f in usb::find(&airspy::IDS) {
        v.push(usb_info("airspy", "Airspy", &f));
    }
    for f in usb::find(&airspyhf::IDS) {
        v.push(usb_info("airspyhf", "Airspy HF+", &f));
    }
    for f in usb::find(&mirics::ids()) {
        let model = mirics::MODELS
            .iter()
            .find(|m| m.0 == f.vid && m.1 == f.pid)
            .map_or("Mirics", |m| m.2);
        v.push(usb_info("mirics", model, &f));
    }
    for f in rx888::list() {
        let mut d = usb_info("rx888", "RX888 MkII", &f);
        if f.pid == rx888::PID_BOOT {
            d.name = "RX888 MkII (needs firmware=SDDC_FX3.img)".into();
        }
        v.push(d);
    }
    v
}

fn usb_info(driver: &str, kind: &str, f: &usb::Found) -> DeviceInfo {
    let product = if f.product.is_empty() {
        kind
    } else {
        &f.product
    };
    let tail = &f.serial[f.serial.len().saturating_sub(4)..];
    DeviceInfo {
        driver: driver.to_owned(),
        args: if f.serial.is_empty() {
            String::new()
        } else {
            format!("serial={}", f.serial)
        },
        name: if tail.is_empty() {
            product.to_owned()
        } else {
            format!("{product} {tail}")
        },
    }
}

/// Open a radio for receiving. `rate` is the sample rate the mode wants
/// (`ModeInfo::source_rate`); the driver uses the nearest rate the radio has
/// and reports it in `Source::sample_rate`.
pub fn open(driver: &str, args: &str, rate: f64) -> Result<Box<dyn Source>> {
    let a = Args::parse(args);
    Ok(match driver {
        "hackrf" => Box::new(hackrf::HackRfSource::open(&a, rate)?),
        "airspy" => Box::new(airspy::AirspySource::open(&a, rate)?),
        "airspyhf" => Box::new(airspyhf::AirspyHfSource::open(&a, rate)?),
        "spyserver" => Box::new(spyserver::SpyServerSource::open(&a, rate)?),
        "kiwisdr" => Box::new(kiwisdr::KiwiSource::open(&a, rate)?),
        "openwebrx" => Box::new(openwebrx::OpenWebRxSource::open(&a, rate)?),
        "sdrpp" => Box::new(sdrpp::SdrppSource::open(&a, rate)?),
        "tci" => Box::new(tci::TciSource::open(&a, rate)?),
        "iqstream" => Box::new(iqstream::IqStreamSource::open(&a, rate)?),
        "hermeslite2" | "hpsdr" => Box::new(hpsdr::HpsdrSource::open(&a, rate)?),
        "mirics" => Box::new(mirics::MiricsSource::open(&a, rate)?),
        "rx888" => Box::new(rx888::Rx888Source::open(&a, rate)?),
        "audio" => Box::new(soundcard::SoundCardSource::open(&a, rate)?),
        "bluefile" => Box::new(bluefile::BlueFileSource::open(&a, rate)?),
        "bandsim" => Box::new(open_band_sim(&a, rate)?),
        _ => {
            return Err(Error::Unsupported(format!(
                "radio driver \"{driver}\" is not available"
            )));
        }
    })
}

/// The simulated radio of `rusty_air_sdr_source::band_sim`: "signals=MHz:dBFS[:kHz]/...",
/// "noise=dBFS", "center=MHz", "rate=Hz". With no signals, the demo set in
/// 390-600 MHz.
fn open_band_sim(a: &Args, rate: f64) -> Result<rusty_air_sdr_source::BandSimSource> {
    let sig = rusty_air_sdr_source::parse_signals(a.str_or("signals", rusty_air_sdr_source::DEMO_SIGNALS))?;
    let rate = a.num_or("rate", if rate > 0.0 { rate } else { 2.4e6 })?;
    let centre = a.num_or("center", 400.0)? * 1e6;
    let noise = a.num_or("noise", -75.0)? as f32;
    Ok(rusty_air_sdr_source::BandSimSource::new(rate, centre, &sig, noise))
}

/// Open a radio for transmitting (HackRF, ...).
pub fn open_sink(driver: &str, args: &str, rate: f64) -> Result<Box<dyn Sink>> {
    let a = Args::parse(args);
    Ok(match driver {
        "hackrf" => Box::new(hackrf::HackRfSink::open(&a, rate)?),
        "bluefile" => Box::new(bluefile::BlueFileSink::open(&a, rate)?),
        _ => {
            return Err(Error::Unsupported(format!(
                "radio driver \"{driver}\" cannot transmit"
            )));
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_driver_is_an_error() {
        assert!(matches!(
            open("nope", "", 2.4e6),
            Err(Error::Unsupported(_))
        ));
        assert!(matches!(
            open_sink("nope", "", 2.4e6),
            Err(Error::Unsupported(_))
        ));
        for d in list_devices() {
            assert!(drivers().contains(&d.driver.as_str()));
        }
    }

    #[test]
    fn missing_usb_radio_is_a_device_error() {
        // no radios in CI; on a developer's machine a serial that no radio has
        assert!(matches!(
            open("hackrf", "serial=zzzz", 10e6),
            Err(Error::Device(_))
        ));
        assert!(open_sink("hackrf", "serial=zzzz", 10e6).is_err());
    }
}
