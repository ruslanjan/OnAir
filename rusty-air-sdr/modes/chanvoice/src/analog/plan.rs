// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Channel plans of the channelised analog voice services (a port of `chv_plan.cpp`): CB, FRS / GMRS, PMR446, amateur FM
//! repeaters, HFGCS and HF aviation voice, and the wireless microphone bands. Pure data and lookups. Receive aid only:
//! national rules differ and decide what may be used.
//!
//! Sources (public band plans): FCC 47 CFR 95 (CB, FRS / GMRS), ERC/REC 70-03 (CEPT CB), the German 80-channel and the UK
//! 27/81 plans, the Australian UHF CB plan, ECC Decision (15)05 (PMR446), the IARU region band plans, the HFGCS and VOLMET
//! station lists.

/// The services, one mode each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Service {
    Cb,
    Frs,
    Pmr,
    Ham,
    HfVoice,
    Mdc,
    Mic,
    Fsync,
}

impl Service {
    /// Follows every FM carrier of the span and decodes a data burst on it.
    pub fn is_id(self) -> bool {
        matches!(self, Service::Mdc | Service::Fsync)
    }
    pub fn name(self) -> &'static str {
        match self {
            Service::Cb => "CB radio",
            Service::Frs => "FRS / GMRS",
            Service::Pmr => "PMR446 analog",
            Service::Ham => "Ham FM repeaters",
            Service::HfVoice => "HFGCS / HF voice",
            Service::Mdc => "MDC-1200",
            Service::Mic => "Wireless mic finder",
            Service::Fsync => "Kenwood FleetSync",
        }
    }
}

/// How a channel is demodulated.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Demod {
    Nfm,
    Am,
    Usb,
    Lsb,
    Wfm,
    /// CB: AM, FM or SSB, decided from the signal.
    Auto,
}

impl Demod {
    pub fn name(self) -> &'static str {
        match self {
            Demod::Nfm => "FM",
            Demod::Am => "AM",
            Demod::Usb => "USB",
            Demod::Lsb => "LSB",
            Demod::Wfm => "WFM",
            Demod::Auto => "AM / FM / SSB",
        }
    }
    pub fn from_name(s: &str) -> Option<Demod> {
        Some(match s {
            "FM" => Demod::Nfm,
            "AM" => Demod::Am,
            "USB" => Demod::Usb,
            "LSB" => Demod::Lsb,
            "auto" => Demod::Auto,
            _ => return None,
        })
    }
}

/// One channel of a plan.
#[derive(Clone, Debug)]
pub struct Channel {
    pub number: i32,
    pub label: String,
    /// Where to listen.
    pub mhz: f64,
    /// Repeater input (0: simplex).
    pub tx_mhz: f64,
    pub demod: Demod,
    pub bw_hz: f64,
    pub name: String,
    pub emergency: bool,
    pub calling: bool,
    /// HF voice: the minutes past the hour a scheduled broadcast starts (empty: always).
    pub minutes: Vec<i32>,
}

fn mk(number: i32, label: &str, mhz: f64, demod: Demod, bw_hz: f64, name: &str) -> Channel {
    Channel {
        number,
        label: label.to_owned(),
        mhz,
        tx_mhz: 0.0,
        demod,
        bw_hz,
        name: name.to_owned(),
        emergency: false,
        calling: false,
        minutes: Vec::new(),
    }
}

/// The region names of a service; index 0 is the default.
pub fn regions(s: Service) -> &'static [&'static str] {
    match s {
        Service::Cb => &["eu", "eu80", "uk", "us", "au_uhf"],
        Service::Frs => &["us"],
        Service::Pmr => &["eu"],
        Service::Ham => &["r1", "r2", "r3"],
        Service::HfVoice => &["world"],
        Service::Mdc | Service::Fsync => &["world"],
        Service::Mic => &["eu", "us"],
    }
}

mod build;
use build::*;

/// The channels of a service in a region (MDC-1200, FleetSync and the microphone finder have none).
pub fn channels(s: Service, region: usize) -> Vec<Channel> {
    match s {
        Service::Cb => build_cb(region.min(4)),
        Service::Frs => build_frs(),
        Service::Pmr => build_pmr(),
        Service::Ham => build_ham(region.min(2)),
        Service::HfVoice => build_hf(),
        _ => Vec::new(),
    }
}

/// The channel with this label ("19", "ch 19", "U3"), case blind.
pub fn find_label<'a>(chs: &'a [Channel], text: &str) -> Option<&'a Channel> {
    let mut t: String = text
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect::<String>()
        .to_lowercase();
    for p in ["channel", "ch.", "ch"] {
        if let Some(r) = t.strip_prefix(p) {
            t = r.to_owned();
            break;
        }
    }
    if t.is_empty() {
        return None;
    }
    chs.iter().find(|c| {
        c.label
            .chars()
            .filter(|c| !c.is_whitespace())
            .collect::<String>()
            .to_lowercase()
            == t
    })
}

/// The carrier raster of a service (Hz).
pub fn raster_hz(s: Service, region: usize) -> f64 {
    match s {
        Service::Cb => {
            if region == 4 {
                12500.0
            } else {
                10000.0
            }
        }
        Service::Frs => 12500.0,
        Service::Pmr => 6250.0,
        Service::Ham => {
            if region == 1 {
                5000.0
            } else {
                12500.0
            }
        }
        Service::Mdc | Service::Fsync => 12500.0,
        Service::Mic => 25000.0,
        Service::HfVoice => 1000.0,
    }
}

/// Default centre of the plan (MHz).
pub const fn plan_centre_mhz(s: Service, region: usize) -> f64 {
    match s {
        Service::Cb => match region {
            4 => 476.9125,
            1 => 26.760,
            _ => 27.185,
        },
        Service::Frs => 462.6375,
        Service::Pmr => 446.1,
        Service::Ham => match region {
            0 => 145.6,
            1 => 146.76,
            _ => 146.8,
        },
        Service::HfVoice => 11.175,
        Service::Mdc | Service::Fsync => 155.0,
        Service::Mic => 590.0,
    }
}

/// The default centre of a service (Hz), region 0.
pub const fn plan_centre_mhz_const(s: Service) -> f64 {
    plan_centre_mhz(s, 0) * 1e6
}

/// A wireless microphone band.
#[derive(Clone, Copy, Debug)]
pub struct MicBand {
    pub lo_mhz: f64,
    pub hi_mhz: f64,
    pub name: &'static str,
    pub step_khz: f64,
}

/// The microphone bands of a region (0 Europe, 1 USA / Canada), UHF first, then VHF.
pub fn mic_bands(region: usize) -> &'static [MicBand] {
    const EU: &[MicBand] = &[
        MicBand {
            lo_mhz: 470.0,
            hi_mhz: 694.0,
            name: "UHF 470 - 694 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 823.0,
            hi_mhz: 832.0,
            name: "823 - 832 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 863.0,
            hi_mhz: 865.0,
            name: "863 - 865 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 169.0,
            hi_mhz: 171.0,
            name: "VHF 169 - 171 MHz",
            step_khz: 25.0,
        },
        MicBand {
            lo_mhz: 173.8,
            hi_mhz: 175.0,
            name: "VHF 173.8 - 175.0 MHz",
            step_khz: 25.0,
        },
        MicBand {
            lo_mhz: 174.0,
            hi_mhz: 216.0,
            name: "VHF 174 - 216 MHz",
            step_khz: 25.0,
        },
    ];
    const US: &[MicBand] = &[
        MicBand {
            lo_mhz: 470.0,
            hi_mhz: 608.0,
            name: "UHF 470 - 608 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 614.0,
            hi_mhz: 698.0,
            name: "UHF 614 - 698 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 902.0,
            hi_mhz: 928.0,
            name: "902 - 928 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 944.0,
            hi_mhz: 952.0,
            name: "944 - 952 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 169.0,
            hi_mhz: 171.0,
            name: "VHF 169 - 171 MHz",
            step_khz: 25.0,
        },
        MicBand {
            lo_mhz: 173.8,
            hi_mhz: 175.0,
            name: "VHF 173.8 - 175.0 MHz",
            step_khz: 25.0,
        },
        MicBand {
            lo_mhz: 174.0,
            hi_mhz: 216.0,
            name: "VHF 174 - 216 MHz",
            step_khz: 25.0,
        },
    ];
    if region == 1 { US } else { EU }
}

/// The narrowest microphone band holding the frequency.
pub fn mic_band_at(mhz: f64, region: usize) -> Option<&'static MicBand> {
    mic_bands(region)
        .iter()
        .filter(|b| mhz >= b.lo_mhz && mhz <= b.hi_mhz)
        .min_by(|a, b| (a.hi_mhz - a.lo_mhz).total_cmp(&(b.hi_mhz - b.lo_mhz)))
}

/// True when a scheduled broadcast is on the air at this minute of the hour (5 minute slots).
pub fn on_air_at_minute(c: &Channel, m: i32) -> bool {
    if c.minutes.is_empty() {
        return true;
    }
    let m = m.rem_euclid(60);
    c.minutes.iter().any(|s| (m - s).rem_euclid(60) < 5)
}

#[cfg(test)]
mod tests;
