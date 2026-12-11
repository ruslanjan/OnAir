// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radiosondes: Vaisala RS41 / RS92, Graw DFM-06/09/17, Meteomodem M10 / M10+ / M20, Lockheed Martin LMS6-1680, iMet-1/4,
//! iMet-54, Meteo-Radiy MRZ-N1, Meisei iMS-100 and the Chinese GTH / CF-06 family. One channel: the strongest carrier in the
//! input is followed, demodulated (FM discriminator, tone energies or AFSK) and fed to every decoder until one locks.

pub mod bits;
pub mod dfm;
pub mod dm;
pub mod dsp;
pub mod extra;
pub mod geo;
pub mod gth;
pub mod m10;
pub mod rs;
pub mod rs41;
pub mod rs92;
pub mod rx;
pub mod signal;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("radiosonde");
/// Complex input rate: room for a +-80 kHz search around the tuned frequency, and for the wide LMS6-1680 signal.
pub const RATE: f64 = 192_000.0;

/// The sonde types.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Kind {
    Rs41,
    Rs92,
    Dfm,
    M10,
    M20,
    Lms6,
    Imet,
    Imet54,
    Mrz,
    Meisei,
    Gth,
}

impl Kind {
    pub const ALL: [Kind; 11] = [
        Kind::Rs41,
        Kind::Rs92,
        Kind::Dfm,
        Kind::M10,
        Kind::M20,
        Kind::Lms6,
        Kind::Imet,
        Kind::Imet54,
        Kind::Mrz,
        Kind::Meisei,
        Kind::Gth,
    ];
    pub fn name(self) -> &'static str {
        match self {
            Kind::Rs41 => "RS41",
            Kind::Rs92 => "RS92",
            Kind::Dfm => "DFM",
            Kind::M10 => "M10",
            Kind::M20 => "M20",
            Kind::Lms6 => "LMS6",
            Kind::Imet => "iMet",
            Kind::Imet54 => "iMet-54",
            Kind::Mrz => "MRZ",
            Kind::Meisei => "iMS-100",
            Kind::Gth => "GTH",
        }
    }
    pub fn from_name(s: &str) -> Option<Kind> {
        Kind::ALL.iter().copied().find(|k| k.name() == s)
    }
    pub fn decoder(self) -> Box<dyn bits::BitDecoder> {
        match self {
            Kind::Rs41 => Box::new(rs41::Rs41::new()),
            Kind::Rs92 => Box::new(rs92::Rs92::new()),
            Kind::Dfm => Box::new(dfm::Dfm::new()),
            Kind::M10 => Box::new(m10::M10::new()),
            Kind::M20 => Box::new(m10::M20::new()),
            Kind::Lms6 => Box::new(gth::Lms6::new()),
            Kind::Imet => Box::new(extra::Imet::new()),
            Kind::Imet54 => Box::new(extra::Imet54::new()),
            Kind::Mrz => Box::new(extra::Mrz::new()),
            Kind::Meisei => Box::new(extra::Meisei::new()),
            Kind::Gth => Box::new(gth::Gth::new()),
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::SondeRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::SondeGen::new(signal::GenCfg::new(Kind::Rs41)))
}

#[cfg(test)]
mod tests;
