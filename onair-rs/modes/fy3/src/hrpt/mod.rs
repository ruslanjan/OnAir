// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HRPT / AHRPT (core/src/hrpt): MetOp AHRPT (QPSK, CCSDS) and the retired NOAA HRPT (BPSK,
//! Manchester), AVHRR pictures.

pub mod proto;
pub mod rx;
pub mod signal;

#[cfg(test)]
mod tests;

use crate::demod::Mod;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Variant {
    /// MetOp-B / MetOp-C AHRPT, QPSK 2.33 Msym/s.
    Metop,
    /// NOAA HRPT, BPSK Manchester 665.4 kbit/s (1.3308 Mchip/s).
    Noaa,
}

impl Variant {
    pub fn symbol_rate(self) -> f64 {
        match self {
            Variant::Metop => 2.33e6,
            Variant::Noaa => 1.3308e6,
        }
    }
    pub fn rolloff(self) -> f64 {
        match self {
            Variant::Metop => 0.6,
            Variant::Noaa => 1.0,
        }
    }
    pub fn modulation(self) -> Mod {
        match self {
            Variant::Metop => Mod::Qpsk,
            Variant::Noaa => Mod::Bpsk,
        }
    }
    pub fn name(self) -> &'static str {
        match self {
            Variant::Metop => "MetOp AHRPT",
            Variant::Noaa => "NOAA HRPT",
        }
    }
}
