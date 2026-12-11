// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GPS LNAV navigation message (IS-GPS-200 section 20.3): word parity,
//! subframes 1 to 3 (clock and ephemeris), subframe 4 page 18 (ionosphere and
//! UTC), the satellite orbit and clock, and the atmosphere models.

mod encode_ephemeris;
mod ephemeris;

pub use encode_ephemeris::*;
pub use ephemeris::*;

/// The value of pi that IS-GPS-200 fixes for the orbit computations.
#[allow(clippy::approx_constant)]
pub const GPS_PI: f64 = 3.141_592_653_589_8;
/// WGS 84 earth's gravitational constant, m^3/s^2.
pub const MU: f64 = 3.986_005e14;
/// WGS 84 earth rotation rate, rad/s.
pub const OMEGA_E: f64 = 7.292_115_146_7e-5;
/// Speed of light, m/s.
pub const C: f64 = 299_792_458.0;
/// Relativistic clock correction constant F, s/m^0.5.
pub const F_REL: f64 = -4.442_807_633e-10;
/// GPS L1 carrier, Hz.
pub const L1_HZ: f64 = 1_575.42e6;
/// C/A chip rate, chips/s.
pub const CHIP_RATE: f64 = 1.023e6;
/// Seconds in a GPS week.
pub const WEEK_S: f64 = 604_800.0;
/// The LNAV preamble (TLM word bits 1-8).
pub const PREAMBLE: u32 = 0x8B;

/// The clock and ephemeris of one satellite (subframes 1 to 3), in SI units
/// and radians.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Ephemeris {
    pub prn: u8,
    /// Week number as broadcast (10 bits).
    pub week10: u16,
    pub ura: u8,
    pub health: u8,
    pub iodc: u16,
    pub iode: u8,
    pub tgd: f64,
    pub toc: f64,
    pub af0: f64,
    pub af1: f64,
    pub af2: f64,
    pub crs: f64,
    pub dn: f64,
    pub m0: f64,
    pub cuc: f64,
    pub e: f64,
    pub cus: f64,
    pub sqrt_a: f64,
    pub toe: f64,
    pub cic: f64,
    pub omega0: f64,
    pub cis: f64,
    pub i0: f64,
    pub crc: f64,
    pub omega: f64,
    pub omega_dot: f64,
    pub idot: f64,
    pub fit_interval: bool,
}

/// Klobuchar ionosphere coefficients (subframe 4 page 18).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Iono {
    pub alpha: [f64; 4],
    pub beta: [f64; 4],
}

/// GPS to UTC parameters (subframe 4 page 18).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Utc {
    pub a0: f64,
    pub a1: f64,
    pub tot: f64,
    pub wnt: u8,
    pub dt_ls: i8,
    pub wn_lsf: u8,
    pub dn: u8,
    pub dt_lsf: i8,
}

const WGS_A: f64 = 6_378_137.0;
const WGS_F: f64 = 1.0 / 298.257_223_563;

// ------------------------------------------------------------------ parity

/// Parity masks over d1..d24 (bit 23 = d1) for D25..D30, and whether each
/// starts from D29* (true) or D30* (false): IS-GPS-200 Table 20-XIV.
const PARITY: [(u32, bool); 6] = [
    (
        mask(&[1, 2, 3, 5, 6, 10, 11, 12, 13, 14, 17, 18, 20, 23]),
        true,
    ),
    (
        mask(&[2, 3, 4, 6, 7, 11, 12, 13, 14, 15, 18, 19, 21, 24]),
        false,
    ),
    (
        mask(&[1, 3, 4, 5, 7, 8, 12, 13, 14, 15, 16, 19, 20, 22]),
        true,
    ),
    (
        mask(&[2, 4, 5, 6, 8, 9, 13, 14, 15, 16, 17, 20, 21, 23]),
        false,
    ),
    (
        mask(&[1, 3, 5, 6, 7, 9, 10, 14, 15, 16, 17, 18, 21, 22, 24]),
        false,
    ),
    (mask(&[3, 5, 6, 8, 9, 10, 11, 13, 15, 19, 22, 23, 24]), true),
];

/// One subframe: the ten 24 bit data words (parity removed, polarity fixed).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Subframe {
    pub words: [u32; 10],
}

/// Builds an ephemeris from subframes 1, 2 and 3 of one issue.
#[derive(Clone, Debug, Default)]
pub struct EphAssembler {
    sf: [Option<Subframe>; 3],
}

#[cfg(test)]
mod tests;
