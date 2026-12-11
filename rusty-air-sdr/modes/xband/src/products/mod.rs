// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Products made from the channels of a pass (port of core/src/xband/xband_products.cpp): colour composites
//! and, for AVHRR, brightness temperature maps from the instrument's own calibration. AVHRR is calibrated from
//! its on-board black body and space views (NOAA KLM User's Guide method), coefficients from SatDump's
//! resources/calibration/AVHRR.json (GPL-3.0, Copyright Aang23 and contributors). MODIS and VIIRS are not
//! calibrated here, so their band differences are relative contrast only ("uncalibrated").

use crate::link::Profile;
use crate::store::{Plane, Store};
use rusty_air_sdr_core::ImageOut;

mod make_products;

pub use make_products::*;

const C1: f64 = 1.1910427e-5;
const C2: f64 = 1.4387752;

struct ChanSpec {
    vc: f64,
    a: f64,
    b: f64,
    ns: f64,
    b0: f64,
    b1: f64,
    b2: f64,
}
// channels 3b, 4, 5 of MetOp-B and MetOp-C
const METOP: [[ChanSpec; 3]; 2] = [
    [
        cs(2664.32, 1.763611, 0.997018, 0.0, 0.0, 0.0, 0.0),
        cs(
            933.63, 0.504183, 0.998638, -4.75, 4.85, -0.096771, 0.00048091,
        ),
        cs(
            839.62, 0.381279, 0.998861, -4.39, 4.36, -0.076635, 0.00033524,
        ),
    ],
    [
        cs(2671.94, 1.711878, 0.997197, 0.0, 0.0, 0.0, 0.0),
        cs(930.31, 0.5899, 0.998403, -6.27, 6.58, -0.13203, 0.00065922),
        cs(828.6, 0.378105, 0.998854, -2.55, 3.23, -0.05692, 0.00024963),
    ],
];
const PRT: [[[f64; 3]; 4]; 2] = [
    [
        [276.5853, 0.050933, 1.54333e-06],
        [276.5335, 0.051033, 1.49751e-06],
        [276.5721, 0.051097, 1.42928e-06],
        [276.575, 0.05102, 1.50841e-06],
    ],
    [
        [276.5862, 0.051051, 1.474208e-06],
        [276.6136, 0.051029, 1.472138e-06],
        [276.5975, 0.051065, 1.469268e-06],
        [276.4595, 0.05099, 1.506223e-06],
    ],
];

/// The on-board targets of one AVHRR line.
#[derive(Clone, Copy, Debug, Default)]
pub struct CalLine {
    pub prt: [f32; 4],
    pub n_prt: usize,
    /// Space and black body counts of channels 3b, 4, 5.
    pub cs: [f32; 3],
    pub cb: [f32; 3],
    pub is3b: bool,
}

/// AVHRR line calibration of a pass (bounded: the last lines only, like the planes).
#[derive(Clone, Debug, Default)]
pub struct AvhrrCal {
    /// 0 MetOp-B, 1 MetOp-C.
    pub sat_index: usize,
    pub base: usize,
    pub lines: Vec<CalLine>,
}

const CAL_MAX: usize = 1 << 16;

struct Band<'a> {
    p: &'a Plane,
    lo: f64,
    hi: f64,
}

#[cfg(test)]
mod tests;
