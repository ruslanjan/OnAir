// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The channels in use in Europe now.
pub fn europe() -> Vec<f64> {
    vec![
        136.675e6, 136.725e6, 136.775e6, 136.825e6, 136.850e6, 136.875e6, 136.900e6, 136.975e6,
    ]
}

/// Europe from 2027: 136.700 to 136.975 MHz in 25 kHz steps.
pub fn europe2027() -> Vec<f64> {
    (0..12).map(|k| 136.700e6 + 25e3 * k as f64).collect()
}

/// Every VDL2 channel in use worldwide.
pub fn world() -> Vec<f64> {
    vec![
        131.250e6, 131.425e6, 131.450e6, 131.475e6, 131.525e6, 131.550e6, 131.725e6, 131.825e6,
        136.650e6, 136.675e6, 136.700e6, 136.725e6, 136.750e6, 136.775e6, 136.800e6, 136.825e6,
        136.850e6, 136.875e6, 136.900e6, 136.925e6, 136.950e6, 136.975e6,
    ]
}

pub(super) fn cmul(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}

impl Default for Vdl2Rx {
    fn default() -> Self {
        Self::new()
    }
}
