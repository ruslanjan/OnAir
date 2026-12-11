// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAAL test signal, after the beacon part of `core/src/kaal/kaal_txgen.cpp`: ONAIR in KO24 sends a full beacon with text at the start of
//! every 10 s and header-only beacons at 4, 6 and 8 s. The voice part of the C++ test signal is not sent.

use super::beacon::{self, BeaconFields};
use super::{ID, RATE};
use num_complex::Complex32;
use rusty_air_sdr_core::{Generator, ModeId};

pub const TEXT: &str = "RustyAirSDR test signal: KAAL voice and beacon.";
const AMPLITUDE: f32 = 0.3;

pub fn fields() -> BeaconFields {
    BeaconFields {
        callsign: "ONAIR".into(),
        grid: "KO24pq".into(),
        lat: 54.687,
        lon: 25.279,
        power_dbm: 20.0,
        link_quality: 0,
        ..BeaconFields::default()
    }
}

pub struct KaalGen {
    cycle: Vec<Complex32>,
    pos: usize,
}

impl Default for KaalGen {
    fn default() -> Self {
        Self::new()
    }
}

impl KaalGen {
    pub fn new() -> Self {
        KaalGen {
            cycle: Vec::new(),
            pos: 0,
        }
    }
}

impl Generator for KaalGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        if self.cycle.is_empty() {
            let f = fields();
            let mut c = vec![Complex32::new(0.0, 0.0); (10.0 * RATE) as usize];
            for (t, text) in [(0.0, TEXT), (4.0, ""), (6.0, ""), (8.0, "")] {
                let at = (t * RATE) as usize;
                for (o, v) in c[at..].iter_mut().zip(beacon::modulate(&f, text, RATE)) {
                    *o = v * AMPLITUDE;
                }
            }
            self.cycle = c;
        }
        for o in out.iter_mut() {
            *o = self.cycle[self.pos];
            self.pos = (self.pos + 1) % self.cycle.len();
        }
    }
}
