// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: rescue and tracking beacons and platforms, and the W1A voiceband modes.
//!
//! * COSPAS-SARSAT 406 MHz (first and second generation beacons) - `core/src/sarsat/`

#![allow(
    clippy::needless_range_loop,
    clippy::collapsible_if,
    clippy::neg_cmp_op_on_partial_ord
)]

pub mod sarsat;
pub mod util;

use onair_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

const SARSAT: ModeId = ModeId("cospas_sarsat_406_mhz");

fn sarsat_rx() -> Box<dyn Receiver> {
    Box::new(sarsat::rx::SarsatReceiver::new(SARSAT, sarsat::RATE))
}
fn sarsat_gen() -> Box<dyn Generator> {
    Box::new(sarsat::tx::SarsatGen::new(
        SARSAT,
        sarsat::RATE,
        &sarsat::tx::GenOptions::default(),
    ))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: SARSAT,
        name: "COSPAS-SARSAT 406 MHz",
        group: "Rescue & Tracking",
        blurb: "COSPAS-SARSAT: 406 MHz distress beacon messages decoded, with the country and position on a map (receive only)",
        default_frequency: 406.028e6,
        sample_rate: sarsat::RATE,
        source_rate: 1_536_000.0,
        bandwidth: 100_000.0,
        band_center: 20_000.0,
        audio: false,
        keys: "sarsat cospas-sarsat cospas 406 406.025 406.028 406.037 406.040 406.050 406.076 epirb elt plb beacon distress emergency sos hex id mid mmsi 121.5 homing t.001 t.018 sgb second generation search and rescue sar maritime aviation personal locator",
    },
    receiver: sarsat_rx,
    generator: Some(sarsat_gen),
}];
