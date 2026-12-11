// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TD-SCDMA test signal (nothing is transmitted): two synchronised cells (cell parameters 37 and 90, the second 6 dB
//! weaker and 90 Hz further off), 80 ms looped (a whole number of phase quadruples), white noise at a stated SNR
//! over the whole 2.56 MHz band, an optional clock error.

use super::TDSCDMA;
use super::phy::{FS, TxCell, generate_cell};
use crate::util::LoopGen;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};

pub struct TdscdmaGen(LoopGen);

/// The cells of the built-in test signal.
pub fn test_cells() -> Vec<TxCell> {
    vec![
        TxCell {
            cell_param: 37,
            sfn0: 100,
            amp: 1.0,
            chip_offset: 1200,
            s2_every: false,
        },
        TxCell {
            cell_param: 90,
            sfn0: 100,
            amp: 0.5,
            chip_offset: 1205,
            s2_every: true,
        },
    ]
}

impl TdscdmaGen {
    pub fn new(
        cells: &[TxCell],
        cfo_hz: f64,
        snr_db: f64,
        clock_ppm: f64,
        seed: u64,
    ) -> TdscdmaGen {
        let len = (FS * 0.08) as usize;
        let loops = cells
            .iter()
            .enumerate()
            .map(|(i, c)| {
                (
                    generate_cell(c, len, seed + i as u64),
                    cfo_hz + 90.0 * i as f64,
                )
            })
            .collect();
        TdscdmaGen(LoopGen::new(
            loops,
            FS,
            0.22,
            snr_db,
            clock_ppm,
            seed ^ 0x5A,
        ))
    }
}

impl Generator for TdscdmaGen {
    fn mode(&self) -> ModeId {
        TDSCDMA
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.fill(out);
    }
}
