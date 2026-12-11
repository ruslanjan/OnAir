// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Bluetooth LE advertising: link layer and advertising data (`proto`), the LE 1M demodulator (`demod`, shared with the tracker
//! detector and Auracast), the scanner receiver (`rx`) and the test signal (`gen`). Port of core/src/ble.

pub mod demod;
pub mod proto;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Complex32, Generator, ModeId};

pub const ID: ModeId = ModeId("bluetooth_le");
/// The receiver's input rate: one 2 MHz advertising channel, 4 samples per bit.
pub const RATE: f64 = 4e6;

/// The test signal of the Bluetooth LE mode (the packets go round channels 37, 38, 39).
pub struct BleGen(pub signal::GfskGen);

impl Default for BleGen {
    fn default() -> Self {
        BleGen(signal::GfskGen::new(signal::ble_config(RATE, 0)))
    }
}

impl Generator for BleGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}
