// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi networks: the access points around from the beacons, probe responses and FILS discovery frames they broadcast openly on 2.4, 5
//! and 6 GHz. Passive: nothing is transmitted, probed, joined or decrypted; data frames are only counted. Port of core/src/wifi.

pub mod chan;
pub mod clients;
pub mod dsss;
pub mod elems;
pub mod ofdm;
pub mod proto;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Complex32, Generator, ModeId};

pub const ID: ModeId = ModeId("wi_fi_networks");
pub const RATE: f64 = rx::RATE;

/// The 2.4 GHz test scene (DSSS beacons on channel 6) at 20 Msps, 25 dB SNR.
pub struct WifiNetGen(pub signal::WifiGen);

impl Default for WifiNetGen {
    fn default() -> Self {
        WifiNetGen(signal::WifiGen::new(signal::GenConfig {
            snr_db: 25.,
            frames: signal::test_schedule(),
            ..Default::default()
        }))
    }
}

impl Generator for WifiNetGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}
