// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Fleet Broadcast monitor (UHF SATCOM downlink, 250.450 / 250.550 / 250.650 MHz): receive only, framing and channel
//! activity, nothing decoded (port of `core/src/fbr/`).
//!
//! What the public description says (r00t.cz, "Fleet Broadcast Decoder v0.5", 2009): a 16 channel 75 Bd multiplex,
//! differential BPSK at 1200 Bd, channel 0 carries the synchronisation, the other channels are usually pseudo-random
//! (encrypted) data. 16 channels x 75 Bd = 1200 Bd: one frame is 16 bits, one bit per channel.
//!
//! What is NOT public (and so is not claimed here): the sync pattern of channel 0, the pulse shape, the bit polarity,
//! the framing of any message inside a channel. So the receiver does carrier acquisition (squaring), the 1200 Bd symbol
//! clock, differential bits, finds the one column of the 16-bit frame that repeats and takes it for channel 0, and
//! classifies every channel as sync / reversals / idle / random-looking. It never decodes text and never tries to
//! decrypt anything.

pub mod rx;
#[cfg(test)]
mod tests;
pub mod tx;

pub const BAUD: f64 = 1200.0;
pub const CHANNELS: usize = 16;
/// Acquisition range around the centre (satellite Doppler is a few kHz).
pub const MAX_CARRIER_HZ: f64 = 4500.0;
/// The listed carriers (r00t.cz).
pub const CARRIERS: [(&str, f64); 3] = [
    ("250.450 MHz", 250.450),
    ("250.550 MHz", 250.550),
    ("250.650 MHz", 250.650),
];

/// The listed carrier within `tol_khz` of a frequency.
pub fn carrier_near(mhz: f64, tol_khz: f64) -> Option<&'static str> {
    CARRIERS
        .iter()
        .find(|c| (c.1 - mhz).abs() * 1000.0 <= tol_khz)
        .map(|c| c.0)
}
