// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CCSDS pieces: the ones of the wxsat crate (randomiser, Reed-Solomon (255,223), the K = 7 r = 1/2 convolutional
//! code, bit deframer, CRC-16, space packets across M_PDU zones, the CCSDS 121 Rice coder), with the faster Viterbi
//! decoder of this crate in the place of the wxsat one.

mod viterbi;

pub use rusty_air_sdr_mode_wxsat::ccsds::*;
pub use viterbi::Viterbi;

#[cfg(test)]
mod tests;
