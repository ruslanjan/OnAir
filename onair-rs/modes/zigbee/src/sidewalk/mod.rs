// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Amazon Sidewalk, the sub-GHz FSK link (receive only), from the published Amazon Sidewalk Specification (chapter 5): 50 kbit/s
//! GFSK on the 200 kHz grid from 902.2 MHz, 802.15.4g-style frames, the Link Layer beacon / message headers and the hopping
//! sequence. Port of core/src/sidewalk. Payloads are encrypted and never decrypted.

pub mod proto;
pub mod rx;
pub mod testsig;

#[cfg(test)]
mod tests;
