// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LR-FHSS (the long-range frequency-hopping LoRa uplink), receive only. Port of core/src/lrfhss. The frame layout, CRCs,
//! whitening, convolutional tables, puncturing, interleavers, header layout and hop-sequence generator follow Semtech's
//! published transmit-side driver (lr_fhss_mac.c, sx126x_lr_fhss.c; The Clear BSD License, Copyright Semtech Corporation 2021,
//! see THIRD_PARTY.md); the receive side is RustyAirSDR's own.

pub mod proto;
pub mod rx;
pub mod testsig;

#[cfg(test)]
mod tests;
