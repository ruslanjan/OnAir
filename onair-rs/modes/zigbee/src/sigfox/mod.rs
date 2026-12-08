// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sigfox uplinks (ultra-narrowband D-BPSK at 100 or 600 bit/s), receive only. Port of core/src/sigfox and of the receiver in
//! core/src/ism/ism_sigfox.cpp. Frame layout from the public Sigfox radio specification (EP-SPECS Rev. 1.3, 2019).

pub mod proto;
pub mod rx;
pub mod testsig;

#[cfg(test)]
mod tests;
