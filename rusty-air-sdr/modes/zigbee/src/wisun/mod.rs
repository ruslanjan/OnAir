// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-SUN FAN (smart meters, street lights) over the IEEE 802.15.4g SUN FSK PHY, receive only. Port of core/src/wisun; the
//! PHY header, whitening, FCS and the MAC / Wi-SUN IE parser are the crate rust/rusty_air_sdr_wisun.

pub mod proto;
pub mod rx;
pub mod testsig;

#[cfg(test)]
mod tests;
