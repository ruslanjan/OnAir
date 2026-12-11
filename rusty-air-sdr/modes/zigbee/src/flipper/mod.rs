// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Flipper Zero Sub-GHz chat (the "Enhanced Sub-GHz Chat" app, github.com/twisted-pear/esubghz_chat, and the firmware's CLI
//! chat): CC1101 GFSK at 9.99 kbaud, packets of up to 60 octets joined into messages, plain or AES-256-GCM with the key the user
//! sets (as the app does). Port of core/src/esubghz (receive side and test signal).

pub mod proto;
pub mod rx;
pub mod testsig;

#[cfg(test)]
mod tests;
