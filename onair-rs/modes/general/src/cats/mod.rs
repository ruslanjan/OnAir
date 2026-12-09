// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CATS (Communication And Telemetry System, cats.radio): balloon packet radio, 2-FSK 9600 bd, LDPC rate 1/2. Receive only.

pub mod ldpc;
pub mod proto;
pub mod rx;
pub mod tables;

#[cfg(test)]
mod tests;
