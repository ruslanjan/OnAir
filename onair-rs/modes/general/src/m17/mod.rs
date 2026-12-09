// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! M17 open digital voice and data (4FSK 4800 symbols/s, 9 kHz): protocol, receiver and test signal.

pub mod proto;
pub mod rx;
pub mod signal;

#[cfg(test)]
mod tests;
