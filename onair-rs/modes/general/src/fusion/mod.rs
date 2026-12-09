// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Yaesu System Fusion (C4FM 4800 symbols/s, 12.5 kHz): frame coding, receiver and test signal. Voice (AMBE+2) is not decoded: the
//! voice sub-frames are counted.

pub mod proto;
pub mod rx;
pub mod signal;

#[cfg(test)]
mod tests;
