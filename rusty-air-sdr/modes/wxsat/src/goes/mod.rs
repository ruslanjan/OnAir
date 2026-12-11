// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GOES-R HRIT (port of core/src/goes).

pub mod proto;
pub mod rx;
pub mod signal;
pub mod test_picture;
#[cfg(test)]
mod tests;
