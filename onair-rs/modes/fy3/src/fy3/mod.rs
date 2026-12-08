// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FY-3 AHRPT and FY-3 MPT (core/src/fy3).

pub mod proto;
pub mod rx;
pub mod signal;

#[cfg(test)]
pub(crate) mod tests;
