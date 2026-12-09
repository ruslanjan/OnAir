// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Antenna designer: a thin-wire method-of-moments solver (mixed-potential
//! EFIE, Galerkin with triangle basis functions on straight segments, the
//! reduced thin-wire kernel), sources, lumped loads, lossy wires,
//! transmission lines, free space / perfect / real ground, far field,
//! patterns, sweeps; plus calculators and parametric templates. Port of
//! `core/src/antd/` (clean-room in the C++ from Harrington and Balanis).
//!
//! Coordinates: metres, z up. Angles: theta from the zenith, phi from +x
//! counter-clockwise (the NEC convention).

// `!(x > 0.0)` is used on purpose: it also refuses NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod calc;
pub mod mom;
pub mod templates;

pub use mom::*;
