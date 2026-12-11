// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The link tables of the SatDump tier 3 modes (port of core/src/sd3/sd3_links.cpp and sd3_links.inc). Every link is one line:
// symbol rate, modulation, convolutional code, frame length, NRZ-M, randomiser, Reed-Solomon, sync word.
//
// Numbers from SatDump's resources/pipelines (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23 and contributors);
// see THIRD_PARTY.md.

use super::*;

/// The S-band / L-band CCSDS satellite table (generated once from SatDump's pipelines).
pub const SBAND: &[Link] = &include!("sband.in");
