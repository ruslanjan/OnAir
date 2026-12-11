// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HD Radio (NRSC-5). Port of `core/src/hdr`.

pub mod fec;
pub mod l2;
pub mod l2enc;
pub mod phy;
pub mod rx;
pub mod txgen;

use rusty_air_sdr_core::ModeId;

pub const ID: ModeId = ModeId("hd_radio");
