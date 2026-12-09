// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The links (port of core/src/xband/xband_proto.cpp's table and xband_tel.h): one profile per mode-list row.
//! Link parameters from SatDump's pipelines (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23
//! and contributors), as the C++ has them.

use Fec as F;
use Mod as M;

mod links;
mod profile;
mod types;

pub use links::*;
pub use types::*;

#[cfg(test)]
mod tests;
