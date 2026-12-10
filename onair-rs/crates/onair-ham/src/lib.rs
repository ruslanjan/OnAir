// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Amateur radio: logbook (ADIF), DXCC, spots, contests, the weak-signal
//! QSO sequencer, activations (POTA, SOTA, WWFF), APRS board,
//! antenna designer, repeaters, Winlink and EchoLink.
//!
//! Owned by the platform package `ham` (see `docs/PLATFORM_PLAN.md`).
//! Everything here is logic without a user interface; the panels are in
//! `onair-app/src/panels/ham.rs`.

pub mod activate;
pub mod adif;
pub mod antd;
pub mod aprs_board;
pub mod band;
pub mod cluster;
pub mod contest;
pub mod dxcc;
pub mod echolink;
pub mod heard;
pub mod keyer;
pub mod log;
pub mod qso;
pub mod repeaters;
pub mod spots;
mod util;
pub mod winlink;
