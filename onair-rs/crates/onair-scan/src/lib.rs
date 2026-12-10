// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Scanning and automation: scan lists, the scanner and sweep taps, the
//! scheduler, triggers, watchlists, automation rules, signal parameter
//! detectors and the trunking radio pool.
//!
//! Owned by the platform package `scan` (see `docs/PLATFORM_PLAN.md`).
//! Each part is pure logic with known-answer tests; the parts that run
//! against the engine are taps ([`scanner::ScannerTap`],
//! [`sweep::SweepTap`]); the parts that wait for time or do slow work run
//! on their own thread.

// `!(x > 0.0)` is used on purpose: it is also true for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod automation;
pub mod channels;
pub mod autoparam;
pub mod event;
pub mod expr;
pub mod fastscan;
pub mod hitlog;
pub mod huntbook;
pub mod lists;
pub mod lockout;
pub mod radiopool;
pub mod scanner;
pub mod sched;
pub mod sweep;
pub mod trigger;
pub mod trunkfollow;
pub mod trunkpool;
pub mod util;
pub mod watchlist;

pub use lists::{Channel, ListItem, ScanList};
pub use lockout::{LockKind, LockoutBook};
pub use scanner::{ScanCmd, ScanEvent, ScanHandle, ScanSettings, ScanStatus, ScannerTap};
