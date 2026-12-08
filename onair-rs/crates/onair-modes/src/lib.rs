// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Receivers and test-signal generators of the OnAir Rust port.
//!
//! One module (folder) per mode or mode family. Each module exposes
//! `pub const MODES: &[ModeDef]`, and [`registry`] lists the modules. The
//! engine, the CLI and the app find every mode through [`registry`]; nothing
//! outside a mode's module matches on mode ids.
//!
//! Adding a mode:
//! 1. Make `src/<module>/mod.rs` with the receiver (and a generator), and
//!    `pub const MODES: &[ModeDef] = &[ModeDef { info: ModeInfo { .. }, receiver: .., generator: .. }];`.
//!    The `id` is a new short lower-case key ("dmr", "dvbt2"); `group` is one
//!    of `onair_core::GROUPS`.
//! 2. The integrator adds `pub mod <module>;` below and `<module>::MODES,` to
//!    `MODULES` in `registry.rs`.

pub mod registry;

pub mod acars;
pub mod adsb;
pub mod ais;
pub mod analog; // FM broadcast, NFM, AM, USB, LSB
pub mod aprs;
pub mod pocsag;

use onair_core::{Generator, ModeInfo, Receiver};

/// One mode: what it is, and how to make its receiver and test signal.
#[derive(Clone, Copy, Debug)]
pub struct ModeDef {
    pub info: ModeInfo,
    /// Makes a new receiver (complex input at `info.sample_rate`).
    pub receiver: fn() -> Box<dyn Receiver>,
    /// Makes the test-signal generator (output at `info.sample_rate`), if the
    /// mode has one.
    pub generator: Option<fn() -> Box<dyn Generator>>,
}
