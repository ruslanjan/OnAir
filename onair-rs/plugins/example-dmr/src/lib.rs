// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Example plugin: DMR (`onair-rs/docs/PLUGINS.md`).
//!
//! The plugin contains the DMR receiver of the program (`onair-mode-dmr`), built for
//! WebAssembly. It shows that the plugin system can carry a full digital voice mode:
//! decodes, tables, status and voice. The voice frames are decoded by the speech codec
//! `ambe2` of the program (a codec file of the user, or a codec of another plugin),
//! which the plugin gets through the host functions.
//!
//! `bridge.rs` is general: it makes a plugin mode from each `onair_core::Receiver`.

mod bridge;

use onair_plugin_sdk::export_mode;

/// The mode of this plugin: the DMR receiver behind the bridge.
struct Dmr;

impl bridge::Make for Dmr {
    fn make(_index: u32) -> Option<Box<dyn onair_core::Receiver>> {
        Some(onair_mode_dmr::dmr::receiver())
    }
}

export_mode!(bridge::Bridge<Dmr>);
