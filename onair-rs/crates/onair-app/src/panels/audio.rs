// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `audio` (onair-audio, onair-voice); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//! Suggested menu: `PanelGroup::Radio`.

use super::Panel;

/// The panels of this package, in menu order. Empty until the package is done.
pub fn panels() -> Vec<Box<dyn Panel>> {
    Vec::new()
}
