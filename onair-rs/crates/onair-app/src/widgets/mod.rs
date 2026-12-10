// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The parts of the window.

pub mod about;
pub mod calls;
pub mod cleanup_popup;
#[cfg(test)]
mod cleanup_tests;
pub mod codecs;
pub mod decodes;
pub mod freq_entry;
pub mod icons;
pub mod mode_picker;
#[cfg(test)]
mod more_tests;
pub mod outputs;
pub mod radio_settings;
pub mod receiver;
pub mod region;
pub mod source;
pub mod spectrum;
pub mod toolbar;
pub mod tuner;
#[cfg(test)]
mod ui_tests;
pub mod view;
pub mod waterfall;
pub mod waterfall_scale;
