// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The parts of the window.

pub mod about;
pub mod cleanup_popup;
pub mod codecs;
pub mod decodes;
pub mod mode_picker;
pub mod outputs;
pub mod radio_settings;
pub mod region;
pub mod source;
pub mod spectrum;
pub mod toolbar;
pub mod tuner;
pub mod view;
pub mod waterfall;
#[cfg(test)]
mod ui_tests;
#[cfg(test)]
mod cleanup_tests;
#[cfg(test)]
mod radio_tests;
