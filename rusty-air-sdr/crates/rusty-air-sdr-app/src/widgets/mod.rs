// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The parts of the window.

pub mod about;
pub mod calls;
pub mod receiver;
pub mod cleanup_popup;
pub mod codecs;
mod plugins;
pub mod decodes;
pub mod freq_entry;
pub mod icons;
pub mod margin;
pub mod mode_picker;
pub mod outputs;
pub mod radio_settings;
pub mod region;
pub mod sheet;
pub mod source;
pub mod spectrum;
pub mod phone_bar;
pub mod toolbar;
pub mod tuner;
pub mod view;
pub mod waterfall;
pub mod waterfall_detail;
pub mod waterfall_scale;
#[cfg(test)]
mod more_tests;
#[cfg(test)]
mod ui_tests;
#[cfg(test)]
mod cleanup_tests;
