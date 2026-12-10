// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The "Plugins" part of Help > Voice codecs: the plugins that were loaded
//! at the start (`docs/PLUGINS.md`), the folders, and the plugins that were
//! refused with the reason.

use egui::RichText;

/// Shows the part. `message` gets the result of "Open plugins folder".
pub fn section(ui: &mut egui::Ui, message: &mut Option<String>) {
    ui.label(RichText::new("Plugins").strong());
    ui.label(
        "A plugin adds modes, voice codecs and signals for Identify. It is a folder with a plugin.toml file and a \
         WebAssembly file. Plugins are loaded when the program starts.",
    );
    match rusty_air_sdr_plugin::installed() {
        Some(set) => {
            ui.monospace(rusty_air_sdr_plugin::report(&set));
        }
        None => {
            ui.label("Plugins were not loaded in this run.");
        }
    }
    if let Some(dir) = rusty_air_sdr_plugin::user_plugin_dir()
        && ui.button("Open plugins folder").clicked()
    {
        *message = super::codecs::open_folder(&dir).err();
    }
}
