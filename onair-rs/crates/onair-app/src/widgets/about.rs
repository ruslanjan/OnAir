// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The About window: the Appropriate Legal Notices of the GPL, with the
//! attribution line of ADDITIONAL-TERMS.md shown exactly as written.

use egui::{Context, Id, RichText};

pub const APP_NAME: &str = "OnAir";
pub const LICENCE: &str = "GPL-3.0-or-later";

/// The lines of the About screen (also tested, so the attribution never goes missing).
pub fn about_lines() -> Vec<String> {
    vec![
        format!("{APP_NAME} {} (Rust port)", env!("CARGO_PKG_VERSION")),
        format!("Licence: {LICENCE}, with an additional attribution term (GPL section 7(b))."),
        onair_core::ATTRIBUTION.to_owned(),
    ]
}

pub fn about_window(ctx: &Context, open: &mut bool) {
    egui::Window::new("About OnAir")
        .id(Id::unique("about-window"))
        .open(open)
        .collapsible(false)
        .resizable(false)
        .show(ctx, |ui| {
            let lines = about_lines();
            ui.heading(RichText::new(&lines[0]).strong());
            ui.label("Rust port: egui user interface, rustfft signal processing, one engine thread.");
            ui.add_space(6.0);
            ui.label(&lines[1]);
            ui.label(
                "This program comes with ABSOLUTELY NO WARRANTY. It is free software: you may redistribute it \
                 under the terms of the GNU General Public License, version 3 or later, with the additional attribution term.",
            );
            ui.add_space(6.0);
            ui.label(RichText::new(&lines[2]).strong());
            ui.hyperlink_to("https://on-air.dev", "https://on-air.dev");
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn attribution_present() {
        let l = about_lines();
        assert!(
            l.iter()
                .any(|x| x == "Based on OnAir by Kristijonas Adomaitis - https://on-air.dev")
        );
        assert!(l.iter().any(|x| x.contains("GPL-3.0-or-later")));
        assert!(l[0].contains("Rust port"));
    }
}
