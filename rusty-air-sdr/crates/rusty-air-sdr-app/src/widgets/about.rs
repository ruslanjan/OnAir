// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The About window: the Appropriate Legal Notices of the GPL, with the
//! attribution line of ADDITIONAL-TERMS.md shown exactly as written.

use egui::{Context, Id, RichText};

pub const LICENCE: &str = "GPL-3.0-or-later";

/// The lines of the About screen (also tested, so the attribution never goes missing).
pub fn about_lines() -> Vec<String> {
    vec![
        format!("{} {} (Rust port)", rusty_air_sdr_core::FORK_NAME, crate::update_check::running_version()),
        format!("Licence: {LICENCE}, with an additional attribution term (GPL section 7(b))."),
        rusty_air_sdr_core::ATTRIBUTION.to_owned(),
        rusty_air_sdr_core::CONTRIBUTORS_CREDIT.to_owned(),
    ]
}

pub fn about_window(ctx: &Context, open: &mut bool) {
    let window = egui::Window::new("About")
        .id(Id::unique("about-window"))
        .open(open)
        .default_pos([440.0, 170.0])
        .collapsible(false)
        .resizable(false);
    super::sheet::sheet(ctx, window)
        .show(ctx, |ui| {
            let lines = about_lines();
            ui.horizontal(|ui| {
                if let Some(logo) = crate::logo::texture(ui.ctx()) {
                    ui.add(egui::Image::new(&logo).fit_to_exact_size(egui::vec2(56.0, 56.0)));
                }
                ui.heading(RichText::new(&lines[0]).strong());
            });
            ui.label("A separate Rust fork of OnAir: egui user interface, rustfft signal processing, one engine thread.");
            ui.horizontal(|ui| {
                ui.hyperlink_to("Project", rusty_air_sdr_core::FORK_URL);
                ui.hyperlink_to("Report a bug", rusty_air_sdr_core::ISSUES_URL);
                ui.hyperlink_to("Releases", rusty_air_sdr_core::RELEASES_URL);
                ui.hyperlink_to("Discord", rusty_air_sdr_core::DISCORD_URL);
            });
            ui.add_space(6.0);
            ui.label(&lines[1]);
            ui.label(
                "This program comes with ABSOLUTELY NO WARRANTY. It is free software: you may redistribute it \
                 under the terms of the GNU General Public License, version 3 or later, with the additional attribution term.",
            );
            ui.add_space(6.0);
            ui.label(RichText::new(&lines[2]).strong());
            ui.hyperlink_to("https://on-air.dev", "https://on-air.dev");
            ui.label(&lines[3]);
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
        assert!(l.iter().any(|x| x == "OnAir contributors: https://github.com/adswill/OnAir/blob/main/CONTRIBUTORS.md"));
        assert!(l[0].contains("Rust port"));
        assert!(l[0].starts_with(rusty_air_sdr_core::FORK_NAME));
    }
}
