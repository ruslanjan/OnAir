// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Settings window in the phone layout: one column. A Close button and
//! the search box are at the top, then the category, then each setting with
//! its name above its control.

use super::{Category, Row, SettingsWindow, reset_page, search};
use crate::settings::Settings;
use crate::widgets::phone_bar::TOUCH_H;
use egui::{RichText, Ui, vec2};

/// Draws the content. Returns true when the user pushed Close.
pub(super) fn body(ui: &mut Ui, w: &mut SettingsWindow, s: &mut Settings, rows: &[Row], defaults: &Settings) -> bool {
    let width = ui.available_width();
    let close = ui.add_sized(vec2(width, TOUCH_H), egui::Button::new(RichText::new("Close settings").size(16.0))).clicked();
    ui.add(egui::TextEdit::singleline(&mut w.search).id_salt("settings-search").hint_text("Search all settings").desired_width(width));
    let searching = !w.search.trim().is_empty();
    if !searching {
        ui.horizontal(|ui| {
            egui::ComboBox::from_id_salt("settings-category").selected_text(w.cat.name()).width((width - 150.0).max(120.0)).show_ui(ui, |ui| {
                for c in Category::ALL {
                    let changed = rows.iter().filter(|r| r.cat == c && (r.differs)(s, defaults)).count();
                    let label = if changed > 0 { format!("{}  ({changed})", c.name()) } else { c.name().to_owned() };
                    ui.selectable_value(&mut w.cat, c, label);
                }
            });
            if ui.button("Reset this page").clicked() {
                reset_page(s, w.cat);
            }
        });
    }
    ui.separator();
    let shown: Vec<&Row> = if searching { search(rows, &w.search) } else { rows.iter().filter(|r| r.cat == w.cat).collect() };
    if shown.is_empty() {
        ui.weak("No setting matches");
    }
    for r in shown {
        let mark = if (r.differs)(s, defaults) { " *" } else { "" };
        let label = if searching { format!("{}: {}{mark}", r.cat.name(), r.label) } else { format!("{}{mark}", r.label) };
        ui.label(RichText::new(label).strong());
        ui.push_id(r.label, |ui| ui.horizontal_wrapped(|ui| (r.ui)(ui, s)));
        ui.add_space(6.0);
    }
    ui.separator();
    ui.label(RichText::new("* marks a setting that differs from its default. Changes apply at once and are saved.").weak().small());
    close
}
