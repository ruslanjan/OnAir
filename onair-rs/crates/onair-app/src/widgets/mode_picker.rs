// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The mode picker: a drop-down of every registered mode under its group
//! heading, with a search box (name, id, blurb, group and search words).

use crate::widgets::decodes::group_color;
use egui::{PopupCloseBehavior, RichText, Ui};
use onair_core::ModeId;
use onair_modes::{ModeDef, registry};

/// Most rows shown at once (the list scrolls).
const LIST_HEIGHT: f32 = 420.0;

/// The modes that match `query`, grouped, in group order. With
/// `need_generator`, only modes with a test signal.
pub fn matching(query: &str, need_generator: bool) -> Vec<(&'static str, Vec<&'static ModeDef>)> {
    registry::by_group()
        .into_iter()
        .filter_map(|(g, v)| {
            let v: Vec<_> = v
                .into_iter()
                .filter(|d| (!need_generator || d.generator.is_some()) && d.info.matches(query))
                .collect();
            (!v.is_empty()).then_some((g, v))
        })
        .collect()
}

/// A drop-down that sets `mode`. `search` is the text of the search box (kept
/// by the caller between frames). Returns true when the mode changed.
pub fn mode_picker(
    ui: &mut Ui,
    salt: &str,
    mode: &mut ModeId,
    search: &mut String,
    need_generator: bool,
) -> bool {
    let before = *mode;
    let selected = registry::name(*mode);
    let dark = ui.visuals().dark_mode;
    egui::ComboBox::from_id_salt(salt)
        .selected_text(selected)
        .width(150.0)
        .height(LIST_HEIGHT + 40.0)
        .close_behavior(PopupCloseBehavior::CloseOnClickOutside)
        .show_ui(ui, |ui| {
            ui.set_min_width(300.0);
            let r = ui.add(
                egui::TextEdit::singleline(search)
                    .id_salt((salt, "search"))
                    .hint_text("Search modes")
                    .desired_width(f32::INFINITY),
            );
            if search.is_empty() && !r.has_focus() {
                r.request_focus();
            }
            ui.separator();
            let groups = matching(search, need_generator);
            egui::ScrollArea::vertical()
                .id_salt((salt, "list"))
                .max_height(LIST_HEIGHT)
                .show(ui, |ui| {
                    if groups.is_empty() {
                        ui.weak("No mode matches");
                    }
                    for (group, defs) in groups {
                        ui.label(
                            RichText::new(group.to_uppercase())
                                .small()
                                .strong()
                                .color(group_color(group, dark)),
                        );
                        for d in defs {
                            let r = ui
                                .selectable_label(*mode == d.info.id, d.info.name)
                                .on_hover_text(format!("{}\nid: {}", d.info.blurb, d.info.id));
                            if r.clicked() {
                                *mode = d.info.id;
                                search.clear();
                                ui.close();
                            }
                        }
                    }
                });
        });
    *mode != before
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn search_finds_by_name_id_blurb_and_keys() {
        let ids = |q: &str| -> Vec<&str> {
            matching(q, false)
                .into_iter()
                .flat_map(|(_, v)| v.into_iter().map(|d| d.info.id.0))
                .collect()
        };
        assert_eq!(ids("").len(), registry::all().len());
        assert!(ids("ads-b").contains(&"adsb"));
        assert!(ids("pocsag").contains(&"pocsag"));
        assert!(ids("ship").contains(&"ais"));
        assert!(ids("ssb").contains(&"usb") && ids("ssb").contains(&"lsb"));
        assert!(ids("zzzz-nothing").is_empty());
    }
}
