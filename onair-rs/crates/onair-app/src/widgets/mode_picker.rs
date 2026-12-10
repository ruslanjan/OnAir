// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The mode picker: a drop-down of every registered mode under its group
//! heading, with a search box (name, id, blurb, group and search words);
//! and the mode tree of the left panel (groups with counts, as the C++
//! app's mode browser).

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
    let resp = egui::ComboBox::from_id_salt(salt)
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
        })
        .response;
    // the accessible name (the box has no label of its own)
    let enabled = ui.is_enabled();
    resp.widget_info(|| {
        let mut info = egui::WidgetInfo::labeled(egui::Role::ComboBox, enabled, "Mode");
        info.current_text_value = Some(selected.to_owned());
        info
    });
    *mode != before
}

/// The searchable tree of modes: one collapsible row per group with its
/// count, and the modes with their blurbs. A search opens every group that
/// has a match; the group of the selected mode is open at first. Returns
/// true when the user picked another mode.
pub fn mode_tree(ui: &mut Ui, mode: &mut ModeId, search: &mut String) -> bool {
    let before = *mode;
    let dark = ui.visuals().dark_mode;
    ui.add(
        egui::TextEdit::singleline(search)
            .id_salt("mode-tree-search")
            .hint_text("search modes (FT8, LoRa, APRS, TETRA...)")
            .desired_width(f32::INFINITY),
    );
    let groups = matching(search, false);
    if groups.is_empty() {
        ui.weak("No mode matches");
    }
    let searching = !search.trim().is_empty();
    let selected_group = registry::info(*mode).map(|i| i.group);
    // the mode changed at another place (a scan, a memory, the menu): open
    // its group and bring its row into view
    let seen = egui::Id::unique("mode-tree-seen");
    let moved = ui.data_mut(|d| {
        let old = d.get_temp::<ModeId>(seen);
        d.insert_temp(seen, *mode);
        old.is_some_and(|old| old != *mode)
    });
    for (group, defs) in groups {
        let title =
            RichText::new(format!("{group}  {}", defs.len())).color(group_color(group, dark));
        let mut header = egui::CollapsingHeader::new(title)
            .id_salt(("mode-tree-group", group))
            .default_open(selected_group == Some(group));
        if searching || (moved && selected_group == Some(group)) {
            header = header.open(Some(true));
        }
        header.show(ui, |ui| {
            for d in defs {
                let b = egui::Button::selectable(*mode == d.info.id, d.info.name)
                    .right_text(RichText::new(short(d.info.blurb, 34)).weak().small())
                    .min_size(egui::vec2(ui.available_width(), 0.0));
                let r = ui.add(b).on_hover_text(format!(
                    "{}\n{}\nid: {}",
                    d.info.name, d.info.blurb, d.info.id
                ));
                if moved && *mode == d.info.id {
                    r.scroll_to_me(Some(egui::Align::Center));
                }
                if r.clicked() {
                    *mode = d.info.id;
                    ui.data_mut(|data| data.insert_temp(seen, *mode));
                }
            }
        });
    }
    *mode != before
}

/// The first `max` characters of `text`, with "..." when it was cut.
fn short(text: &str, max: usize) -> String {
    let first_line = text.lines().next().unwrap_or("");
    if first_line.chars().count() <= max {
        first_line.to_owned()
    } else {
        let mut t: String = first_line.chars().take(max.saturating_sub(1)).collect();
        t.push('…');
        t
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tetra_is_in_two_way_radio() {
        let groups = matching("", false);
        let (_, radio) = groups
            .iter()
            .find(|(g, _)| *g == "Two-way Radio")
            .expect("the Two-way Radio group");
        assert!(radio.iter().any(|d| d.info.id.0 == "tetra"));
        // the group is listed once (the registry is sorted by group)
        assert_eq!(
            groups.iter().filter(|(g, _)| *g == "Two-way Radio").count(),
            1
        );
        let found = matching("tetra", false);
        assert!(
            found
                .iter()
                .any(|(g, v)| *g == "Two-way Radio" && v.iter().any(|d| d.info.id.0 == "tetra"))
        );
    }

    #[test]
    fn short_blurbs() {
        assert_eq!(short("abc", 5), "abc");
        assert_eq!(short("abcdef", 4), "abc…");
        assert_eq!(short("one\ntwo", 10), "one");
    }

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
