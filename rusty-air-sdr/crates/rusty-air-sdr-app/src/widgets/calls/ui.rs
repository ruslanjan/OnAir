// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Calls tab: the tool row, the list and the details pane.

use super::{Call, CallsPanel, Sort, known};
use crate::format::iso_utc;
use egui::{Color32, RichText, Ui};
use std::time::SystemTime;

/// "12-10 12:47:35" (UTC) of a time.
pub fn start_text(t: SystemTime) -> String {
    let s = iso_utc(t);
    match (s.get(5..10), s.get(11..19)) {
        (Some(d), Some(h)) => format!("{d} {h}"),
        _ => s,
    }
}

/// "0:06" or "1:02:03" of a length in seconds.
pub fn length_text(secs: f64) -> String {
    let s = if secs.is_finite() { secs.max(0.0).round() as u64 } else { 0 };
    if s >= 3600 { format!("{}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60) } else { format!("{}:{:02}", s / 60, s % 60) }
}

fn state_color(ui: &Ui, c: &Call) -> Color32 {
    match c.state() {
        "encrypted" => Color32::from_rgb(230, 170, 60),
        "emergency" => ui.visuals().error_fg_color,
        "active" => Color32::from_rgb(110, 200, 120),
        _ => ui.visuals().weak_text_color(),
    }
}

impl CallsPanel {
    fn export(&mut self) {
        let Some(path) =
            crate::filedlg::FileDialog::new().set_title("Export the calls").set_file_name("rusty-air-sdr-calls.csv").add_filter("CSV", &["csv"]).save_file()
        else {
            return;
        };
        let n = self.visible().len();
        self.message = Some(match std::fs::write(&path, self.csv()) {
            Ok(()) => (format!("Exported {n} calls to {}", path.display()), false),
            Err(e) => (format!("Export failed: {e}"), true),
        });
    }

    pub fn ui(&mut self, ui: &mut Ui) {
        self.tick(SystemTime::now());
        ui.horizontal_wrapped(|ui| {
            ui.add(egui::TextEdit::singleline(&mut self.search).id_salt("calls-search").hint_text("Search").desired_width(160.0))
                .widget_info(|| egui::WidgetInfo::labeled(egui::Role::TextInput, true, "Search calls"));
            ui.checkbox(&mut self.only_active, "Active").on_hover_text("Show only the calls that are on the air now");
            ui.checkbox(&mut self.only_kept, "Kept").on_hover_text("Show only the calls marked Keep");
            let name = |s: Sort| match s {
                Sort::ActiveNewest => "Active, newest",
                Sort::Newest => "Newest",
                Sort::Longest => "Longest",
            };
            let sort = egui::ComboBox::from_id_salt("calls-sort").selected_text(name(self.sort)).show_ui(ui, |ui| {
                for s in [Sort::ActiveNewest, Sort::Newest, Sort::Longest] {
                    ui.selectable_value(&mut self.sort, s, name(s));
                }
            });
            // the box has no label of its own: name it for screen readers
            sort.response.on_hover_text("Order of the calls").widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Sort"));
            if ui.add_enabled(!self.is_empty(), egui::Button::new("Export…")).on_hover_text("Save the shown calls as CSV").clicked() {
                self.export();
            }
            if ui.add_enabled(!self.is_empty(), egui::Button::new("Clear")).on_hover_text("Remove the calls that are not marked Keep").clicked() {
                self.clear();
            }
        });
        let shown = self.visible();
        ui.horizontal(|ui| {
            ui.weak(if shown.len() == self.len() { format!("{} calls", self.len()) } else { format!("{} of {} calls", shown.len(), self.len()) });
            if let Some((m, err)) = &self.message {
                if *err {
                    ui.colored_label(ui.visuals().error_fg_color, m);
                } else {
                    ui.weak(m);
                }
            }
        });
        if self.is_empty() {
            ui.weak("No calls yet. The digital voice modes (P25, DMR, NXDN, TETRA ...) list each call here: who talks to whom, for how long, and whether it is encrypted.");
            return;
        }
        if self.selected.is_none_or(|id| self.find(id).is_none()) {
            self.selected = shown.first().copied();
        }
        let details_h = if self.selected.is_some() { 230.0 } else { 0.0 };
        let list_h = (ui.available_height() - details_h).max(80.0);
        let row_h = ui.text_style_height(&egui::TextStyle::Body) + 4.0;
        egui::ScrollArea::both().id_salt("calls-list").max_height(list_h).auto_shrink([false, false]).show_rows(
            ui,
            row_h,
            shown.len() + 1,
            |ui, range| {
                egui::Grid::new("calls-grid").num_columns(5).striped(true).min_row_height(row_h - 4.0).show(ui, |ui| {
                    for r in range {
                        if r == 0 {
                            for h in ["Start (UTC)", "Name", "Length", "Events", "State"] {
                                ui.label(RichText::new(h).strong());
                            }
                            ui.end_row();
                            continue;
                        }
                        let Some(c) = shown.get(r - 1).and_then(|id| self.find(*id)) else {
                            continue;
                        };
                        let id = c.id;
                        let sel = self.selected == Some(id);
                        let mut name = format!("{}, {:.0} s", c.name(), c.length_s());
                        if c.keep {
                            name.push_str("  [kept]");
                        }
                        let color = state_color(ui, c);
                        let clicked = ui.selectable_label(sel, RichText::new(start_text(c.start)).monospace()).clicked()
                            | ui.selectable_label(sel, name).clicked();
                        ui.monospace(length_text(c.length_s()));
                        ui.monospace(c.events.to_string());
                        ui.colored_label(color, c.state());
                        ui.end_row();
                        if clicked {
                            self.selected = Some(id);
                        }
                    }
                });
            },
        );
        if let Some(id) = self.selected {
            ui.separator();
            self.details(ui, id);
        }
    }

    fn details(&mut self, ui: &mut Ui, id: u64) {
        let Some(c) = self.find_mut(id) else {
            return;
        };
        egui::ScrollArea::vertical().id_salt("call-details").auto_shrink([false, false]).show(ui, |ui| {
            ui.label(RichText::new(format!("{}, {:.0} s", c.name(), c.length_s())).strong());
            ui.weak(format!("{} UTC  -  {}{}", start_text(c.start), length_text(c.length_s()), if c.active { "  (on the air)" } else { "" }));
            ui.checkbox(&mut c.keep, "Keep (never delete)").on_hover_text("A kept call stays when the list is full and when you press Clear");
            let to = match (c.group, known(&c.to)) {
                (true, true) => format!("TG {}", c.to),
                (false, true) => c.to.clone(),
                _ => "not known".into(),
            };
            ui.label(format!("From: {}", if known(&c.from) { c.from.as_str() } else { "not known" }));
            ui.label(format!("To: {to}"));
            if !c.slot.is_empty() {
                ui.label(format!("Slot: {}", c.slot));
            }
            if !c.channel.is_empty() {
                match c.channel_hz {
                    Some(f) => ui.label(format!("Channel (from the grant): {} ({:.5} MHz)", c.channel, f / 1e6)),
                    None => ui.label(format!("Channel (from the grant): {}", c.channel)),
                };
            }
            if c.elsewhere() {
                ui.weak(elsewhere_text(&c.channel, c.channel_hz));
            }
            if let Some(e) = c.errors_pct {
                ui.label(format!("Errors {e:.1} %")).on_hover_text("Bit errors that the receiver found in the frames of this call");
            }
            ui.label(format!("Events: {}", c.events));
            if c.encrypted {
                ui.colored_label(Color32::from_rgb(230, 170, 60), "Encrypted: the call is listed but never decoded.");
            }
            ui.add(egui::TextEdit::singleline(&mut c.note).id_salt(("call-note", id)).hint_text("Note").desired_width(f32::INFINITY));
            ui.add(egui::TextEdit::singleline(&mut c.tags).id_salt(("call-tags", id)).hint_text("Tags").desired_width(f32::INFINITY));
            if !c.details.is_empty() {
                egui::Grid::new(("call-fields", id)).num_columns(2).show(ui, |ui| {
                    for (k, v) in &c.details {
                        ui.weak(k);
                        ui.monospace(v);
                        ui.end_row();
                    }
                });
            }
        });
    }
}

/// Why a granted call was not played, and what makes the program go there by itself.
pub(super) fn elsewhere_text(channel: &str, hz: Option<f64>) -> String {
    let follow = "Follow calls (above the spectrum) goes to calls like this by itself, and with a radio it also \
                  retunes for a call outside the capture.";
    match hz {
        Some(f) => format!(
            "The network put this call on channel {channel} ({:.5} MHz), not on the frequency you were listening to, \
             so it was not played. {follow}",
            f / 1e6
        ),
        None => format!(
            "The network put this call on channel {channel}, not on the frequency you were listening to, so it was not \
             played, and it did not say which frequency channel {channel} is. {follow} It learns where a channel is \
             when a call on it is heard in the span (Whole span), and works out the others once two are known \
             (Scan > Trunking follower lists them)."
        ),
    }
}
