// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The window of the SSB conversations: the list, the timeline and the settings.

use super::{BANDS, SsbPanel, lock};
use crate::panels::PanelCtx;
use egui::{Color32, RichText, Ui};
use rusty_air_sdr_tools::ssbconv::{Conversation, Side, SortBy, s_text};
use std::sync::atomic::Ordering;

/// "45s", "3m 05s", "2h 10m".
pub(super) fn age_text(s: f64) -> String {
    let s = s.max(0.0);
    if s < 90.0 {
        format!("{}s", s as i64)
    } else if s < 5400.0 {
        format!("{}m {:02}s", (s / 60.0) as i64, (s % 60.0) as i64)
    } else {
        format!("{}h {:02}m", (s / 3600.0) as i64, ((s % 3600.0) / 60.0) as i64)
    }
}

const SORTS: [(SortBy, &str); 4] =
    [(SortBy::Activity, "Activity"), (SortBy::Strength, "Strength"), (SortBy::Start, "Newest"), (SortBy::Frequency, "Frequency")];

impl SsbPanel {
    pub(super) fn draw(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let now = self.now();
        ui.horizontal_wrapped(|ui| {
            let find = ui.checkbox(&mut self.s.scan_on, "Find SSB conversations").on_hover_text(
                "Search the captured span for SSB voice. The search runs while this window is open, and while it listens or records by itself; it uses the processor, the more the wider the capture.",
            );
            if find.changed() {
                self.apply();
            }
            if ui.button(if self.demo { "Stop demo" } else { "Demo" }).clicked() {
                if self.demo { self.stop_demo() } else { self.start_demo() }
            }
            ui.checkbox(&mut self.auto.enabled, "Auto-listen to the best active conversation");
            ui.checkbox(&mut self.auto.hold, "Hold");
            if ui.add_enabled(self.listening.is_some(), egui::Button::new("Skip")).on_disabled_hover_text("Not listening to a conversation").clicked()
                && let Some(id) = self.listening
            {
                self.auto.skip(id);
                self.listening = None;
            }
            if self.listening.is_some() && ui.button("Stop listening").clicked() {
                self.listening = None;
                self.auto.enabled = false;
            }
        });
        if !self.note.is_empty() {
            ui.label(RichText::new(&self.note).color(Color32::from_rgb(240, 190, 60)));
        }
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt("ssb_band").selected_text(BANDS[self.v.band]).show_ui(ui, |ui| {
                for (i, b) in BANDS.iter().enumerate() {
                    ui.selectable_value(&mut self.v.band, i, *b);
                }
            });
            egui::ComboBox::from_id_salt("ssb_side").selected_text(["USB and LSB", "USB", "LSB"][self.v.side]).show_ui(ui, |ui| {
                for (i, n) in ["USB and LSB", "USB", "LSB"].iter().enumerate() {
                    ui.selectable_value(&mut self.v.side, i, *n);
                }
            });
            let mins = ["Any strength", "S1 and up", "S3 and up", "S5 and up", "S7 and up"];
            egui::ComboBox::from_id_salt("ssb_mins").selected_text(mins[self.v.min_s.div_ceil(2).min(4)]).show_ui(ui, |ui| {
                for (i, n) in mins.iter().enumerate() {
                    ui.selectable_value(&mut self.v.min_s, if i == 0 { 0 } else { i * 2 - 1 }, *n);
                }
            });
            ui.checkbox(&mut self.v.active_only, "Active only");
            ui.checkbox(&mut self.v.hide_ended, "Hide ended");
            ui.checkbox(&mut self.v.fav_only, "Favourites");
            ui.checkbox(&mut self.v.show_muted, "Show ignored");
            egui::ComboBox::from_id_salt("ssb_short")
                .selected_text(if self.v.hide_short > 0.0 {
                    format!("Hide under {} s", self.v.hide_short)
                } else {
                    "Show short ones".into()
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.v.hide_short, 0.0, "Show short ones");
                    for s in [5.0, 15.0, 60.0] {
                        ui.selectable_value(&mut self.v.hide_short, s, format!("Hide under {s} s"));
                    }
                });
            ui.label("Sort");
            egui::ComboBox::from_id_salt("ssb_sort").selected_text(SORTS.iter().find(|s| s.0 == self.v.sort).map_or("", |s| s.1)).show_ui(
                ui,
                |ui| {
                    for (s, n) in SORTS {
                        ui.selectable_value(&mut self.v.sort, s, n);
                    }
                },
            );
        });
        ui.horizontal(|ui| {
            for (i, n) in ["Conversations", "Timeline", "Settings"].iter().enumerate() {
                ui.selectable_value(&mut self.v.tab, i, *n);
            }
        });
        ui.separator();
        match self.v.tab {
            0 => self.list_tab(ui, cx, now),
            1 => self.timeline_tab(ui, now),
            _ => self.settings_tab(ui),
        }
    }

    fn list_tab(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>, now: f64) {
        let rows: Vec<Conversation> = lock(&self.core).book.list(&self.v.filter(), self.v.sort);
        if rows.is_empty() {
            if !self.demo && !cx.snapshot.running {
                ui.label(
                    "Start a radio on a shortwave band (a wide span shows the most), or press Demo to see how it looks. \
                     SSB voice that is found appears here by itself.",
                );
            } else if self.demo_busy.load(Ordering::SeqCst) {
                ui.weak("Preparing the demo signals...");
            } else {
                ui.label(
                    "Listening to the whole span for SSB voice. Conversations show up here as soon as someone talks; \
                     nothing found yet or the filters hide everything.",
                );
            }
            return;
        }
        let mut action: Option<(u32, u8)> = None;
        egui::ScrollArea::both().id_salt("ssb_list").show(ui, |ui| {
            egui::Grid::new("ssb_list_g").striped(true).num_columns(12).show(ui, |ui| {
                for h in ["", "Frequency", "Band", "Kind", "Overs", "Speakers", "Talk", "Strength", "Started", "Last voice", "", ""] {
                    ui.strong(h);
                }
                ui.end_row();
                for c in &rows {
                    if ui.small_button(if c.favorite { "*" } else { "-" }).on_hover_text("Favourite").clicked() {
                        action = Some((c.id, 0));
                    }
                    let lab = RichText::new(c.label());
                    ui.label(if c.active && !c.ended { lab.color(Color32::from_rgb(80, 215, 100)) } else { lab });
                    ui.label(format!("{} {}", c.band, c.service));
                    ui.label(c.kind.name());
                    ui.label(c.overs.to_string());
                    ui.label(c.speakers.to_string());
                    ui.label(age_text(c.talk_sec));
                    ui.label(s_text(c.snr_db));
                    ui.label(age_text(now - c.start_t) + " ago");
                    ui.label(age_text(now - c.last_voice_t) + " ago");
                    let me = self.listening == Some(c.id);
                    ui.horizontal(|ui| {
                        if ui.small_button(if me { "Listening" } else { "Listen" }).clicked() {
                            action = Some((c.id, 1));
                        }
                        if ui.small_button(if c.recording { "Rec on" } else { "Rec" }).clicked() {
                            action = Some((c.id, 2));
                        }
                    });
                    if ui.small_button(if c.muted { "Unmute" } else { "Ignore" }).clicked() {
                        action = Some((c.id, 3));
                    }
                    ui.end_row();
                }
            });
        });
        if let Some((id, what)) = action {
            self.act(id, what, cx, now);
        }
    }

    /// A button of a row: 0 star, 1 listen, 2 record, 3 ignore.
    pub(super) fn act(&mut self, id: u32, what: u8, cx: &mut PanelCtx<'_>, now: f64) {
        let Some(c) = lock(&self.core).book.find(id).cloned() else { return };
        match what {
            0 => {
                lock(&self.core).book.set_favorite(id, !c.favorite);
                self.keep_lists();
            }
            1 if self.listening == Some(id) => {
                self.listening = None;
                self.auto.enabled = false;
            }
            1 => {
                if self.listen(id, cx) {
                    self.auto.select(id, now);
                }
            }
            2 => {
                let mut core = lock(&self.core);
                core.book.set_recording(id, !c.recording);
                if c.recording {
                    core.finish(id);
                }
            }
            _ => {
                lock(&self.core).book.set_muted(id, !c.muted);
                self.keep_lists();
            }
        }
    }

    fn timeline_tab(&mut self, ui: &mut Ui, now: f64) {
        ui.horizontal(|ui| {
            ui.label("Show the last");
            for h in [0.25, 1.0, 3.0, 12.0, 24.0] {
                ui.selectable_value(&mut self.v.timeline_hours, h, if h < 1.0 { "15 min".to_string() } else { format!("{h} h") });
            }
        });
        let hours = self.v.timeline_hours.max(0.1);
        let rows = lock(&self.core).book.timeline(now, hours);
        if rows.is_empty() {
            ui.weak("No voice in this time.");
            return;
        }
        let t0 = now - hours * 3600.0;
        egui::ScrollArea::vertical().id_salt("ssb_tl").show(ui, |ui| {
            for r in rows {
                ui.horizontal(|ui| {
                    ui.add_sized([140.0, 16.0], egui::Label::new(RichText::new(&r.label).monospace()));
                    let w = ui.available_width().max(60.0);
                    let (rect, _) = ui.allocate_exact_size(egui::vec2(w, 14.0), egui::Sense::hover());
                    let p = ui.painter();
                    p.rect_filled(rect, 2.0, Color32::from_gray(40));
                    for b in &r.bars {
                        let x0 = rect.left() + ((b.t0 - t0) / (hours * 3600.0)) as f32 * w;
                        let x1 = (rect.left() + ((b.t1 - t0) / (hours * 3600.0)) as f32 * w).max(x0 + 1.5);
                        let col = match (b.favorite, b.side) {
                            (true, _) => Color32::from_rgb(240, 200, 60),
                            (_, Side::Lsb) => Color32::from_rgb(90, 160, 240),
                            _ => Color32::from_rgb(80, 210, 120),
                        };
                        p.rect_filled(egui::Rect::from_x_y_ranges(x0..=x1.min(rect.right()), rect.y_range()), 1.0, col);
                    }
                });
            }
        });
    }

    fn settings_tab(&mut self, ui: &mut Ui) {
        let mut dirty = false;
        dirty |= ui.add(egui::Slider::new(&mut self.s.gap_sec, 5.0..=300.0).text("A conversation ends after silence of (s)")).changed();
        dirty |= ui.add(egui::Slider::new(&mut self.s.over_gap_sec, 0.5..=6.0).text("A new over starts after a pause of (s)")).changed();
        dirty |= ui.add(egui::Slider::new(&mut self.s.tol_hz, 30.0..=300.0).text("Same frequency within (Hz)")).changed();
        dirty |= ui.checkbox(&mut self.s.auto_record, "Record every new conversation automatically").changed();
        if dirty {
            self.apply();
        }
        let dir = self.data_dir().join("ssb-conversations");
        ui.weak(format!("Recorded conversations go to {} as WAV files.", dir.display()));
        ui.horizontal(|ui| {
            for (label, ext) in [("Export list (CSV)", "csv"), ("Export list (JSON)", "json")] {
                if ui.button(label).clicked() {
                    self.note = self.export(ext);
                }
            }
            let any = !lock(&self.core).book.is_empty();
            if ui.add_enabled(any, egui::Button::new("Clear the list")).on_disabled_hover_text("Nothing here yet").clicked() {
                lock(&self.core).clear();
                self.listening = None;
            }
        });
        let clips = lock(&self.core).clips.len();
        if clips > 0 {
            ui.label(format!("{clips} clips written in this run."));
        }
    }

    /// Write the list to the data folder; the result text.
    pub(super) fn export(&self, ext: &str) -> String {
        let text = {
            let c = lock(&self.core);
            if ext == "csv" { c.book.to_csv() } else { c.book.to_json() }
        };
        let path = self.data_dir().join("ssb-conversations").join(format!("conversations.{ext}"));
        let _ = std::fs::create_dir_all(path.parent().unwrap_or(self.data_dir()));
        match std::fs::write(&path, text) {
            Ok(()) => format!("Saved {}", path.display()),
            Err(e) => format!("Could not save {}: {e}", path.display()),
        }
    }
}
