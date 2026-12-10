// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `scan_watchlists`: the Watchlists window, as the C++ one
//! (app/watchlist/watchlist_ui.cpp): the lists, the alert limits with
//! quiet hours, and the history of the alerts. plane-alert-db imports as
//! one list for each category.

use super::*;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Tab {
    #[default]
    Lists,
    Alerts,
    History,
}

#[derive(Default)]
pub(super) struct WatchPanel {
    pub(super) w: Watcher,
    /// Problems of the push channels (the newest last).
    notes: VecDeque<String>,
    edit_values: Vec<String>,
    tab: Tab,
    pub(super) status: String,
}

/// "08:30" from minutes after midnight.
fn hhmm(min: u32) -> String {
    format!("{:02}:{:02}", min / 60 % 24, min % 60)
}

/// What the History table says about an alert.
pub(super) fn outcome(h: &watchlist::Hit) -> &'static str {
    match (h.delivered, h.why.as_str()) {
        (true, _) => "alert shown",
        (false, "quiet hours") => "held back: quiet hours",
        (false, _) => "held back: rate limit",
    }
}

impl WatchPanel {
    /// Read a plane-alert-db file: its lists come in place of the lists
    /// of the import before.
    pub(super) fn import_plane_alert(&mut self, csv: &str) {
        match watchlist::parse_plane_alert(csv) {
            Ok(v) => {
                let lists = watchlist::plane_alert_lists(&v);
                let cats = lists.len();
                let n = watchlist::replace_plane_alert_lists(&mut self.w.lists, lists);
                self.edit_values.clear();
                self.status = format!(
                    "plane-alert-db: {n} aircraft in {cats} lists. Tick the categories that you want alerts for."
                );
            }
            Err(e) => self.status = format!("plane-alert-db: {e}"),
        }
    }

    fn lists_ui(&mut self, ui: &mut Ui) {
        if self.edit_values.len() != self.w.lists.len() {
            self.edit_values = self
                .w
                .lists
                .iter()
                .map(|l| {
                    if watchlist::is_plane_alert_list(l) {
                        String::new()
                    } else {
                        watchlist::join_values(&l.values)
                    }
                })
                .collect();
        }
        let mut remove = None;
        egui::ScrollArea::vertical()
            .id_salt("watch_lists")
            .max_height(360.0)
            .show(ui, |ui| {
                for (i, l) in self.w.lists.iter_mut().enumerate() {
                    ui.separator();
                    if watchlist::is_plane_alert_list(l) {
                        // thousands of addresses: a line, not an editor
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut l.enabled, &l.name);
                            ui.weak(format!("{} aircraft", l.values.len()));
                            if ui.small_button("Remove").clicked() {
                                remove = Some(i);
                            }
                        });
                        continue;
                    }
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut l.enabled, "");
                        ui.text_edit_singleline(&mut l.name);
                        egui::ComboBox::from_id_salt(("watch_kind", i))
                            .selected_text(l.kind.name())
                            .show_ui(ui, |ui| {
                                for k in WatchKind::ALL {
                                    ui.selectable_value(&mut l.kind, k, k.name());
                                }
                            });
                        if l.kind == WatchKind::Frequency {
                            let mut khz = l.tol_hz / 1000.0;
                            if ui
                                .add(
                                    egui::DragValue::new(&mut khz)
                                        .range(0.0..=10_000.0)
                                        .speed(0.5)
                                        .prefix("within ")
                                        .suffix(" kHz"),
                                )
                                .changed()
                            {
                                l.tol_hz = khz * 1000.0;
                            }
                        }
                        if ui.small_button("Remove").clicked() {
                            remove = Some(i);
                        }
                    });
                    ui.label("Values (one per line or comma separated; a trailing * is a prefix):");
                    if ui
                        .add(
                            egui::TextEdit::multiline(&mut self.edit_values[i])
                                .desired_rows(2)
                                .desired_width(f32::INFINITY),
                        )
                        .changed()
                    {
                        l.values = watchlist::split_values(&self.edit_values[i]);
                    }
                }
            });
        if let Some(i) = remove {
            self.w.lists.remove(i);
            self.edit_values.remove(i);
        }
        ui.separator();
        ui.horizontal(|ui| {
            if ui.button("Add a list").clicked() {
                self.w.lists.push(WatchList { id: format!("list{}", self.w.lists.len() + 1), ..WatchList::default() });
            }
            if ui
                .button("Import plane-alert-db…")
                .on_hover_text("plane-alert-db.csv (github.com/sdr-enthusiasts/plane-alert-db): one list for each category (military, government, police, historic ...), all off until you tick them. A new import comes in place of the old one.")
                .clicked()
                && let Some(path) = rfd::FileDialog::new().set_title("Import plane-alert-db").add_filter("CSV", &["csv"]).pick_file()
            {
                match std::fs::read(&path) {
                    Ok(b) if b.len() <= 64_000_000 => self.import_plane_alert(&String::from_utf8_lossy(&b)),
                    Ok(_) => self.status = "The file is too large.".into(),
                    Err(e) => self.status = format!("cannot read {}: {e}", path.display()),
                }
            }
        });
    }

    fn alerts_ui(&mut self, ui: &mut Ui) {
        let s = &mut self.w.settings;
        ui.horizontal(|ui| {
            ui.label("Most alerts per hour (0: no limit)");
            ui.add(egui::DragValue::new(&mut s.max_per_hour).range(0..=10_000));
        });
        ui.horizontal(|ui| {
            ui.label("Same station again after");
            let mut min = s.cooldown_s / 60.0;
            if ui
                .add(
                    egui::DragValue::new(&mut min)
                        .range(0.0..=1440.0)
                        .speed(0.5)
                        .suffix(" min"),
                )
                .changed()
            {
                s.cooldown_s = min * 60.0;
            }
        });
        ui.checkbox(
            &mut s.quiet_on,
            "Quiet hours (no alerts, still listed in the history)",
        );
        if s.quiet_on {
            ui.horizontal(|ui| {
                ui.label("From");
                ui.add(
                    egui::DragValue::new(&mut s.quiet_start_min)
                        .range(0..=1439)
                        .speed(5)
                        .custom_formatter(|v, _| hhmm(v as u32)),
                );
                ui.label("until");
                ui.add(
                    egui::DragValue::new(&mut s.quiet_end_min)
                        .range(0..=1439)
                        .speed(5)
                        .custom_formatter(|v, _| hhmm(v as u32)),
                );
                let mut h = f64::from(s.tz_offset_s) / 3600.0;
                if ui
                    .add(
                        egui::DragValue::new(&mut h)
                            .range(-14.0..=14.0)
                            .speed(0.25)
                            .prefix("UTC ")
                            .custom_formatter(|v, _| format!("{v:+}")),
                    )
                    .on_hover_text("Your time zone: local time minus UTC, in hours")
                    .changed()
                {
                    s.tz_offset_s = (h * 3600.0) as i32;
                }
            });
        }
        if !self.notes.is_empty() {
            ui.separator();
            for n in self.notes.iter().rev().take(8) {
                ui.weak(n);
            }
        }
    }

    fn history_ui(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.weak(format!("{} alerts sent", self.w.alerts_sent()));
            if ui.small_button("Clear").clicked() {
                self.w.clear_history();
            }
        });
        let h = self.w.history();
        if h.is_empty() {
            ui.weak("Nothing on a list was heard yet.");
            return;
        }
        let row_h = ui.text_style_height(&egui::TextStyle::Body) + 2.0;
        egui::ScrollArea::both()
            .id_salt("watch_history")
            .max_height(360.0)
            .auto_shrink([false, true])
            .show_rows(ui, row_h, h.len(), |ui, range| {
                ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                egui::Grid::new("watch_history_grid")
                    .striped(true)
                    .show(ui, |ui| {
                        // the newest first
                        for hit in h.iter().rev().skip(range.start).take(range.len()) {
                            ui.monospace(clock(hit.time));
                            ui.label(&hit.list);
                            ui.label(format!("{} {}", hit.ident, hit.summary));
                            if hit.delivered {
                                ui.label(outcome(hit));
                            } else {
                                ui.weak(outcome(hit));
                            }
                            ui.end_row();
                        }
                    });
            });
    }
}

impl Panel for WatchPanel {
    fn id(&self) -> &'static str {
        "scan_watchlists"
    }
    fn title(&self) -> &str {
        "Watchlists"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if self.w.lists.is_empty() || cx.new_decodes.is_empty() {
            return;
        }
        let now = wall_now();
        for ev in decode_events(cx) {
            for a in self.w.process(&ev, now) {
                if a.hit.delivered && !a.requests.is_empty() {
                    push_row(
                        &mut self.notes,
                        format!(
                            "{} {}: push sending is not in this build",
                            clock(now),
                            a.title
                        ),
                    );
                }
                for e in &a.errors {
                    push_row(&mut self.notes, format!("{} {e}", clock(now)));
                }
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.checkbox(&mut self.w.settings.enabled, "Watch for these")
            .on_hover_text("An alert comes when something on a list that is on is heard");
        ui.horizontal(|ui| {
            ui.selectable_value(
                &mut self.tab,
                Tab::Lists,
                format!("Lists ({})", self.w.lists.len()),
            );
            ui.selectable_value(&mut self.tab, Tab::Alerts, "Alerts");
            ui.selectable_value(
                &mut self.tab,
                Tab::History,
                format!("History ({})", self.w.history_len()),
            );
        });
        if !self.status.is_empty() {
            ui.weak(&self.status);
        }
        match self.tab {
            Tab::Lists => self.lists_ui(ui),
            Tab::Alerts => self.alerts_ui(ui),
            Tab::History => self.history_ui(ui),
        }
    }
    fn save(&self) -> Option<String> {
        Some(watchlist::to_json(&self.w.lists, &self.w.settings))
    }
    fn load(&mut self, saved: &str) {
        if let Ok((l, s)) = watchlist::from_json(saved) {
            self.w = Watcher::new(l, s);
            self.edit_values.clear();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CSV: &str = "$ICAO,$Registration,$Operator,$Type,$ICAO Type,#CMPG,$Tag 1,$#Tag 2,$#Tag 3,Category,$#Link\nAE01C5,92-9000,USAF,VC-25A,B742,Mil,VIP,,,USAF,\n43C6F4,ZZ336,RAF,Voyager,A332,Mil,Tanker,,,Royal Air Force,\n";

    #[test]
    fn plane_alert_import_and_history() {
        let mut p = WatchPanel::default();
        p.import_plane_alert("nothing");
        assert!(p.status.contains("ICAO") && p.w.lists.is_empty());
        p.import_plane_alert(CSV);
        assert_eq!(p.w.lists.len(), 2);
        assert!(p.status.contains("2 aircraft in 2 lists"), "{}", p.status);
        // the settings keep the lists; a second import does not double them
        let saved = p.save().unwrap();
        let mut q = WatchPanel::default();
        q.load(&saved);
        q.import_plane_alert(CSV);
        assert_eq!(q.w.lists.len(), 2);

        q.w.settings.enabled = true;
        q.w.lists.iter_mut().for_each(|l| l.enabled = true);
        let plane = Event::new("adsb.decode").str("hex", "AE01C5");
        assert_eq!(q.w.process(&plane, 1000.0).len(), 1);
        let h = q.w.history();
        assert_eq!((h.len(), q.w.history_len()), (1, 1));
        assert_eq!(outcome(&h[0]), "alert shown");
        let held = watchlist::Hit {
            delivered: false,
            why: "quiet hours".into(),
            ..h[0].clone()
        };
        assert_eq!(outcome(&held), "held back: quiet hours");
        assert_eq!(hhmm(8 * 60 + 5), "08:05");
    }
}
