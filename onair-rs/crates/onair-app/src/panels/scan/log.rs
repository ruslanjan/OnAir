// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `scan_log`: the Log tab of the Scan page. Every hit of the Sweep (a
//! channel that went quiet) and of the Hunt as a row (time, frequency,
//! mode, proof, duration, radio, tags) with a search box, a mode filter,
//! the sort, "Open hit log" (a file of the hunt) and "Save results" (CSV).

use super::super::{Panel, PanelCtx, PanelGroup};
use super::shared::Sh;
use egui::{RichText, Ui};
use onair_scan::hitlog::{self, HitLogFile, HitRecord};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Sort {
    Time,
    Frequency,
    Duration,
}

pub(super) struct LogPanel {
    sh: Sh,
    search: String,
    /// The mode shown ("": all).
    mode: String,
    sort: Sort,
    desc: bool,
    note: String,
}

impl LogPanel {
    pub(super) fn new(sh: Sh) -> Self {
        LogPanel {
            sh,
            search: String::new(),
            mode: String::new(),
            sort: Sort::Time,
            desc: true,
            note: String::new(),
        }
    }
}

/// The rows that match the search and the mode, sorted.
pub(super) fn view<'a>(
    rows: impl Iterator<Item = &'a HitRecord>,
    search: &str,
    mode: &str,
    sort: Sort,
    desc: bool,
) -> Vec<&'a HitRecord> {
    let q = search.trim().to_lowercase();
    let mut v: Vec<&HitRecord> = rows
        .filter(|r| mode.is_empty() || r.mode == mode)
        .filter(|r| {
            q.is_empty()
                || format!("{:.4}", r.freq_hz / 1e6).contains(&q)
                || r.mode.to_lowercase().contains(&q)
                || r.proof.to_lowercase().contains(&q)
                || r.tags.iter().any(|t| t.to_lowercase().contains(&q))
        })
        .collect();
    v.sort_by(|a, b| match sort {
        Sort::Time => a.at_ms.cmp(&b.at_ms),
        Sort::Frequency => a.freq_hz.total_cmp(&b.freq_hz),
        Sort::Duration => a.duration_ms.cmp(&b.duration_ms),
    });
    if desc {
        v.reverse();
    }
    v
}

impl Panel for LogPanel {
    fn id(&self) -> &'static str {
        "scan_log"
    }
    fn title(&self) -> &str {
        "Scan log"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let mut sh = self.sh.get();
        let mut modes: Vec<String> = sh.log.iter().map(|r| r.mode.clone()).collect();
        modes.sort();
        modes.dedup();
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.search)
                    .hint_text("Search frequency, mode, tag")
                    .desired_width(240.0),
            );
            egui::ComboBox::from_id_salt("scan-log-mode")
                .selected_text(if self.mode.is_empty() {
                    "All modes"
                } else {
                    self.mode.as_str()
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.mode, String::new(), "All modes");
                    for m in &modes {
                        ui.selectable_value(&mut self.mode, m.clone(), m);
                    }
                });
            egui::ComboBox::from_id_salt("scan-log-sort")
                .selected_text(format!("{:?}", self.sort))
                .show_ui(ui, |ui| {
                    for s in [Sort::Time, Sort::Frequency, Sort::Duration] {
                        ui.selectable_value(&mut self.sort, s, format!("{s:?}"));
                    }
                });
            ui.toggle_value(&mut self.desc, "Desc");
            if ui
                .button("Open hit log…")
                .on_hover_text("Read a hit log file of the hunt (JSON lines)")
                .clicked()
                && let Some(p) = rfd::FileDialog::new().set_title("Open hit log").pick_file()
            {
                let rows = HitLogFile::new(p).read_all();
                self.note = format!("{} hits read", rows.len());
                for r in rows {
                    sh.push_log(r);
                }
            }
            if ui.button("Save results…").clicked()
                && let Some(p) = rfd::FileDialog::new()
                    .set_title("Save the scan log")
                    .set_file_name("scan-log.csv")
                    .add_filter("CSV", &["csv"])
                    .save_file()
            {
                let rows: Vec<HitRecord> = view(
                    sh.log.iter(),
                    &self.search,
                    &self.mode,
                    self.sort,
                    self.desc,
                )
                .into_iter()
                .cloned()
                .collect();
                self.note = match std::fs::write(&p, hitlog::to_csv(&rows)) {
                    Ok(()) => format!("saved {}", p.display()),
                    Err(e) => format!("cannot write {}: {e}", p.display()),
                };
            }
            if ui.button("Clear").clicked() {
                sh.log.clear();
            }
        });
        if !self.note.is_empty() {
            ui.label(RichText::new(&self.note).weak());
        }
        let rows = view(
            sh.log.iter(),
            &self.search,
            &self.mode,
            self.sort,
            self.desc,
        );
        if rows.is_empty() {
            ui.label(RichText::new("No hits yet. The Sweep adds a row when a channel goes quiet; the Hunt adds a row for each hit.").weak());
            return;
        }
        egui::Grid::new("scan-log-rows")
            .striped(true)
            .num_columns(7)
            .spacing([18.0, 3.0])
            .show(ui, |ui| {
                for h in [
                    "Time",
                    "Frequency",
                    "Mode",
                    "Proof",
                    "Duration",
                    "Radio",
                    "Tags",
                ] {
                    ui.label(RichText::new(h).strong());
                }
                ui.end_row();
                for r in rows.iter().take(2000) {
                    ui.label(
                        RichText::new(
                            onair_scan::util::iso_utc_ms(r.at_ms)
                                .replace('T', " ")
                                .trim_end_matches('Z')
                                .to_owned(),
                        )
                        .monospace(),
                    );
                    ui.label(format!("{:.4}", r.freq_hz / 1e6));
                    ui.label(&r.mode);
                    ui.label(RichText::new(&r.proof).monospace());
                    ui.label(format!("{:.1} s", r.duration_ms as f64 / 1000.0));
                    ui.label(if r.radio >= 0 {
                        format!("R{}", r.radio)
                    } else {
                        "-".into()
                    });
                    ui.label(r.tags.join(", "));
                    ui.end_row();
                }
            });
    }
}
