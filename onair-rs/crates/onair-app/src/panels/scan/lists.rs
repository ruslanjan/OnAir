// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `scan_lists`: the Lists tab of the Scan page. The hunt list
//! (`onair_scan::lists::ScanList`, typed as CSV) grouped by mode on the
//! left, its items on the right, "Hunt this list", and the CSV editor. The
//! lists from the memory tags and the band plan ranges of a country are not
//! ported.

use super::super::{Panel, PanelCtx, PanelGroup};
use super::shared::Sh;
use egui::{RichText, Ui};
use onair_scan::lists::ScanList;
use std::collections::BTreeMap;

pub(super) struct ListsPanel {
    sh: Sh,
    /// The group shown ("": all items).
    group: String,
}

impl ListsPanel {
    pub(super) fn new(sh: Sh) -> Self {
        ListsPanel {
            sh,
            group: String::new(),
        }
    }
}

/// The items of each mode ("" for the items with no mode).
pub(super) fn groups(list: &ScanList) -> BTreeMap<String, usize> {
    let mut m = BTreeMap::new();
    for it in &list.items {
        *m.entry(it.mode.clone()).or_insert(0) += 1;
    }
    m
}

impl Panel for ListsPanel {
    fn id(&self) -> &'static str {
        "scan_lists"
    }
    fn title(&self) -> &str {
        "Scan lists"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let (list, bad) = ScanList::from_csv("Hunt list", &self.sh.get().list_csv);
        let groups = groups(&list);
        if !self.group.is_empty() && !groups.contains_key(&self.group) {
            self.group.clear();
        }
        ui.horizontal_top(|ui| {
            ui.group(|ui| {
                ui.set_min_width(200.0);
                ui.vertical(|ui| {
                    if ui
                        .selectable_label(
                            self.group.is_empty(),
                            format!("Hunt list  {}", list.items.len()),
                        )
                        .clicked()
                    {
                        self.group.clear();
                    }
                    for (mode, n) in &groups {
                        let name = if mode.is_empty() {
                            "(no mode)"
                        } else {
                            mode.as_str()
                        };
                        if ui
                            .selectable_label(
                                self.group == *mode && !mode.is_empty(),
                                format!("    {name}  {n}"),
                            )
                            .clicked()
                        {
                            self.group = mode.clone();
                        }
                    }
                });
            });
            ui.vertical(|ui| {
                let items: Vec<_> = list
                    .items
                    .iter()
                    .filter(|i| self.group.is_empty() || i.mode == self.group)
                    .collect();
                ui.horizontal(|ui| {
                    ui.label(format!("Items {}", items.len()));
                    if ui
                        .add_enabled(!items.is_empty(), egui::Button::new("Hunt this list"))
                        .on_hover_text("Start the hunt (Hunt tab) on these items")
                        .clicked()
                    {
                        self.sh.get().hunt_request = Some(self.group.clone());
                    }
                    if bad > 0 {
                        ui.label(RichText::new(format!("{bad} bad lines skipped")).weak());
                    }
                });
                egui::Grid::new("scan-list-items")
                    .striped(true)
                    .num_columns(4)
                    .spacing([18.0, 2.0])
                    .show(ui, |ui| {
                        for h in ["Frequency", "Mode", "Name", "Step"] {
                            ui.label(RichText::new(h).strong());
                        }
                        ui.end_row();
                        for it in &items {
                            if it.is_range() {
                                ui.label(format!(
                                    "{:.4} - {:.4} MHz",
                                    it.lo_hz / 1e6,
                                    it.hi_hz / 1e6
                                ));
                            } else {
                                ui.label(format!("{:.4} MHz", it.freq_hz / 1e6));
                            }
                            ui.label(&it.mode);
                            ui.label(&it.name);
                            ui.label(if it.is_range() {
                                format!(
                                    "{} kHz",
                                    (if it.step_hz > 0.0 {
                                        it.step_hz
                                    } else {
                                        list.step_hz
                                    }) / 1e3
                                )
                            } else {
                                String::new()
                            });
                            ui.end_row();
                        }
                    });
            });
        });
        egui::CollapsingHeader::new("Edit the list (CSV)")
            .id_salt("scan-lists-csv")
            .show(ui, |ui| {
                ui.label(
                    RichText::new("freq_mhz,mode,name  or  lo_mhz-hi_mhz,mode,name,step_khz")
                        .weak(),
                );
                ui.add(
                    egui::TextEdit::multiline(&mut self.sh.get().list_csv)
                        .code_editor()
                        .desired_rows(8)
                        .desired_width(f32::INFINITY),
                );
            });
        ui.label(
            RichText::new(
                "Not ported yet: lists from the memory tags and the band plan ranges of a country.",
            )
            .weak(),
        );
    }
}
