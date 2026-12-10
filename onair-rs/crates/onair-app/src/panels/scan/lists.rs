// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `scan_lists`: the Lists tab of the Scan page (C++
//! `app/scan/lists_tab.cpp`). The lists on the left: the hunt list (typed
//! as CSV, grouped by mode), every memory, and one list per memory tag.
//! "Band ranges" adds the band plan ranges of a country (one service or
//! all) to the list. On the right the items, "Hunt this list", "Copy to
//! the hunt list" and the CSV editor. The memories and the band plans are
//! read from the data folder (`Reload` reads them again).

use super::super::{Panel, PanelCtx, PanelGroup};
use super::list_sources::{SERVICES, band_ranges, countries, memory_items, memory_tags, merge};
use super::shared::Sh;
use egui::{RichText, Ui};
use onair_scan::lists::{ListItem, ScanList};
use onair_store::bandplan::{Plan, Registry};
use onair_store::memory::{Memory, MemoryBank};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Which list is shown.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
enum Source {
    /// The hunt list (CSV); the String is a mode ("": all items).
    Csv(String),
    /// The memories with this tag ("": all memories).
    #[default]
    AllCsv,
    Memories(String),
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
struct Saved {
    source: Source,
    with_bands: bool,
    country: String,
    service: String,
}

pub(super) struct ListsPanel {
    sh: Sh,
    saved: Saved,
    /// Memories and band plans, read on first use.
    data: Option<(Vec<Memory>, Vec<Plan>, String)>,
}

impl ListsPanel {
    pub(super) fn new(sh: Sh) -> Self {
        ListsPanel { sh, saved: Saved::default(), data: None }
    }

    fn load_data(&mut self) {
        let root = onair_store::default_root();
        let mut bank = MemoryBank::default();
        let rep = bank.load(&root.join("memories.json"));
        let note = rep.error.map(|e| format!("memories.json: {e}")).unwrap_or_default();
        let reg = Registry::with_user_dir(&root.join("bandplans"));
        self.data = Some((bank.all().to_vec(), reg.plans().to_vec(), note));
    }

    /// Tests: give the memories and plans in place of the files.
    #[cfg(test)]
    fn set_data(&mut self, mems: Vec<Memory>, plans: Vec<Plan>) {
        self.data = Some((mems, plans, String::new()));
    }

    /// The items of the list shown, with the band ranges when asked.
    fn items(&self, csv: &ScanList) -> Vec<ListItem> {
        let (mems, plans) = self.data.as_ref().map_or((&[][..], &[][..]), |d| (&d.0[..], &d.1[..]));
        let base = match &self.saved.source {
            Source::AllCsv => csv.items.clone(),
            Source::Csv(m) => csv.items.iter().filter(|i| i.mode == *m).cloned().collect(),
            Source::Memories(tag) => memory_items(mems, tag),
        };
        let bands = if self.saved.with_bands { band_ranges(plans, &self.saved.country, &self.saved.service) } else { Vec::new() };
        merge(base, bands)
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
        if self.data.is_none() {
            self.load_data();
        }
        let (list, bad) = ScanList::from_csv("Hunt list", &self.sh.get().list_csv);
        let groups = groups(&list);
        let (mems, plans, note) = self.data.clone().unwrap_or_default();
        let tags = memory_tags(&mems);
        let cs = countries(&plans);
        if self.saved.country.is_empty()
            && let Some(c) = cs.first()
        {
            self.saved.country = c.clone();
        }
        ui.horizontal(|ui| {
            ui.toggle_value(&mut self.saved.with_bands, "Band ranges").on_hover_text("Add the band plan ranges of a country to the list");
            if self.saved.with_bands {
                egui::ComboBox::from_id_salt("lists-country").selected_text(&self.saved.country).width(90.0).show_ui(ui, |ui| {
                    for c in &cs {
                        ui.selectable_value(&mut self.saved.country, c.clone(), c);
                    }
                });
                let sl = SERVICES.iter().find(|s| s.0 == self.saved.service).map_or("All services", |s| s.1);
                egui::ComboBox::from_id_salt("lists-service").selected_text(sl).width(120.0).show_ui(ui, |ui| {
                    for (id, label) in SERVICES {
                        ui.selectable_value(&mut self.saved.service, (*id).to_owned(), *label);
                    }
                });
            }
            if ui.button("Reload").on_hover_text("Read the memories and the band plans again").clicked() {
                self.load_data();
            }
            if !note.is_empty() {
                ui.label(RichText::new(&note).weak());
            }
        });
        ui.horizontal_top(|ui| {
            ui.group(|ui| {
                ui.set_min_width(200.0);
                ui.vertical(|ui| {
                    let src = &mut self.saved.source;
                    if ui.selectable_label(*src == Source::AllCsv, format!("Hunt list  {}", list.items.len())).clicked() {
                        *src = Source::AllCsv;
                    }
                    for (mode, n) in &groups {
                        let name = if mode.is_empty() { "(no mode)" } else { mode.as_str() };
                        let me = Source::Csv(mode.clone());
                        if ui.selectable_label(*src == me, format!("    {name}  {n}")).clicked() {
                            *src = me;
                        }
                    }
                    ui.separator();
                    let all = Source::Memories(String::new());
                    if ui.selectable_label(*src == all, format!("All memories  {}", memory_items(&mems, "").len())).clicked() {
                        *src = all;
                    }
                    for t in &tags {
                        let me = Source::Memories(t.clone());
                        if ui.selectable_label(*src == me, format!("    {t}  {}", memory_items(&mems, t).len())).clicked() {
                            *src = me;
                        }
                    }
                    if tags.is_empty() {
                        ui.label(RichText::new("No tags yet. Add tags to memories.").weak());
                    }
                });
            });
            ui.vertical(|ui| {
                let items = self.items(&list);
                ui.horizontal(|ui| {
                    ui.label(format!("Items {}", items.len()));
                    if ui.add_enabled(!items.is_empty(), egui::Button::new("Hunt this list")).on_hover_text("Start the hunt (Hunt tab) on these items").clicked() {
                        let l = ScanList { name: "Lists".into(), items: items.clone(), ..ScanList::default() };
                        eprintln!("DBG clicked {}", l.items.len());
                        self.sh.get().hunt_list = Some(l);
                    }
                    if ui.add_enabled(!items.is_empty(), egui::Button::new("Copy to the hunt list")).on_hover_text("These items become the hunt list (CSV)").clicked() {
                        let l = ScanList { name: "Hunt list".into(), items: items.clone(), ..ScanList::default() };
                        self.sh.get().list_csv = l.to_csv();
                    }
                    if bad > 0 {
                        ui.label(RichText::new(format!("{bad} bad lines skipped")).weak());
                    }
                });
                if items.is_empty() {
                    ui.label(RichText::new("Nothing in this list").weak());
                }
                egui::ScrollArea::vertical().id_salt("scan-list-items").max_height(360.0).show(ui, |ui| {
                    egui::Grid::new("scan-list-items").striped(true).num_columns(4).spacing([18.0, 2.0]).show(ui, |ui| {
                        for h in ["Frequency", "Mode", "Name", "Step"] {
                            ui.label(RichText::new(h).strong());
                        }
                        ui.end_row();
                        for it in &items {
                            if it.is_range() {
                                ui.label(format!("{:.4} - {:.4} MHz", it.lo_hz / 1e6, it.hi_hz / 1e6));
                            } else {
                                ui.label(format!("{:.4} MHz", it.freq_hz / 1e6));
                            }
                            ui.label(&it.mode);
                            ui.label(&it.name);
                            ui.label(if it.is_range() { format!("{} kHz", (if it.step_hz > 0.0 { it.step_hz } else { list.step_hz }) / 1e3) } else { String::new() });
                            ui.end_row();
                        }
                    });
                });
            });
        });
        egui::CollapsingHeader::new("Edit the hunt list (CSV)").id_salt("scan-lists-csv").show(ui, |ui| {
            ui.label(RichText::new("freq_mhz,mode,name  or  lo_mhz-hi_mhz,mode,name,step_khz").weak());
            ui.add(egui::TextEdit::multiline(&mut self.sh.get().list_csv).code_editor().desired_rows(8).desired_width(f32::INFINITY));
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.saved).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str(saved) {
            self.saved = s;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::panels::scan::harness::{Rig, harness};
    use egui_kittest::kittest::Queryable;

    #[test]
    fn memory_tags_and_band_ranges_make_lists_for_the_hunt() {
        let sh = Sh::default();
        let mut p = ListsPanel::new(sh.clone());
        let mut m = Memory::new("PMR 1", 446_006_250, "nfm");
        m.tags = "pmr".into();
        let plans = onair_store::bandplan::builtin_plans().to_vec();
        let c = countries(&plans).into_iter().find(|c| !band_ranges(&plans, c, "").is_empty()).unwrap();
        p.set_data(vec![m, Memory::new("Tower", 118_100_000, "am")], plans);
        p.saved.country = c;
        let mut h = harness(Rig::new(Box::new(p)));
        h.run();
        assert!(h.query_by_label_contains("All memories  2").is_some());
        h.get_by_label_contains("pmr  1").click();
        h.run();
        assert!(h.query_by_label("PMR 1").is_some());
        assert!(h.query_by_label("Tower").is_none());
        h.get_by_label("Hunt this list").click();
        h.run();
        eprintln!("DBG btn={:?} items={:?} pmr={:?} list={:?}", h.get_by_label("Hunt this list").rect(), h.get_by_label_contains("Items").rect(), h.get_by_label("PMR 1").rect(), sh.get().hunt_list.is_some());
        h.get_by_label("Hunt this list").click_accesskit();
        h.run();
        eprintln!("DBG after accesskit list={:?}", sh.get().hunt_list.is_some());
        let l = sh.get().hunt_list.take().unwrap();
        assert_eq!(l.items.len(), 1);
        assert_eq!(l.items[0].freq_hz, 446_006_250.0);
        // band ranges are added
        h.get_by_label("Band ranges").click();
        h.run();
        h.get_by_label("Copy to the hunt list").click();
        h.run();
        let (csv, _) = ScanList::from_csv("x", &sh.get().list_csv);
        assert!(csv.items.len() > 1 && csv.items.iter().any(|i| i.is_range()));
    }
}
