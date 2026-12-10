// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `ham_contest`: contest mode (`hamContestTab` of the C++ app). The
//! contest, my exchange, the serial number, a quick entry with the dupe
//! check, the claimed score, the dupe sheet and the Cabrillo export. The
//! QSOs are those of the logbook with the contest id.

use super::hub::Hub;
use super::*;
use onair_ham::band::band_name_for;
use onair_ham::contest::{CONTESTS, ContestField, ContestSession, parse_exchange};

pub(super) struct ContestPanel {
    hub: Hub,
    call: String,
    rcvd: String,
    status: String,
    /// The score and the dupe sheet, made again only when the log or the contest changes.
    cache: super::log_cache::ContestCache,
    /// The dupe mark of the quick entry.
    dupes: super::log_cache::DupeCache,
}

impl ContestPanel {
    pub(super) fn new(hub: Hub) -> Self {
        ContestPanel {
            hub,
            call: String::new(),
            rcvd: String::new(),
            status: String::new(),
            cache: Default::default(),
            dupes: Default::default(),
        }
    }

    fn station_ui(ui: &mut Ui, c: &mut ContestSession, my_call: &str) {
        let d = c.def();
        let st = &mut c.station;
        ui.horizontal_wrapped(|ui| {
            for f in d.fields {
                let (label, val): (&str, &mut String) = match f {
                    ContestField::State | ContestField::StateOrSerial => {
                        ("My state", &mut st.my_state)
                    }
                    ContestField::Name => ("My name", &mut st.my_name),
                    ContestField::Class => ("My class", &mut st.my_class),
                    ContestField::Section => ("My section", &mut st.my_section),
                    ContestField::Power => ("My power", &mut st.power),
                    ContestField::Grid => ("My grid", &mut st.my_grid),
                    ContestField::CqZone | ContestField::ItuZone => {
                        let z = if *f == ContestField::CqZone {
                            &mut st.cq_zone
                        } else {
                            &mut st.itu_zone
                        };
                        ui.label(if *f == ContestField::CqZone {
                            "My CQ zone"
                        } else {
                            "My ITU zone"
                        });
                        ui.add(egui::DragValue::new(z).range(0..=90));
                        if *z == 0 && ui.small_button("From my call").clicked() {
                            let h = DxccDb::builtin().lookup(my_call);
                            *z = if *f == ContestField::CqZone {
                                h.cqz
                            } else {
                                h.ituz
                            };
                        }
                        continue;
                    }
                    _ => continue,
                };
                ui.label(label);
                if ui
                    .add(egui::TextEdit::singleline(val).desired_width(70.0))
                    .changed()
                {
                    *val = val.trim().to_ascii_uppercase();
                }
            }
        });
    }

    /// Log the QSO of the quick entry.
    fn log_entry(&mut self, cx: &PanelCtx<'_>) {
        let call = self.call.trim().to_ascii_uppercase();
        if call.is_empty() {
            return;
        }
        let mut h = self.hub.borrow_mut();
        if let Err(e) = parse_exchange(h.contest.def(), &self.rcvd) {
            self.status = format!("Exchange: {e}");
            return;
        }
        let freq = cx.center + cx.offset;
        let now = now_utc();
        let mut q = LogQso {
            call: call.clone(),
            band: band_name_for(freq).into(),
            freq_hz: freq,
            mode: cx.mode.as_str().to_ascii_uppercase(),
            start_utc: now,
            end_utc: now,
            my_call: cx.station.callsign.clone(),
            my_grid: h.my_grid.clone(),
            ..Default::default()
        };
        let hhmm = onair_ham::adif::adif_time(now);
        let on = h.contest.on;
        h.contest.on = true;
        h.contest
            .apply(&mut q, &self.rcvd.to_ascii_uppercase(), &hhmm[..4]);
        h.contest.on = on;
        h.log_qso(q);
        self.status = format!("Logged {call}");
        self.call.clear();
        self.rcvd.clear();
    }
}

impl Panel for ContestPanel {
    fn id(&self) -> &'static str {
        "ham_contest"
    }
    fn title(&self) -> &str {
        "Contest"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let log = self.hub.borrow().log.clone();
        {
            let mut h = self.hub.borrow_mut();
            let c = &mut h.contest;
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut c.on, "Contest mode")
                    .on_hover_text("Every QSO logged gets the contest id and the sent exchange; the serial number counts up.");
                egui::ComboBox::from_id_salt("ham_contest_def").selected_text(c.def().name).show_ui(ui, |ui| {
                    for d in CONTESTS {
                        if ui.selectable_label(c.def_id == d.id, d.name).clicked() {
                            c.def_id = d.id.into();
                            c.resume(&log);
                        }
                    }
                });
            });
            Self::station_ui(ui, c, &cx.station.callsign);
            c.station.my_call = cx.station.callsign.clone();
            ui.horizontal_wrapped(|ui| {
                ui.label("Next serial");
                ui.add(egui::DragValue::new(&mut c.next_serial).range(1..=99_999));
                if ui.small_button("Go on from the log").clicked() {
                    c.resume(&log);
                }
                ui.label(format!("Sent exchange: {}", c.sent("")));
            });
        }
        ui.separator();
        // quick entry
        let def = self.hub.borrow().contest.def();
        let band = band_name_for(cx.center + cx.offset);
        ui.horizontal_wrapped(|ui| {
            ui.label("Call");
            ui.add(egui::TextEdit::singleline(&mut self.call).desired_width(90.0));
            ui.label("Rcvd");
            let names: Vec<&str> = def.fields.iter().map(|f| f.name()).collect();
            let r = ui.add(
                egui::TextEdit::singleline(&mut self.rcvd)
                    .hint_text(names.join(" "))
                    .desired_width(120.0),
            );
            let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            if ui.button("Log").clicked() || enter {
                self.log_entry(cx);
            }
            let dupe =
                self.dupes
                    .dupe(&self.hub.borrow(), self.call.trim(), band, cx.mode.as_str());
            if dupe {
                ui.colored_label(Color32::LIGHT_RED, "DUPE");
            }
        });
        if !self.status.is_empty() {
            ui.label(&self.status);
        }
        // score and dupe sheet
        {
            let h = self.hub.borrow();
            self.cache.update(h.log_version, &h.contest, &log);
        }
        let sc = self.cache.score;
        ui.label(format!(
            "{} QSOs, {} dupes, {} points x {} multipliers = {} (claimed; the contest robot computes the real score)",
            sc.qsos, sc.dupes, sc.points, sc.mults, sc.total
        ));
        ui.label(RichText::new("Dupe sheet").strong());
        let sheet = &self.cache.sheet;
        if sheet.is_empty() {
            ui.label(
                RichText::new(format!(
                    "No QSOs in {} yet.",
                    onair_ham::contest::contest_id_of(def)
                ))
                .weak(),
            );
        }
        egui::ScrollArea::both()
            .id_salt("ham_dupes")
            .max_height(180.0)
            .show(ui, |ui| {
                egui::Grid::new("ham_dupe_grid")
                    .striped(true)
                    .show(ui, |ui| {
                        let rows = sheet.iter().map(|s| s.1.len()).max().unwrap_or(0);
                        for (b, _) in sheet {
                            ui.label(RichText::new(b).strong());
                        }
                        ui.end_row();
                        for i in 0..rows {
                            for (_, calls) in sheet {
                                ui.label(calls.get(i).map_or("", String::as_str));
                            }
                            ui.end_row();
                        }
                    });
            });
        ui.separator();
        ui.label(RichText::new("Cabrillo export").strong());
        let mut h = self.hub.borrow_mut();
        let hd = &mut h.contest.header;
        egui::Grid::new("ham_cab_head").show(ui, |ui| {
            for (n, v) in [
                ("Category", &mut hd.category),
                ("Location", &mut hd.location),
                ("Operators", &mut hd.operators),
                ("Name", &mut hd.name),
                ("Club", &mut hd.club),
                ("Soapbox", &mut hd.soapbox),
            ] {
                ui.label(n);
                ui.add(egui::TextEdit::singleline(v).desired_width(220.0));
                ui.end_row();
            }
        });
        if ui.button("Export Cabrillo...").clicked()
            && let Some(p) = save_file(
                "Export Cabrillo",
                &format!("{}.log", h.contest.contest_id()),
            )
        {
            let text = h.contest.cabrillo(&log);
            self.status = match write_atomic(p.clone(), text) {
                Ok(()) => format!("Cabrillo log written: {}", p.display()),
                Err(e) => format!("Cannot write {}: {e}", p.display()),
            };
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.hub.borrow().contest).ok()
    }
    fn load(&mut self, saved: &str) {
        self.hub.borrow_mut().contest = load_json::<ContestSession>(saved);
    }
}

#[cfg(test)]
impl ContestPanel {
    /// The times the score and the dupe sheet were made.
    pub(in crate::panels::ham) fn cache_reads(&self) -> u64 {
        self.cache.reads
    }
}
