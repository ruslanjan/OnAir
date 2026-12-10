// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Operate page: the TX controls, the state line, the slot timeline,
//! the decode list (left) and the QSO box (right).

use super::*;
use onair_ham::band::band_name_for;
use onair_ham::qso::WSPR_DBM;

/// The CQ modifiers: (shown, sent).
const CQ_MODS: [(&str, &str); 10] = [
    ("CQ", ""),
    ("CQ DX", "DX"),
    ("CQ POTA", "POTA"),
    ("CQ SOTA", "SOTA"),
    ("CQ WWFF", "WWFF"),
    ("CQ TEST", "TEST"),
    ("CQ NA", "NA"),
    ("CQ EU", "EU"),
    ("CQ FD", "FD"),
    ("CQ RU", "RU"),
];

impl OperatePanel {
    pub(super) fn page_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let now = now_utc();
        if let Some((call, grid)) = self.hub.borrow_mut().picked.take() {
            self.sel = Some(Row {
                call,
                grid,
                ..Row::default()
            });
        }
        self.keys(ui, now);
        if self.s.mode == SlotMode::Wspr {
            self.beacon_ui(ui);
        } else {
            self.tx_controls(ui, now);
        }
        egui::CollapsingHeader::new("Transmit output")
            .id_salt("ham_out")
            .show(ui, |ui| self.out_ui(ui));
        if !self.hub.borrow().log_saved {
            ui.label(
                RichText::new("The log has no file: open or make one on the Log page, or the QSOs are lost when the app closes.").weak(),
            );
        }
        ui.horizontal(|ui| {
            if self.s.mode == SlotMode::Wspr {
                ui.label(format!(
                    "State: {}",
                    if self.beacon.active() {
                        "Beacon running"
                    } else {
                        "Beacon off"
                    }
                ));
            } else {
                ui.label(format!(
                    "State: {} {}   Logged: {}",
                    self.eng.state().text(),
                    self.eng.dx_call(),
                    self.logged
                ));
            }
        });
        self.timeline(ui, now);
        if !self.last_tx.is_empty() {
            ui.label(RichText::new(&self.last_tx).weak());
        }
        ui.separator();
        let w = ui.available_width();
        let right = (w * 0.4).min(380.0);
        ui.horizontal_top(|ui| {
            ui.allocate_ui(egui::vec2(w - right - 8.0, ui.available_height()), |ui| {
                ui.set_min_width(w - right - 8.0);
                self.decode_list(ui, cx, now);
            });
            ui.separator();
            ui.allocate_ui(egui::vec2(right, ui.available_height()), |ui| {
                self.qso_box(ui, now)
            });
        });
    }

    fn keys(&mut self, ui: &mut Ui, now: f64) {
        if ui.ctx().egui_wants_keyboard_input() {
            if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                self.halt();
            }
            return;
        }
        let (esc, f4, f6, f7, enter) = ui.input(|i| {
            use egui::Key::*;
            (
                i.key_pressed(Escape),
                i.key_pressed(F4),
                i.key_pressed(F6),
                i.key_pressed(F7),
                i.key_pressed(Enter),
            )
        });
        if esc {
            self.halt();
        }
        if f4 {
            self.eng.halt();
            self.chosen.clear();
        }
        if f6 {
            self.cq(now);
        }
        if f7 {
            self.answer_best(now);
        }
        if enter && let Some(r) = self.sel.clone() {
            self.call_it(now, &r);
        }
    }

    pub(super) fn cq(&mut self, now: f64) {
        if self.station_ok() && self.s.mode.has_qso() {
            self.eng.start_cq(now);
            self.eng.cfg.tx_hz = self.s.qso.tx_hz;
            self.status.clear();
            self.chosen.clear();
        }
    }

    pub(super) fn answer_best(&mut self, now: f64) {
        match self.best_cq() {
            Some(r) => self.call_it(now, &r),
            None => self.status = "No CQ to answer in the last slot".into(),
        }
    }

    fn tx_controls(&mut self, ui: &mut Ui, now: f64) {
        ui.horizontal_wrapped(|ui| {
            ui.label("TX Hz");
            let busy = self.eng.active();
            let mut hz = if busy {
                self.eng.cfg.tx_hz
            } else {
                self.s.qso.tx_hz
            };
            if ui
                .add(
                    egui::DragValue::new(&mut hz)
                        .range(200.0..=3000.0)
                        .speed(5.0),
                )
                .changed()
            {
                self.s.qso.tx_hz = hz;
                self.eng.cfg.tx_hz = hz;
                self.eng.user_action(now);
            }
            ui.checkbox(&mut self.s.qso.hold, "Hold").on_hover_text(
                "Hold the TX frequency: calling a station does not move it to theirs.",
            );
            ui.checkbox(&mut self.s.qso.auto_seq, "Auto-seq")
                .on_hover_text("Answers the replies by itself: report, R-report, RR73, 73.");
            let mut even = self.eng.cfg.tx_even;
            egui::ComboBox::from_id_salt("ham_slot")
                .selected_text(if even { "Even" } else { "Odd" })
                .width(60.0)
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut even, true, "Even");
                    ui.selectable_value(&mut even, false, "Odd");
                });
            if even != self.eng.cfg.tx_even {
                self.eng.cfg.tx_even = even;
                self.eng.user_action(now);
            }
            ui.label("TX slot");
        });
        ui.horizontal_wrapped(|ui| {
            let ok = self.station_ok();
            if ui.add_enabled(ok, egui::Button::new("CQ")).on_hover_text("Call CQ in your TX slots (F6)").clicked() {
                self.cq(now);
            }
            if ui
                .add_enabled(ok, egui::Button::new("Answer best CQ"))
                .on_hover_text(
                    "Calls the most wanted CQ of the last slot: a new DXCC first, then new on the band, a new grid, the strongest (F7)",
                )
                .clicked()
            {
                self.answer_best(now);
            }
            if ui.button("Clear DX").on_hover_text("Ends the QSO without sending anything more (F4)").clicked() {
                self.eng.halt();
                self.chosen.clear();
            }
            let cur = CQ_MODS.iter().find(|m| m.1 == self.s.qso.cq_mod).map_or("CQ", |m| m.0);
            egui::ComboBox::from_id_salt("ham_cqmod").selected_text(cur).show_ui(ui, |ui| {
                for (n, v) in CQ_MODS {
                    ui.selectable_value(&mut self.s.qso.cq_mod, v.to_owned(), n);
                }
            });
            let names = ["no contest", "ARRL Field Day", "RTTY Roundup"];
            let before = self.s.qso.contest;
            egui::ComboBox::from_id_salt("ham_ftx_contest").selected_text(names[usize::from(before.min(2))]).show_ui(ui, |ui| {
                for (i, n) in names.iter().enumerate() {
                    ui.selectable_value(&mut self.s.qso.contest, i as u8, *n);
                }
            });
            if self.s.qso.contest != before {
                self.eng.halt();
                self.s.qso.cq_mod = ["", "FD", "RU"][usize::from(self.s.qso.contest.min(2))].into();
            }
            if self.s.qso.contest != 0 {
                let hint = if self.s.qso.contest == 1 { "2B EMA" } else { "579 MA" };
                ui.add(egui::TextEdit::singleline(&mut self.s.qso.my_exch).hint_text(hint).desired_width(90.0))
                    .on_hover_text("Your exchange: the sequence sends it instead of the grid and the report.");
            }
        });
    }

    fn beacon_ui(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt("ham_dbm").selected_text(format!("{} dBm", self.s.beacon.dbm)).show_ui(ui, |ui| {
                for d in WSPR_DBM {
                    ui.selectable_value(&mut self.s.beacon.dbm, d, format!("{d} dBm"));
                }
            });
            ui.label("1 slot in");
            ui.add(egui::DragValue::new(&mut self.s.beacon.every_nth).range(1..=20))
                .on_hover_text("Duty cycle: one 2 minute slot in N. 1 sends in every slot: a long duty cycle can damage the radio.");
            let ok = self.station_ok();
            let text = if self.beacon.active() { "Stop beacon" } else { "Start beacon" };
            if ui.add_enabled(ok, egui::Button::new(text)).clicked() {
                if self.beacon.active() {
                    self.beacon.stop();
                } else {
                    self.beacon.start();
                    self.status.clear();
                }
                self.beacon.user_action();
            }
            ui.label(RichText::new(self.beacon.message()).monospace());
        });
    }

    /// The last 8 slots and the next 4: blue heard, red sent, orange not
    /// sent; outlined: own TX slots while a QSO runs.
    fn timeline(&mut self, ui: &mut Ui, now: f64) {
        let per = self.period();
        let cur = slot_index(now, per);
        let (past, ahead) = (8, 4);
        let n = past + 1 + ahead;
        let w = ui.available_width().max(240.0);
        let h = ui.text_style_height(&egui::TextStyle::Body) * 1.4;
        let (rect, resp) = ui.allocate_exact_size(egui::vec2(w, h), egui::Sense::hover());
        let p = ui.painter_at(rect);
        let bw = w / n as f32;
        let planned = self.eng.active() || !self.chosen.is_empty() || self.beacon.active();
        for i in 0..n {
            let s = cur - past + i;
            let r = egui::Rect::from_min_size(
                rect.min + egui::vec2(i as f32 * bw + 1.0, 0.0),
                egui::vec2(bw - 2.0, h),
            );
            let even = slot_even(slot_start(s, per), per);
            let fill = match self.slots.get(&s) {
                Some('T') => Color32::from_rgb(200, 60, 55),
                Some('F') => Color32::from_rgb(210, 130, 40),
                Some('R') => Color32::from_rgb(50, 100, 170),
                _ => Color32::from_rgb(45, 45, 50),
            };
            p.rect_filled(r, 2.0, fill);
            if s == cur {
                let f = ((now - slot_start(s, per)) / per).clamp(0.0, 1.0) as f32;
                let mut done = r;
                done.set_width(r.width() * f);
                p.rect_filled(done, 2.0, Color32::from_white_alpha(45));
                p.rect_stroke(
                    r,
                    2.0,
                    egui::Stroke::new(1.5, Color32::WHITE),
                    egui::StrokeKind::Inside,
                );
            }
            if s > cur && planned && even == self.eng.cfg.tx_even {
                p.rect_stroke(
                    r,
                    2.0,
                    egui::Stroke::new(2.0, Color32::from_rgb(230, 90, 80)),
                    egui::StrokeKind::Inside,
                );
            }
            let t = if s == cur {
                "now"
            } else if even {
                "E"
            } else {
                "O"
            };
            p.text(
                r.left_top() + egui::vec2(3.0, 2.0),
                egui::Align2::LEFT_TOP,
                t,
                egui::FontId::proportional(11.0),
                Color32::from_gray(230),
            );
        }
        resp.on_hover_text("Slots: blue heard, red sent, orange not sent; outlined: your next transmissions; E / O even / odd");
    }

    fn decode_list(&mut self, ui: &mut Ui, cx: &PanelCtx<'_>, now: f64) {
        let band = band_name_for(cx.center + cx.offset).to_owned();
        let me = self.eng.cfg.my_call.clone();
        let hub = self.hub.clone();
        let mut call = None;
        egui::ScrollArea::vertical()
            .id_salt("ham_decodes")
            .auto_shrink([false, false])
            .max_height(ui.available_height().max(200.0))
            .show(ui, |ui| {
                egui::Grid::new("ham_decode_grid")
                    .striped(true)
                    .num_columns(7)
                    .show(ui, |ui| {
                        for h in ["UTC", "dB", "DT", "Hz", "Message", "Country", "Info"] {
                            ui.label(RichText::new(h).strong());
                        }
                        ui.end_row();
                        for r in self.rows.iter().rev() {
                            let sel = self
                                .sel
                                .as_ref()
                                .is_some_and(|s| s.msg == r.msg && s.slot == r.slot);
                            let resp = ui.selectable_label(sel, hhmmss(r.slot));
                            if resp.clicked() {
                                self.sel = Some(r.clone());
                            }
                            if resp.double_clicked() {
                                call = Some(r.clone());
                            }
                            ui.label(format!("{:+3}", r.snr));
                            ui.label(format!("{:4.1}", r.dt));
                            ui.label(format!("{:5.0}", r.hz));
                            let m = self.marks(r, &band);
                            let to_me = !me.is_empty() && r.msg.starts_with(&format!("{me} "));
                            let t = RichText::new(&r.msg).monospace();
                            ui.label(if to_me {
                                t.color(Color32::from_rgb(255, 100, 100))
                            } else if m.worked_call_band && !m.new_dxcc_band {
                                t.weak()
                            } else if r.cq {
                                t.color(Color32::from_rgb(100, 230, 100))
                            } else {
                                t
                            });
                            let country = if r.call.is_empty() {
                                String::new()
                            } else {
                                DxccDb::builtin().lookup(&r.call).name().to_owned()
                            };
                            ui.label(RichText::new(country).weak());
                            let dupe = {
                                let h = hub.borrow();
                                h.contest.on
                                    && self.dupes.borrow_mut().dupe(
                                        &h,
                                        &r.call,
                                        &band,
                                        self.s.mode.name(),
                                    )
                            };
                            let info = if dupe {
                                RichText::new("DUPE").color(Color32::from_rgb(255, 100, 80))
                            } else if m.new_dxcc {
                                RichText::new("NEW DXCC").color(Color32::from_rgb(255, 128, 255))
                            } else if m.new_dxcc_band {
                                RichText::new("new band").color(Color32::from_rgb(255, 165, 230))
                            } else if m.new_grid {
                                RichText::new("new grid").color(Color32::from_rgb(128, 200, 255))
                            } else if m.worked_call_band {
                                RichText::new("B4").weak()
                            } else if m.worked_call {
                                RichText::new("b4 other band").weak()
                            } else {
                                RichText::new("")
                            };
                            ui.label(info);
                            ui.end_row();
                        }
                    });
                if self.rows.is_empty() {
                    ui.label(
                        RichText::new(format!(
                            "No {} decodes yet: start the receiver on a {} frequency.",
                            self.s.mode.name(),
                            self.s.mode.name()
                        ))
                        .weak(),
                    );
                }
            });
        if let Some(r) = call {
            self.call_it(now, &r);
        }
    }
}
