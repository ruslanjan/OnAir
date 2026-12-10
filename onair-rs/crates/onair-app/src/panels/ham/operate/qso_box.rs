// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The QSO box of the Operate page: the station, the steps of the
//! sequence with the current one lit, the message of the next slot, the
//! six standard messages (Tx1 .. Tx6), free text and macros.

use super::*;
use onair_ham::band::{band_name_for, grid_distance};
use onair_ham::qso::{
    MacroVars, expand_macro, msg_73, msg_cq_mod, msg_grid, msg_report, msg_rr73, msg_rrr,
    report_text, tx_text,
};

/// The steps of the sequence, in the order of `QsoState::step`.
const STEPS: [&str; 6] = [
    "CQ",
    "Tx1 grid",
    "Tx2 rpt",
    "Tx3 R-rpt",
    "Tx4 RR73",
    "Tx5 73",
];

impl OperatePanel {
    /// The six standard messages for the station `dx` (Tx6 is the CQ).
    pub(super) fn tx_messages(&self, dx: &str, snr: i32) -> [String; 6] {
        let (me, grid) = (&self.eng.cfg.my_call, &self.s.grid);
        let mut m: [String; 6] = Default::default();
        if !dx.is_empty() {
            m[0] = msg_grid(dx, me, grid);
            m[1] = msg_report(dx, me, snr, false);
            m[2] = msg_report(dx, me, snr, true);
            m[3] = if self.s.mode.uses_rrr() {
                msg_rrr(dx, me)
            } else {
                msg_rr73(dx, me)
            };
            m[4] = msg_73(dx, me);
        }
        m[5] = msg_cq_mod(&self.s.qso.cq_mod, me, grid);
        m
    }

    /// Send `msg` in the next own slot instead of the automatic one.
    pub(super) fn choose(&mut self, msg: String, now: f64) {
        self.chosen = msg;
        self.eng.user_action(now);
    }

    pub(super) fn qso_box(&mut self, ui: &mut Ui, now: f64) {
        let running = !self.eng.dx_call().is_empty();
        let sel = self.sel.clone().unwrap_or_default();
        let dx = if running {
            self.eng.dx_call().to_owned()
        } else {
            sel.call.clone()
        };
        let dxg = if running {
            self.eng.dx_grid().to_owned()
        } else {
            sel.grid.clone()
        };
        let can = self.station_ok() && self.s.mode.has_qso();
        if dx.is_empty() {
            ui.label(RichText::new("Pick a station in the list, or call CQ").weak());
        } else {
            ui.horizontal(|ui| {
                ui.label(RichText::new(&dx).size(20.0).strong());
                ui.label(
                    RichText::new(format!("{dxg} {}", DxccDb::builtin().lookup(&dx).name())).weak(),
                );
            });
            if let Some((km, deg)) = grid_distance(&self.s.grid, &dxg) {
                ui.label(RichText::new(format!("{km:.0} km, {deg:.0}°")).weak());
            }
            let band = band_name_for(self.eng.cfg.dial_hz);
            if let Some(b) = self.worked_before.band(&self.hub.borrow(), &dx) {
                let same = b == band;
                ui.colored_label(
                    Color32::from_rgb(255, 190, 80),
                    format!(
                        "Worked before: {b}{}",
                        if same { " (this band)" } else { "" }
                    ),
                );
            }
            if !running
                && ui
                    .add_enabled(can && !sel.call.is_empty(), egui::Button::new("Call"))
                    .clicked()
            {
                self.call_it(now, &sel);
            }
        }
        ui.separator();
        ui.label(RichText::new("Sequence").strong());
        ui.horizontal_wrapped(|ui| {
            let st = self.eng.state().step();
            for (i, n) in STEPS.iter().enumerate() {
                if st == i + 1 {
                    let c = if self.running.is_some() {
                        Color32::from_rgb(255, 90, 80)
                    } else {
                        Color32::from_rgb(100, 215, 255)
                    };
                    ui.colored_label(c, format!("[{n}]"));
                } else {
                    ui.label(RichText::new(*n).weak());
                }
            }
        });
        if self.eng.active() || !self.chosen.is_empty() {
            let (at, auto) = self.eng.preview(now);
            let next = if self.chosen.is_empty() {
                auto
            } else {
                self.chosen.clone()
            };
            ui.label(format!(
                "Next {}: {}",
                hhmmss(at),
                if next.is_empty() { "-" } else { &next }
            ));
            if !self.armed {
                ui.colored_label(
                    Color32::from_rgb(255, 180, 80),
                    "Not armed: nothing will be sent",
                );
            }
        }
        ui.separator();
        ui.label(RichText::new("Messages").strong());
        let snr = self
            .rows
            .iter()
            .rev()
            .find(|r| r.call == dx)
            .map_or(sel.snr, |r| r.snr);
        let msgs = self.tx_messages(&dx, snr);
        let ctrl = ui.input(|i| i.modifiers.ctrl) && !ui.ctx().egui_wants_keyboard_input();
        let keys = [
            egui::Key::Num1,
            egui::Key::Num2,
            egui::Key::Num3,
            egui::Key::Num4,
            egui::Key::Num5,
            egui::Key::Num6,
        ];
        for (i, m) in msgs.iter().enumerate() {
            ui.horizontal(|ui| {
                let key = ctrl && ui.input(|inp| inp.key_pressed(keys[i]));
                let ok = can && !m.is_empty();
                if (ui
                    .add_enabled(ok, egui::Button::new(format!("Tx{}", i + 1)).small())
                    .clicked()
                    || (ok && key))
                    && ok
                {
                    self.choose(m.clone(), now);
                }
                let t = RichText::new(if m.is_empty() { "-" } else { m.as_str() }).monospace();
                ui.label(if !m.is_empty() && *m == self.chosen {
                    t.color(Color32::from_rgb(255, 150, 100))
                } else {
                    t
                });
            });
        }
        // free text and macros
        let (serial, exch) = {
            let h = self.hub.borrow();
            (
                format!("{:03}", h.contest.next_serial),
                if h.contest.on {
                    h.contest.sent("")
                } else {
                    String::new()
                },
            )
        };
        let vars = MacroVars {
            my_call: self.eng.cfg.my_call.clone(),
            my_grid: self.s.grid.clone(),
            call: dx.clone(),
            grid: dxg.clone(),
            rst: report_text(snr),
            snr: report_text(snr),
            serial,
            exch,
            ..MacroVars::default()
        };
        let ft = tx_text(&expand_macro(&self.free_text, &vars));
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.free_text)
                    .hint_text("free text or a macro")
                    .desired_width(150.0),
            );
            let r = ui.add_enabled(can && !ft.is_empty(), egui::Button::new("Send next"));
            if r.clicked() {
                self.choose(ft.clone(), now);
            }
            if !ft.is_empty() {
                r.on_hover_text(&ft);
            }
        });
        if !self.chosen.is_empty() && ui.small_button("Cancel the chosen message").clicked() {
            self.chosen.clear();
        }
        let mut remove = None;
        for (i, m) in self.s.macros.iter().enumerate() {
            ui.horizontal(|ui| {
                if ui
                    .small_button("x")
                    .on_hover_text("Delete this macro")
                    .clicked()
                {
                    remove = Some(i);
                }
                if ui
                    .selectable_label(false, m)
                    .on_hover_text(format!("-> {}", tx_text(&expand_macro(m, &vars))))
                    .clicked()
                {
                    self.free_text = m.clone();
                }
            });
        }
        if let Some(i) = remove {
            self.s.macros.remove(i);
        }
        if !self.free_text.trim().is_empty()
            && !self.s.macros.contains(&self.free_text)
            && ui.small_button("Keep as a macro").clicked()
        {
            self.s.macros.push(self.free_text.clone());
        }
        let contest = {
            let h = self.hub.borrow();
            h.contest.on.then(|| {
                format!(
                    "Contest {}  sent: {}",
                    h.contest.def().name,
                    h.contest.sent("")
                )
            })
        };
        if let Some(t) = contest {
            ui.separator();
            ui.label(t);
        }
        if !self.last_logged.is_empty() {
            ui.separator();
            ui.label(RichText::new(format!("Last logged: {}", self.last_logged)).weak());
        }
    }
}

#[cfg(test)]
impl OperatePanel {
    /// Pick the station `call` as in the decode list.
    pub(in crate::panels::ham) fn select_for_test(&mut self, call: &str) {
        self.sel = Some(Row {
            call: call.into(),
            ..Row::default()
        });
    }

    /// The times "Worked before" read the log.
    pub(in crate::panels::ham) fn worked_before_reads(&self) -> u64 {
        self.worked_before.reads
    }
}
