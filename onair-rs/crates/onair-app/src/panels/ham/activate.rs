// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `ham_activate`: POTA, SOTA, WWFF and IOTA activations (`hamActivateTab`
//! of the C++ app). While an activation runs, every logged QSO carries my
//! reference (MY_SIG, MY_SIG_INFO, MY_POTA_REF ...). The count against the
//! minimum of the program, the POTA file and the SOTA CSV. Nothing is sent
//! to a server and no spots are fetched: the files are for you to upload.

use super::hub::Hub;
use super::*;
use onair_ham::activate::{
    Activation, Program, activation_qsos, parse_refs, pota_file_name, progress, ref_valid, sota_csv,
};
use onair_ham::adif::{adif_header, from_qso};

pub(super) struct ActivatePanel {
    hub: Hub,
    refs: String,
    status: String,
}

impl ActivatePanel {
    pub(super) fn new(hub: Hub) -> Self {
        ActivatePanel {
            hub,
            refs: String::new(),
            status: String::new(),
        }
    }

    fn export(&mut self, name: &str, text: String) {
        if let Some(p) = save_file("Export", name) {
            self.status = match write_atomic(p.clone(), text) {
                Ok(()) => format!("Wrote {}", p.display()),
                Err(e) => format!("Cannot write {}: {e}", p.display()),
            };
        }
    }
}

impl Panel for ActivatePanel {
    fn id(&self) -> &'static str {
        "ham_activate"
    }
    fn title(&self) -> &str {
        "Activate (POTA, SOTA, WWFF)"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let now = now_utc();
        ui.label(
            "Parks on the Air, Summits on the Air, WWFF and IOTA. While an activation runs, every logged QSO carries your \
             reference (MY_SIG, MY_SIG_INFO, MY_POTA_REF ...).",
        );
        let mut a = self.hub.borrow().act.clone();
        if self.refs.is_empty() && !a.refs.is_empty() {
            self.refs = a.refs.join(",");
        }
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt("ham_act_prog")
                .selected_text(if a.prog == Program::None {
                    "none"
                } else {
                    a.prog.name()
                })
                .show_ui(ui, |ui| {
                    for p in Program::ALL {
                        ui.selectable_value(
                            &mut a.prog,
                            p,
                            if p == Program::None { "none" } else { p.name() },
                        );
                    }
                });
            ui.label("My reference");
            if ui
                .add(
                    egui::TextEdit::singleline(&mut self.refs)
                        .hint_text(a.prog.example())
                        .desired_width(220.0),
                )
                .changed()
            {
                a.refs = parse_refs(&self.refs);
            }
        });
        if a.prog != Program::None && a.refs.iter().any(|r| !ref_valid(a.prog, r)) {
            ui.colored_label(
                Color32::from_rgb(255, 180, 80),
                "That does not look like a reference of this program.",
            );
        }
        ui.horizontal(|ui| {
            let text = if a.active() && a.start_utc > 0.0 {
                "Restart the activation now"
            } else {
                "Start the activation"
            };
            if ui
                .add_enabled(
                    a.prog != Program::None && !a.refs.is_empty(),
                    egui::Button::new(text),
                )
                .clicked()
            {
                a.start_utc = now;
            }
            if ui.button("Stop").clicked() {
                a = Activation::default();
                self.refs.clear();
            }
        });
        let log = self.hub.borrow().log.clone();
        if a.active() {
            let p = progress(&log, &a, now);
            if p.needed > 0 {
                ui.horizontal(|ui| {
                    ui.add(
                        egui::ProgressBar::new((p.qsos as f32 / p.needed as f32).min(1.0))
                            .desired_width(260.0)
                            .text(format!("{} / {}", p.qsos, p.needed)),
                    );
                    if p.done {
                        ui.colored_label(Color32::from_rgb(100, 230, 100), "activated");
                    } else {
                        ui.colored_label(
                            Color32::from_rgb(255, 205, 100),
                            "QSOs still needed today",
                        );
                    }
                });
            } else {
                ui.label(format!("{} QSOs", p.qsos));
            }
            let pb: Vec<String> = p.per_band.iter().map(|(b, n)| format!("{b} {n}")).collect();
            ui.label(RichText::new(pb.join("   ")).weak());
            let call = cx.station.callsign.clone();
            if a.prog == Program::Pota {
                for r in a.refs.clone() {
                    if ui.button(format!("Export the POTA file for {r}")).clicked() {
                        let mut text = adif_header().to_owned();
                        for i in activation_qsos(&log, Program::Pota, &r, now) {
                            text.push_str(&from_qso(&log[i]));
                        }
                        self.export(&pota_file_name(&call, &r, now), text);
                    }
                }
                ui.label(
                    RichText::new(
                        "Upload the file at pota.app yourself; this program does not send it.",
                    )
                    .weak(),
                );
            }
            if a.prog == Program::Sota && ui.button("Export the SOTA CSV").clicked() {
                let text = sota_csv(&log, &a.refs[0], &call, a.start_utc);
                self.export("sota.csv", text);
            }
        }
        if !self.status.is_empty() {
            ui.label(&self.status);
        }
        self.hub.borrow_mut().act = a;
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.hub.borrow().act).ok()
    }
    fn load(&mut self, saved: &str) {
        self.hub.borrow_mut().act = load_json::<Activation>(saved);
        self.refs.clear();
    }
}
