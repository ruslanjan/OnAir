// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The rig control panel.

use super::*;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct RigSaved {
    pub(super) link: LinkSettings,
    pub(super) follow: bool,
}

#[derive(Default)]
pub(super) struct RigPanel {
    pub(super) s: RigSaved,
    worker: Option<RigWorker>,
    last_dial: f64,
}

impl Panel for RigPanel {
    fn id(&self) -> &'static str {
        "sdr_rig"
    }
    fn title(&self) -> &str {
        "Rig control"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        // follow the rig's dial: the receiver tunes where the rig is
        let Some(w) = &self.worker else { return };
        if !self.s.follow {
            return;
        }
        let st = w.status();
        if st.state == State::Up && st.dial > 0.0 && st.dial != self.last_dial {
            self.last_dial = st.dial;
            cx.tune(Some(st.dial), None);
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let connected = self.worker.is_some();
        ui.add_enabled_ui(!connected, |ui| {
            self.s.link.ui(ui, "sdr-rig-link", &RIG_KINDS)
        });
        ui.horizontal(|ui| {
            if !connected && ui.button("Connect").clicked() {
                let w = RigWorker::new();
                w.send(RigCmd::Connect(self.s.link.spec()));
                self.worker = Some(w);
            }
            if connected && ui.button("Disconnect").clicked() {
                self.worker = None; // the worker disconnects as it ends
            }
        });
        let Some(w) = &self.worker else {
            ui.weak("Not connected. The rig is read and tuned only; it is never keyed from here.");
            return;
        };
        let st = w.status();
        ui.separator();
        egui::Grid::new("sdr-rig-status")
            .num_columns(2)
            .show(ui, |ui| {
                ui.label("State");
                ui.label(match st.state {
                    State::Off => "connecting",
                    State::Up => "connected",
                    State::Down => "not answering (trying again)",
                });
                ui.end_row();
                ui.label("Rig");
                ui.label(&st.name);
                ui.end_row();
                ui.label("Dial");
                ui.monospace(format!("{:.3} kHz", st.dial / 1e3));
                ui.end_row();
                ui.label("Mode");
                ui.label(st.mode.map_or("-".to_owned(), |m| m.to_string()));
                ui.end_row();
            });
        error_line(ui, &st.error);
        if st.dropped > 0 {
            ui.weak(format!(
                "{} commands dropped (the rig was busy)",
                st.dropped
            ));
        }
        // a command to a rig that does not answer would be lost without a word
        let up = st.state == State::Up;
        let why = "The rig does not answer yet";
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.s.follow, "The receiver follows the rig");
            let here = cx.center + cx.offset;
            if ui
                .add_enabled(up, egui::Button::new(format!("Tune the rig to {:.3} kHz", here / 1e3)))
                .on_disabled_hover_text(why)
                .on_hover_text("The receiver's centre plus its offset")
                .clicked()
            {
                w.send(RigCmd::SetFreq(here));
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("Mode:");
            for m in rusty_air_sdr_rig::mode::ALL {
                if ui
                    .add_enabled(up, egui::Button::selectable(st.mode == Some(m), m.hamlib()))
                    .on_disabled_hover_text(why)
                    .clicked()
                {
                    w.send(RigCmd::SetMode(m));
                }
            }
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str(saved) {
            self.s = s;
        }
    }
}
