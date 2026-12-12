// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The rotator panel.

use super::*;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct RotSaved {
    link: LinkSettings,
    az_offset: f64,
    el_offset: f64,
    park_az: f64,
    park_el: f64,
}

impl Default for RotSaved {
    fn default() -> Self {
        RotSaved {
            link: LinkSettings {
                kind: "rotctld".into(),
                port: 4533,
                baud: 9600,
                ..LinkSettings::default()
            },
            az_offset: 0.0,
            el_offset: 0.0,
            park_az: 0.0,
            park_el: 0.0,
        }
    }
}

impl RotSaved {
    pub(super) fn cal(&self) -> Calibration {
        Calibration {
            az_offset: self.az_offset,
            el_offset: self.el_offset,
            park_az: self.park_az,
            park_el: self.park_el,
            ..Calibration::default()
        }
    }
}

#[derive(Default)]
pub(super) struct RotatorPanel {
    s: RotSaved,
    worker: Option<RotatorWorker>,
    az: f64,
    el: f64,
}

impl Panel for RotatorPanel {
    fn id(&self) -> &'static str {
        "sdr_rotator"
    }
    fn title(&self) -> &str {
        "Rotator"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let connected = self.worker.is_some();
        ui.add_enabled_ui(!connected, |ui| {
            self.s.link.ui(ui, "sdr-rot-link", &ROT_KINDS)
        });
        let before = self.s.cal();
        egui::CollapsingHeader::new("Calibration").show(ui, |ui| {
            egui::Grid::new("sdr-rot-cal")
                .num_columns(2)
                .show(ui, |ui| {
                    ui.label("North offset (deg)");
                    ui.add(
                        egui::DragValue::new(&mut self.s.az_offset)
                            .range(-180.0..=180.0)
                            .speed(0.5),
                    );
                    ui.end_row();
                    ui.label("Elevation offset (deg)");
                    ui.add(
                        egui::DragValue::new(&mut self.s.el_offset)
                            .range(-20.0..=20.0)
                            .speed(0.1),
                    );
                    ui.end_row();
                    ui.label("Park azimuth / elevation");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut self.s.park_az).range(0.0..=360.0));
                        ui.add(egui::DragValue::new(&mut self.s.park_el).range(0.0..=90.0));
                    });
                    ui.end_row();
                });
        });
        if let Some(w) = &self.worker
            && self.s.cal() != before
        {
            w.send(RotCmd::Calibrate(self.s.cal()));
        }
        ui.horizontal(|ui| {
            if !connected && ui.button("Connect").clicked() {
                let w = RotatorWorker::new();
                w.send(RotCmd::Calibrate(self.s.cal()));
                w.send(RotCmd::Connect(self.s.link.spec()));
                self.worker = Some(w);
            }
            if connected && ui.button("Disconnect").clicked() {
                self.worker = None;
            }
        });
        let Some(w) = &self.worker else {
            ui.weak("Not connected.");
            return;
        };
        let st = w.status();
        ui.separator();
        let deg = |v: Option<f64>| v.map_or("-".to_owned(), |x| format!("{x:.1} deg"));
        egui::Grid::new("sdr-rot-status")
            .num_columns(2)
            .show(ui, |ui| {
                ui.label("Rotator");
                ui.label(if st.connected {
                    st.name.as_str()
                } else {
                    "connecting"
                });
                ui.end_row();
                ui.label("Azimuth");
                ui.monospace(deg(st.corrected.az));
                ui.end_row();
                ui.label("Elevation");
                ui.monospace(deg(st.corrected.el));
                ui.end_row();
                ui.label("Moving");
                ui.label(if st.moving { "yes" } else { "no" });
                ui.end_row();
            });
        error_line(ui, &st.error);
        ui.horizontal(|ui| {
            let name_lbl = ui.label("Azimuth");
            ui.add(egui::DragValue::new(&mut self.az).range(0.0..=360.0)).labelled_by(name_lbl.id);
            let name_lbl = ui.label("Elevation");
            ui.add(egui::DragValue::new(&mut self.el).range(0.0..=90.0)).labelled_by(name_lbl.id);
            if ui.button("Go").clicked() {
                w.send(RotCmd::Goto(self.az, self.el));
            }
            if ui.button("Stop").clicked() {
                w.send(RotCmd::Stop);
            }
            if ui.button("Park").clicked() {
                w.send(RotCmd::Park);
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
