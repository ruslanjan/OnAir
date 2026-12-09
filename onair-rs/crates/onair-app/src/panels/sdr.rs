// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `sdr` (onair-sdr, onair-rig); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! - Radios: the radio drivers, the radios found now and the serial ports
//!   (read on a background thread: USB can be slow).
//! - Rig control: a CAT rig through `onair_rig::worker::RigWorker`.
//! - Rotator: an antenna rotator through `onair_rig::worker::RotatorWorker`.
//!
//! No call here waits for a device: the workers do the I/O.

use super::{Panel, PanelCtx, PanelGroup};
use egui::{RichText, Ui};
use onair_rig::cal::Calibration;
use onair_rig::keeper::State;
use onair_rig::worker::{RigCmd, RigWorker, RotCmd, RotatorWorker};
use serde::{Deserialize, Serialize};
use std::sync::mpsc::{Receiver, TryRecvError, channel};

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    vec![
        Box::new(Radios::default()),
        Box::new(RigPanel::default()),
        Box::new(RotatorPanel::default()),
    ]
}

// ---------------------------------------------------------------- radios

type Found = (Vec<onair_sdr::DeviceInfo>, Vec<String>, Vec<String>);

#[derive(Default)]
struct Radios {
    found: Option<Found>,
    pending: Option<Receiver<Found>>,
}

impl Radios {
    fn refresh(&mut self) {
        if self.pending.is_some() {
            return;
        }
        let (tx, rx) = channel();
        let ok = std::thread::Builder::new()
            .name("onair-sdr-list".into())
            .spawn(move || {
                let _ = tx.send((
                    onair_sdr::list_devices(),
                    onair_rig::link::serial_ports(),
                    onair_sdr::soundcard::input_devices(),
                ));
            })
            .is_ok();
        if ok {
            self.pending = Some(rx);
        }
    }
}

impl Panel for Radios {
    fn id(&self) -> &'static str {
        "sdr_radios"
    }
    fn title(&self) -> &str {
        "Radios"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(rx) = &self.pending {
            match rx.try_recv() {
                Ok(f) => {
                    self.found = Some(f);
                    self.pending = None;
                }
                Err(TryRecvError::Disconnected) => self.pending = None,
                Err(TryRecvError::Empty) => {}
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        if self.found.is_none() {
            self.refresh();
        }
        ui.horizontal(|ui| {
            if ui.button("Look again").clicked() {
                self.refresh();
            }
            if self.pending.is_some() {
                ui.spinner();
            }
        });
        ui.label(RichText::new("Radio drivers").strong());
        ui.label(onair_sdr::drivers().join(", "));
        ui.weak("Choose a radio in the source picker of the top bar (type \"Device\").");
        let Some((devs, ports, cards)) = &self.found else {
            return;
        };
        ui.separator();
        ui.label(RichText::new("Radios on USB").strong());
        if devs.is_empty() {
            ui.weak("None found.");
        }
        egui::Grid::new("sdr-radios")
            .num_columns(3)
            .striped(true)
            .show(ui, |ui| {
                for d in devs {
                    ui.label(&d.name);
                    ui.monospace(&d.driver);
                    ui.monospace(&d.args);
                    ui.end_row();
                }
            });
        ui.separator();
        ui.label(RichText::new("Serial ports (rig control)").strong());
        if ports.is_empty() {
            ui.weak("None found.");
        }
        for p in ports {
            ui.monospace(p);
        }
        ui.separator();
        ui.label(RichText::new("Sound cards that record (driver \"audio\")").strong());
        if cards.is_empty() {
            ui.weak("None found.");
        }
        for c in cards {
            ui.label(c);
        }
    }
}

// ---------------------------------------------------------------- link settings

const RIG_KINDS: [(&str, &str); 5] = [
    ("rigctld", "Hamlib rigctld (network)"),
    ("civ", "Icom CI-V"),
    ("kenwood", "Kenwood / QRP Labs / Xiegu CAT"),
    ("elecraft", "Elecraft CAT"),
    ("yaesu", "Yaesu CAT (FT-991, FT-710, FTDX)"),
];
const ROT_KINDS: [(&str, &str); 2] = [
    ("rotctld", "Hamlib rotctld (network)"),
    ("gs232", "Yaesu GS-232"),
];

/// How to reach a rig or rotator; saved with the app settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
struct LinkSettings {
    kind: String,
    /// A serial port; empty = TCP.
    device: String,
    baud: u32,
    host: String,
    port: u16,
    /// CI-V address (hex).
    addr: String,
}

impl Default for LinkSettings {
    fn default() -> Self {
        LinkSettings {
            kind: "rigctld".into(),
            device: String::new(),
            baud: 19_200,
            host: "127.0.0.1".into(),
            port: 4532,
            addr: "94".into(),
        }
    }
}

impl LinkSettings {
    fn network(&self) -> bool {
        self.kind == "rigctld" || self.kind == "rotctld"
    }

    fn spec(&self) -> String {
        let mut s = format!("kind={}", self.kind);
        if !self.network() && !self.device.trim().is_empty() {
            s += &format!(",device={},baud={}", self.device.trim(), self.baud);
        } else {
            s += &format!(",host={},port={}", self.host.trim(), self.port);
        }
        if self.kind == "civ" && !self.addr.trim().is_empty() {
            s += &format!(",addr={}", self.addr.trim());
        }
        s
    }

    fn ui(&mut self, ui: &mut Ui, id: &str, kinds: &[(&str, &str)]) {
        egui::Grid::new(id).num_columns(2).show(ui, |ui| {
            ui.label("Type");
            let current = kinds
                .iter()
                .find(|k| k.0 == self.kind)
                .map_or(self.kind.as_str(), |k| k.1);
            egui::ComboBox::from_id_salt(format!("{id}-kind"))
                .selected_text(current)
                .width(240.0)
                .show_ui(ui, |ui| {
                    for (k, name) in kinds {
                        ui.selectable_value(&mut self.kind, (*k).to_owned(), *name);
                    }
                });
            ui.end_row();
            if !self.network() {
                ui.label("Serial port");
                ui.add(
                    egui::TextEdit::singleline(&mut self.device)
                        .hint_text("/dev/ttyUSB0, COM3; empty: TCP"),
                );
                ui.end_row();
                ui.label("Baud rate");
                ui.add(egui::DragValue::new(&mut self.baud).range(1200..=230_400));
                ui.end_row();
            }
            if self.network() || self.device.trim().is_empty() {
                ui.label("Host");
                ui.text_edit_singleline(&mut self.host);
                ui.end_row();
                ui.label("Port");
                ui.add(egui::DragValue::new(&mut self.port).range(1..=65_535));
                ui.end_row();
            }
            if self.kind == "civ" {
                ui.label("CI-V address (hex)");
                ui.add(egui::TextEdit::singleline(&mut self.addr).desired_width(40.0));
                ui.end_row();
            }
        });
    }
}

fn error_line(ui: &mut Ui, e: &str) {
    if !e.is_empty() {
        ui.colored_label(ui.visuals().error_fg_color, e);
    }
}

// ---------------------------------------------------------------- rig

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
struct RigSaved {
    link: LinkSettings,
    follow: bool,
}

#[derive(Default)]
struct RigPanel {
    s: RigSaved,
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
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.s.follow, "The receiver follows the rig");
            let here = cx.center + cx.offset;
            if ui
                .button(format!("Tune the rig to {:.3} kHz", here / 1e3))
                .on_hover_text("The receiver's centre plus its offset")
                .clicked()
            {
                w.send(RigCmd::SetFreq(here));
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("Mode:");
            for m in onair_rig::mode::ALL {
                if ui
                    .selectable_label(st.mode == Some(m), m.hamlib())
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

// ---------------------------------------------------------------- rotator

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
struct RotSaved {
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
    fn cal(&self) -> Calibration {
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
struct RotatorPanel {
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
            ui.label("Azimuth");
            ui.add(egui::DragValue::new(&mut self.az).range(0.0..=360.0));
            ui.label("Elevation");
            ui.add(egui::DragValue::new(&mut self.el).range(0.0..=90.0));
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids_and_specs() {
        let p = panels();
        assert!(
            p.iter()
                .all(|x| x.id().starts_with("sdr_") && x.group() == PanelGroup::Radio)
        );
        let mut l = LinkSettings {
            kind: "civ".into(),
            device: "/dev/ttyUSB0".into(),
            ..LinkSettings::default()
        };
        assert_eq!(l.spec(), "kind=civ,device=/dev/ttyUSB0,baud=19200,addr=94");
        l.device.clear();
        assert_eq!(l.spec(), "kind=civ,host=127.0.0.1,port=4532,addr=94");
        let mut r = RigPanel::default();
        r.load("{\"follow\":true}");
        assert!(r.s.follow);
        r.load("not json");
        assert!(r.s.follow);
        let s = r.save().unwrap();
        let mut r2 = RigPanel::default();
        r2.load(&s);
        assert_eq!(r2.s.link, r.s.link);
    }
}
