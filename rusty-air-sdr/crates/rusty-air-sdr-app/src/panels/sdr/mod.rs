// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `sdr` (rusty-air-sdr-sdr, rusty-air-sdr-rig); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! - Radios: the radio drivers, the radios found now (with the radios
//!   that the receivers use, see `inventory`) and the serial ports (read
//!   on a background thread: USB can be slow).
//! - Rig control: a CAT rig through `rusty_air_sdr_rig::worker::RigWorker`.
//! - Rotator: an antenna rotator through `rusty_air_sdr_rig::worker::RotatorWorker`.
//!
//! No call here waits for a device: the workers do the I/O.

use super::{Panel, PanelCtx, PanelGroup};
use egui::{RichText, Ui};
use rusty_air_sdr_rig::cal::Calibration;
use rusty_air_sdr_rig::keeper::State;
use rusty_air_sdr_rig::worker::{RigCmd, RigWorker, RotCmd, RotatorWorker};
use serde::{Deserialize, Serialize};
use std::sync::mpsc::{Receiver, TryRecvError, channel};

pub(crate) mod inventory;
mod rig;
mod rotator;
#[cfg(test)]
mod tests;

use rig::*;
use rotator::*;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    vec![
        Box::new(Radios::default()),
        Box::new(RigPanel::default()),
        Box::new(RotatorPanel::default()),
    ]
}

// ---------------------------------------------------------------- radios

type Found = (Vec<rusty_air_sdr_sdr::DeviceInfo>, Vec<String>, Vec<String>, Vec<(u32, String)>);

struct Radios {
    found: Option<Found>,
    pending: Option<Receiver<Found>>,
    /// "Look again" was pressed: say what was found when it is in.
    announce: bool,
    /// This receiver's id in the list of radios in use.
    me: u64,
}

impl Default for Radios {
    fn default() -> Self {
        Radios { found: None, pending: None, announce: false, me: inventory::new_reporter() }
    }
}

impl Radios {
    fn refresh(&mut self) {
        if self.pending.is_some() {
            return;
        }
        let (tx, rx) = channel();
        let ok = std::thread::Builder::new()
            .name("rusty-air-sdr-sdr-list".into())
            .spawn(move || {
                let _ = tx.send((
                    rusty_air_sdr_sdr::list_devices(),
                    rusty_air_sdr_rig::link::serial_ports(),
                    rusty_air_sdr_sdr::soundcard::input_devices(),
                    rusty_air_sdr_source::list_rtl_devices(),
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
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        inventory::report_use(self.me, cx.source, &cx.snapshot.source, cx.snapshot.running);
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
                self.announce = true;
            }
            if self.pending.is_some() {
                ui.spinner();
            }
        });
        ui.label(RichText::new("Radio drivers").strong());
        ui.label(rusty_air_sdr_sdr::drivers().join(", "));
        ui.weak("Choose a radio in the source picker of the top bar (type \"Device\").");
        let Some((devs, ports, cards, rtl)) = &self.found else {
            return;
        };
        ui.separator();
        ui.label(RichText::new("Radios on USB and in use").strong());
        let rows = inventory::rows(rtl, devs, &inventory::in_use());
        if self.announce && self.pending.is_none() {
            self.announce = false;
            crate::notice::show(ui.ctx(), format!("Looked again: {} radios, {} serial ports, {} sound cards", rows.len(), ports.len(), cards.len()));
        }
        if rows.is_empty() {
            ui.weak("None found.");
        }
        egui::Grid::new("sdr-radios")
            .num_columns(4)
            .striped(true)
            .show(ui, |ui| {
                for r in &rows {
                    ui.label(&r.name);
                    ui.monospace(&r.driver);
                    ui.monospace(&r.args);
                    let t = r.use_text(Some(self.me));
                    if r.on_usb {
                        ui.label(t);
                    } else {
                        ui.label(t).on_hover_text("The USB scan does not show a radio that is open: it is listed because a receiver uses it.");
                    }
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
                let name_lbl = ui.label("Baud rate");
                ui.add(egui::DragValue::new(&mut self.baud).range(1200..=230_400)).labelled_by(name_lbl.id);
                ui.end_row();
            }
            if self.network() || self.device.trim().is_empty() {
                let name_lbl = ui.label("Host");
                ui.text_edit_singleline(&mut self.host).labelled_by(name_lbl.id);
                ui.end_row();
                let name_lbl = ui.label("Port");
                ui.add(egui::DragValue::new(&mut self.port).range(1..=65_535)).labelled_by(name_lbl.id);
                ui.end_row();
            }
            if self.kind == "civ" {
                let name_lbl = ui.label("CI-V address (hex)");
                ui.add(egui::TextEdit::singleline(&mut self.addr).desired_width(40.0)).labelled_by(name_lbl.id);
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
