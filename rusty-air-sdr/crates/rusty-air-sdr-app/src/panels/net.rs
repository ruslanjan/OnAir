// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `net` (rusty-air-sdr-remote); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! One panel, "Network services": the remote-control API and its web page,
//! the MCP server, the rtl_tcp share server, the data feeds, MQTT and the
//! Wireshark output. Every service is off until the user turns it on, and
//! every listener uses 127.0.0.1 unless the user selects "LAN".

use super::{EngineHost, Panel, PanelCtx, PanelGroup};
use egui::Ui;
use rusty_air_sdr_engine::Command;
use rusty_air_sdr_remote::bridge::{Bridge, Control};
use rusty_air_sdr_remote::policy;
use rusty_air_sdr_remote::services::{NetServices, NetSettings, ServiceOptions};
use std::sync::Arc;
use std::time::Instant;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    vec![Box::new(NetPanel::new())]
}

/// Most network controls run in one frame.
const MAX_CONTROLS: usize = 32;

struct NetPanel {
    services: NetServices,
    bridge: Arc<Bridge>,
    /// The settings the user edits; "Apply" gives them to the services.
    edit: NetSettings,
    errors: Vec<(&'static str, String)>,
    started: Instant,
    /// The MCP activity log shown in the panel.
    show_activity: bool,
}

impl NetPanel {
    fn new() -> NetPanel {
        let bridge = Arc::new(Bridge::new(Vec::new()));
        let services = NetServices::new(bridge.clone(), ServiceOptions::default());
        NetPanel {
            services,
            bridge,
            edit: NetSettings::default(),
            errors: Vec::new(),
            started: Instant::now(),
            show_activity: false,
        }
    }

    fn apply(&mut self) {
        self.errors = self.services.apply(&self.edit);
    }

    /// Run the controls of the network clients through the app's requests.
    fn run_controls(&mut self, cx: &mut PanelCtx<'_>) {
        for c in self.bridge.take_controls(MAX_CONTROLS) {
            if let Control::Frequency(hz) = c {
                cx.tune(Some(hz), Some(0.0));
            }
            for cmd in self.bridge.commands_for(&c) {
                match cmd {
                    Command::SetMode(m) => cx.set_mode(m),
                    Command::SetCenter(_) | Command::SetOffset(_) => {}
                    // The app chooses its source itself.
                    Command::SetSource(_) => {}
                    other => {
                        cx.send(other);
                    }
                }
            }
        }
    }
}

fn port_edit(ui: &mut Ui, label: &str, port: &mut u16) {
    let name_lbl = ui.label(label);
    ui.add(egui::DragValue::new(port).range(1..=65535)).labelled_by(name_lbl.id);
}

fn token_edit(ui: &mut Ui, token: &mut String) {
    let name_lbl = ui.label("Token");
    ui.add(egui::TextEdit::singleline(token).password(true).desired_width(180.0)).labelled_by(name_lbl.id);
    if ui.button("New").on_hover_text("Make a new random token").clicked() {
        *token = policy::new_token();
    }
    if crate::widgets::act_button(ui, "Copy", !token.is_empty(), "No token yet: press New").clicked() {
        ui.ctx().copy_text(token.clone());
    }
}

impl Panel for NetPanel {
    fn id(&self) -> &'static str {
        "net_services"
    }

    fn title(&self) -> &str {
        "Network services"
    }

    fn group(&self) -> PanelGroup {
        PanelGroup::Network
    }

    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        engine.add_tap(Box::new(self.services.share_tap()));
        engine.add_tap(Box::new(self.services.audio_tap()));
    }

    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if !self.services.settings().any_on() {
            return;
        }
        self.run_controls(cx);
        self.bridge.publish(
            Arc::new(cx.snapshot.clone()),
            cx.new_decodes,
            self.started.elapsed().as_secs_f64(),
        );
    }

    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            let e = &mut self.edit;
            ui.label("Every service is off until you turn it on. Listeners use 127.0.0.1 (this computer) unless you select LAN; LAN needs a token.");
            ui.separator();

            ui.heading("Remote API and web page");
            ui.horizontal(|ui| {
                ui.checkbox(&mut e.api.on, "On");
                port_edit(ui, "Port", &mut e.api.port);
                ui.checkbox(&mut e.api.lan, "LAN");
                ui.checkbox(&mut e.api.require_token_local, "Token also on this computer");
            });
            ui.horizontal(|ui| token_edit(ui, &mut e.api.token));
            ui.checkbox(&mut e.mcp_on_api, "Also serve MCP at /mcp on this port");

            ui.separator();
            ui.heading("MCP server (AI assistants)");
            ui.horizontal(|ui| {
                ui.checkbox(&mut e.mcp.on, "Own port");
                port_edit(ui, "Port", &mut e.mcp.port);
                ui.checkbox(&mut e.mcp.lan, "LAN");
            });
            ui.horizontal(|ui| token_edit(ui, &mut e.mcp.token));
            let url = format!("http://127.0.0.1:{}/mcp", e.mcp.port);
            ui.horizontal(|ui| {
                if ui.button("Copy Claude Code command").clicked() {
                    ui.ctx()
                        .copy_text(rusty_air_sdr_remote::mcp::snippet_claude_code(&url, &e.mcp.token));
                }
                if ui.button("Copy Claude Desktop settings").clicked() {
                    ui.ctx().copy_text(rusty_air_sdr_remote::mcp::snippet_claude_desktop(
                        "",
                        &url,
                        &e.mcp.token,
                    ));
                }
                ui.checkbox(&mut self.show_activity, "Activity");
            });

            ui.separator();
            ui.heading("rtl_tcp share server");
            ui.horizontal(|ui| {
                ui.checkbox(&mut e.share.on, "On");
                port_edit(ui, "Port", &mut e.share.port);
                ui.checkbox(&mut e.share.lan, "LAN");
                ui.checkbox(&mut e.share.allow_control, "Clients may tune");
            });

            ui.separator();
            ui.heading("Feeds");
            let f = &mut e.feeds;
            ui.horizontal(|ui| {
                ui.checkbox(&mut f.sbs, "SBS (BaseStation)");
                port_edit(ui, "Port", &mut f.sbs_port);
                ui.checkbox(&mut f.beast, "Beast");
                port_edit(ui, "Port", &mut f.beast_port);
            });
            ui.horizontal(|ui| {
                ui.checkbox(&mut f.kiss, "KISS TCP");
                port_edit(ui, "Port", &mut f.kiss_port);
                ui.checkbox(&mut f.lan, "TCP feeds on the LAN");
            });
            for (on, label, to) in [
                (&mut f.ais, "AIS NMEA (UDP)", &mut f.ais_to),
                (&mut f.acars, "ACARS JSON (UDP)", &mut f.acars_to),
                (&mut f.gnss, "GNSS NMEA (UDP)", &mut f.gnss_to),
                (&mut f.ble, "BLE (UDP)", &mut f.ble_to),
                (&mut f.lora, "LoRa (UDP)", &mut f.lora_to),
            ] {
                ui.horizontal(|ui| {
                    ui.checkbox(on, label);
                    ui.add(egui::TextEdit::singleline(to).desired_width(160.0));
                });
            }
            ui.horizontal(|ui| {
                ui.checkbox(&mut f.aprs_is, "APRS-IS (internet)");
                ui.add(egui::TextEdit::singleline(&mut f.aprs_server).desired_width(160.0));
            });
            ui.horizontal(|ui| {
                let name_lbl = ui.label("Callsign");
                ui.add(egui::TextEdit::singleline(&mut f.aprs_call).desired_width(90.0)).labelled_by(name_lbl.id);
                let name_lbl = ui.label("Passcode");
                ui.add(egui::TextEdit::singleline(&mut f.aprs_pass).password(true).desired_width(70.0)).labelled_by(name_lbl.id);
                let name_lbl = ui.label("Station");
                ui.add(egui::TextEdit::singleline(&mut f.station).desired_width(90.0)).labelled_by(name_lbl.id);
            });

            ui.separator();
            ui.heading("MQTT");
            let m = &mut e.mqtt;
            ui.horizontal(|ui| {
                ui.checkbox(&mut m.on, "On");
                let name_lbl = ui.label("Broker");
                ui.add(egui::TextEdit::singleline(&mut m.broker).hint_text("host:1883").desired_width(160.0)).labelled_by(name_lbl.id);
            });
            ui.horizontal(|ui| {
                let name_lbl = ui.label("User");
                ui.add(egui::TextEdit::singleline(&mut m.user).desired_width(90.0)).labelled_by(name_lbl.id);
                let name_lbl = ui.label("Password");
                ui.add(egui::TextEdit::singleline(&mut m.password).password(true).desired_width(90.0)).labelled_by(name_lbl.id);
            });
            ui.horizontal(|ui| {
                let name_lbl = ui.label("Topic");
                ui.add(egui::TextEdit::singleline(&mut m.topic).desired_width(220.0)).labelled_by(name_lbl.id);
                ui.checkbox(&mut m.retain, "Retain");
                ui.add(egui::DragValue::new(&mut m.qos).range(0..=1).prefix("QoS "));
            });

            ui.separator();
            ui.heading("PSK Reporter");
            let k = &mut e.psk;
            ui.label("Sends the call signs that the WSJT modes decode to pskreporter.info (public). Needs your own call sign and locator.");
            ui.horizontal(|ui| {
                ui.checkbox(&mut k.on, "On");
                let name_lbl = ui.label("Call sign");
                ui.add(egui::TextEdit::singleline(&mut k.call).desired_width(90.0)).labelled_by(name_lbl.id);
                let name_lbl = ui.label("Locator");
                ui.add(egui::TextEdit::singleline(&mut k.locator).desired_width(70.0)).labelled_by(name_lbl.id);
                crate::widgets::locator_note(ui, &k.locator);
                let name_lbl = ui.label("Antenna");
                ui.add(egui::TextEdit::singleline(&mut k.antenna).desired_width(90.0)).labelled_by(name_lbl.id);
            });

            ui.separator();
            ui.heading("Wireshark");
            let w = &mut e.wire;
            let mut modes = w.modes.iter().cloned().collect::<Vec<_>>().join(" ");
            ui.horizontal(|ui| {
                ui.label("Modes");
                if ui
                    .add(egui::TextEdit::singleline(&mut modes).hint_text("ais adsb lora").desired_width(200.0))
                    .changed()
                {
                    w.modes = modes.split_whitespace().map(str::to_owned).collect();
                }
            });
            ui.horizontal(|ui| {
                ui.checkbox(&mut w.files, "pcapng files");
                ui.checkbox(&mut w.live, "Live capture (127.0.0.1)");
                port_edit(ui, "Port", &mut w.live_port);
            });
            let mut folder = w.folder.display().to_string();
            ui.horizontal(|ui| {
                ui.label("Folder");
                if ui.add(egui::TextEdit::singleline(&mut folder).desired_width(220.0)).changed() {
                    w.folder = folder.into();
                }
            });

            ui.separator();
            ui.horizontal(|ui| {
                let dirty = self.edit != *self.services.settings();
                if ui.add_enabled(dirty, egui::Button::new("Apply")).clicked() {
                    self.apply();
                }
                if ui.add_enabled(dirty, egui::Button::new("Revert")).clicked() {
                    self.edit = self.services.settings().clone();
                }
                if ui.button("Stop all").clicked() {
                    self.edit = NetSettings::default();
                    self.apply();
                }
            });
            for (k, e) in &self.errors {
                ui.colored_label(egui::Color32::from_rgb(220, 80, 80), format!("{k}: {e}"));
            }
            egui::Grid::new("net_state").striped(true).show(ui, |ui| {
                for (k, v) in self.services.state_lines() {
                    ui.label(k);
                    ui.label(v);
                    ui.end_row();
                }
            });
            if self.show_activity {
                ui.separator();
                for a in self.services.mcp.activity(0).iter().rev().take(50) {
                    ui.label(format!(
                        "{} {} {} {}",
                        if a.ok { "ok" } else { "refused" },
                        a.tool,
                        a.args,
                        a.outcome
                    ));
                }
            }
        });
    }

    fn save(&self) -> Option<String> {
        Some(self.services.settings().to_json())
    }

    fn load(&mut self, saved: &str) {
        if let Ok(s) = NetSettings::from_json(saved) {
            self.edit = s;
            self.apply();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn off_by_default_and_settings_round_trip() {
        let mut p = NetPanel::new();
        assert!(!p.services.settings().any_on());
        let saved = p.save().unwrap();
        assert!(!NetSettings::from_json(&saved).unwrap().any_on());
        p.edit.feeds.station = "test".into();
        p.apply();
        let back = NetSettings::from_json(&p.save().unwrap()).unwrap();
        assert_eq!(back.feeds.station, "test");
    }
}
