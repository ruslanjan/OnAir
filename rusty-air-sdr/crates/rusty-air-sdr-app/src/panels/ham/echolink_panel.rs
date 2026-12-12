// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `ham_echolink`: EchoLink.

use super::*;

#[derive(Serialize, Deserialize)]
#[serde(default)]
pub(super) struct ElSettings {
    call: String,
    name: String,
    pub(super) network_enabled: bool,
    directory: String,
    audio_port: u16,
}

impl Default for ElSettings {
    fn default() -> Self {
        ElSettings {
            call: String::new(),
            name: String::new(),
            network_enabled: false,
            directory: "servers.echolink.org".into(),
            audio_port: rusty_air_sdr_ham::echolink::proto::DEFAULT_AUDIO_PORT,
        }
    }
}

#[derive(Default)]
pub(super) struct EchoLinkPanel {
    s: ElSettings,
    client: Option<Client>,
    list_job: Job<Result<Vec<ElStation>, String>>,
    stations: Vec<ElStation>,
    query: String,
    target: String,
    chat_in: String,
    chat: Vec<String>,
    log: Vec<String>,
    status: String,
    rx_level: f32,
}

impl EchoLinkPanel {
    pub(super) fn connect_to(&mut self, ip: &str) {
        let addr = ip.parse::<SocketAddr>().ok().or_else(|| {
            ip.parse::<IpAddr>()
                .ok()
                .map(|i| SocketAddr::new(i, rusty_air_sdr_ham::echolink::proto::DEFAULT_AUDIO_PORT))
        });
        match (addr, &mut self.client) {
            (Some(a), Some(c)) => {
                c.connect(a);
            }
            (None, _) => self.status = "Enter an IP address (or IP:port).".into(),
            (_, None) => self.status = "Open the ports first.".into(),
        }
    }
}

impl Panel for EchoLinkPanel {
    fn id(&self) -> &'static str {
        "ham_echolink"
    }
    fn title(&self) -> &str {
        "EchoLink"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(c) = &self.client {
            self.chat.extend(c.take_chat());
            self.log.extend(c.take_log());
            // The audio output is not connected yet: take the samples to keep the queue short, and show the level.
            let pcm = c.pull_rx(16000);
            if !pcm.is_empty() {
                let rms = (pcm.iter().map(|&x| (x as f32).powi(2)).sum::<f32>() / pcm.len() as f32)
                    .sqrt();
                self.rx_level = rms / 32768.0;
            }
        }
        let n = self.chat.len().saturating_sub(200);
        self.chat.drain(..n);
        let n = self.log.len().saturating_sub(200);
        self.log.drain(..n);
        if let Some(r) = self.list_job.poll() {
            match r {
                Ok(l) => {
                    self.status = format!("{} stations", l.len());
                    self.stations = l;
                }
                Err(e) => self.status = e,
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        if self.s.call.is_empty() && !cx.station.callsign.is_empty() {
            self.s.call = cx.station.callsign.clone();
        }
        egui::CollapsingHeader::new("Settings").show(ui, |ui| {
            egui::Grid::new("ham_el_set").show(ui, |ui| {
                let name_lbl = ui.label("Call sign");
                ui.text_edit_singleline(&mut self.s.call).labelled_by(name_lbl.id);
                ui.end_row();
                let name_lbl = ui.label("Name");
                ui.text_edit_singleline(&mut self.s.name).labelled_by(name_lbl.id);
                ui.end_row();
                ui.label("Network");
                ui.checkbox(
                    &mut self.s.network_enabled,
                    "Allow (opens UDP ports, uses the internet)",
                );
                ui.end_row();
                let name_lbl = ui.label("Directory server");
                ui.text_edit_singleline(&mut self.s.directory).labelled_by(name_lbl.id);
                ui.end_row();
                let name_lbl = ui.label("Audio port");
                ui.add(egui::DragValue::new(&mut self.s.audio_port)).labelled_by(name_lbl.id);
                ui.end_row();
            });
        });
        ui.horizontal_wrapped(|ui| {
            if self.client.is_none() {
                if ui
                    .add_enabled(self.s.network_enabled, egui::Button::new("Open ports"))
                    .clicked()
                {
                    let cfg = ClientConfig {
                        call: self.s.call.clone(),
                        name: self.s.name.clone(),
                        audio_port: self.s.audio_port,
                        network_enabled: self.s.network_enabled,
                        ..Default::default()
                    };
                    match Client::open(cfg) {
                        Ok(c) => {
                            self.status = format!(
                                "Ports {} / {} open",
                                c.status().local_audio_port,
                                c.status().local_audio_port + 1
                            );
                            self.client = Some(c);
                        }
                        Err(e) => self.status = e,
                    }
                }
            } else if ui.button("Close ports").clicked()
                && let Some(c) = self.client.take()
            {
                c.close();
                self.status = "Closed".into();
            }
            if ui
                .add_enabled(
                    self.s.network_enabled && !self.list_job.running(),
                    egui::Button::new("Station list"),
                )
                .clicked()
            {
                let server = self.s.directory.clone();
                self.list_job = Job::start(move || {
                    directory_list(&server, DIRECTORY_PORT, std::time::Duration::from_secs(10))
                });
                self.status = "Asking the directory...".into();
            }
            ui.label(&self.status);
        });
        if let Some(c) = &mut self.client {
            let st = c.status();
            ui.horizontal(|ui| {
                ui.label(RichText::new(st.qso.name()).strong());
                if st.qso != QsoState::Idle {
                    ui.label(format!("{} {}", st.peer_call, st.peer_name));
                    ui.label(format!(
                        "in {} out {} lost {} dropped {}",
                        st.packets_in, st.packets_out, st.lost, st.dropped
                    ));
                    ui.add(
                        egui::ProgressBar::new(self.rx_level.min(1.0))
                            .desired_width(80.0)
                            .text("RX"),
                    );
                    if ui.button("Disconnect").clicked() {
                        c.disconnect();
                    }
                }
            });
            if !st.peer_info.is_empty() {
                ui.label(&st.peer_info);
            }
        }
        ui.horizontal(|ui| {
            ui.label("Connect to");
            ui.add(
                egui::TextEdit::singleline(&mut self.target)
                    .hint_text("IP or IP:port")
                    .desired_width(140.0),
            );
            if ui.button("Connect").clicked() {
                let t = self.target.trim().to_string();
                self.connect_to(&t);
            }
        });
        ui.columns(2, |c| {
            let ui = &mut c[0];
            ui.add(egui::TextEdit::singleline(&mut self.query).hint_text("Search stations"));
            let mut go = None;
            egui::ScrollArea::vertical()
                .id_salt("ham_el_st")
                .max_height(260.0)
                .show(ui, |ui| {
                    for s in search_stations(&self.stations, &self.query, 0)
                        .into_iter()
                        .take(300)
                    {
                        ui.horizontal(|ui| {
                            if ui.link(&s.call).clicked() {
                                go = Some(s.ip.clone());
                            }
                            ui.label(format!("{} {}", s.kind.name(), s.description));
                        });
                    }
                });
            if let Some(ip) = go {
                self.target = ip.clone();
                self.connect_to(&ip);
            }
            let ui = &mut c[1];
            egui::ScrollArea::vertical()
                .id_salt("ham_el_chat")
                .max_height(200.0)
                .stick_to_bottom(true)
                .show(ui, |ui| {
                    for l in self.log.iter().chain(self.chat.iter()) {
                        ui.label(l);
                    }
                });
            ui.horizontal(|ui| {
                let r = ui.text_edit_singleline(&mut self.chat_in);
                let can = self.client.is_some() && !self.chat_in.is_empty();
                let why = if self.client.is_none() { "Connect first" } else { "Type a message first" };
                if (crate::widgets::act_button(ui, "Send", can, why).clicked()
                    || (r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter))))
                    && !self.chat_in.is_empty()
                    && let Some(cl) = &mut self.client
                {
                    cl.send_chat(&self.chat_in);
                    self.chat_in.clear();
                }
            });
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        self.s = load_json(saved);
    }
}
