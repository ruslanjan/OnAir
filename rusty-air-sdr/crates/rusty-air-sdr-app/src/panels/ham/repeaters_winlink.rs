// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `ham_repeaters` and `ham_winlink`: repeaters near you and Winlink mail.

use super::*;

#[derive(Serialize, Deserialize)]
#[serde(default)]
pub(super) struct RepSettings {
    path: String,
    mode: String,
    max_km: f64,
}

impl Default for RepSettings {
    fn default() -> Self {
        RepSettings {
            path: String::new(),
            mode: String::new(),
            max_km: 100.0,
        }
    }
}

#[derive(Default)]
pub(super) struct RepeaterPanel {
    s: RepSettings,
    list: Vec<Repeater>,
    loaded: bool,
    job: Job<Result<(Vec<Repeater>, usize), String>>,
    status: String,
    grid: String,
}

impl RepeaterPanel {
    pub(super) fn open(&mut self, path: String) {
        self.s.path = path.clone();
        self.job = Job::start(move || {
            std::fs::read_to_string(&path)
                .map_err(|e| e.to_string())
                .and_then(|t| parse_csv(&t))
        });
    }
}

impl Panel for RepeaterPanel {
    fn id(&self) -> &'static str {
        "ham_repeaters"
    }
    fn title(&self) -> &str {
        "Repeaters"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if !self.loaded && !self.s.path.is_empty() {
            self.loaded = true;
            let p = self.s.path.clone();
            self.open(p);
        }
        if let Some(r) = self.job.poll() {
            match r {
                Ok((l, skipped)) => {
                    self.status = format!("{} repeaters, {skipped} lines skipped", l.len());
                    self.list = l;
                }
                Err(e) => self.status = e,
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal_wrapped(|ui| {
            if ui.button("Open CSV...").clicked()
                && let Some(p) = pick_file("Open repeater list", &["csv", "txt"])
            {
                self.loaded = true;
                self.open(p.to_string_lossy().into_owned());
            }
            ui.label(&self.status);
        });
        ui.horizontal(|ui| {
            let name_lbl = ui.label("Mode");
            ui.add(
                egui::TextEdit::singleline(&mut self.s.mode)
                    .hint_text("FM, DMR, D-STAR...")
                    .desired_width(80.0),
            )
            .labelled_by(name_lbl.id);
            let name_lbl = ui.label("Within km");
            ui.add(egui::DragValue::new(&mut self.s.max_km).range(1.0..=5000.0)).labelled_by(name_lbl.id);
            let name_lbl = ui.label("Locator");
            ui.add(
                egui::TextEdit::singleline(&mut self.grid)
                    .hint_text("or the station position")
                    .desired_width(70.0),
            )
            .labelled_by(name_lbl.id);
            if !self.grid.trim().is_empty() && from_maidenhead(self.grid.trim()).is_none() {
                ui.colored_label(egui::Color32::from_rgb(180, 60, 0), "Not a locator, using the station position");
            }
        });
        let pos = from_maidenhead(self.grid.trim()).or(cx.station.position);
        let Some((lat, lon)) = pos else {
            ui.label("Set the station position or enter a locator.");
            return;
        };
        let near = nearest(&self.list, &self.s.mode, lat, lon, 200, self.s.max_km);
        let mut tune = None;
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                egui::Grid::new("ham_rep_grid")
                    .striped(true)
                    .show(ui, |ui| {
                        for (r, km, br) in near {
                            if ui
                                .link(format!("{:.4}", r.mhz))
                                .on_hover_text("Tune")
                                .clicked()
                            {
                                tune = Some(r.mhz * 1e6);
                            }
                            ui.label(RichText::new(&r.call).strong());
                            ui.label(&r.mode);
                            ui.label(format!("{km:.1} km {br:.0}°"));
                            ui.label(&r.place);
                            ui.end_row();
                        }
                    });
            });
        if let Some(f) = tune {
            cx.tune(Some(f), Some(0.0));
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        self.s = load_json(saved);
        self.loaded = false;
    }
}

// ---------------------------------------------------------------- Winlink

#[derive(Serialize, Deserialize, Default)]
#[serde(default)]
pub(super) struct WlSettings {
    pub(super) wl: WinlinkSettings,
    mailbox: String,
}

#[derive(Default)]
pub(super) struct Compose {
    to: String,
    subject: String,
    body: String,
}

pub(super) struct WinlinkPanel {
    s: WlSettings,
    folder: Folder,
    compose: Compose,
    reading: Option<(String, String)>,
    job: Job<Result<String, String>>,
    log: Arc<Mutex<Vec<String>>>,
    cancel: Arc<AtomicBool>,
    status: String,
}

impl Default for WinlinkPanel {
    fn default() -> Self {
        WinlinkPanel {
            s: WlSettings::default(),
            folder: Folder::Inbox,
            compose: Compose::default(),
            reading: None,
            job: Job::none(),
            log: Arc::new(Mutex::new(Vec::new())),
            cancel: Arc::new(AtomicBool::new(false)),
            status: String::new(),
        }
    }
}

impl Panel for WinlinkPanel {
    fn id(&self) -> &'static str {
        "ham_winlink"
    }
    fn title(&self) -> &str {
        "Winlink"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(r) = self.job.poll() {
            self.status = match r {
                Ok(s) => s,
                Err(e) => format!("Session failed: {e}"),
            };
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        if self.s.wl.mycall.is_empty() && !cx.station.callsign.is_empty() {
            self.s.wl.mycall = cx.station.callsign.clone();
        }
        egui::CollapsingHeader::new("Settings").show(ui, |ui| {
            egui::Grid::new("ham_wl_set").show(ui, |ui| {
                let name_lbl = ui.label("Call sign");
                ui.text_edit_singleline(&mut self.s.wl.mycall).labelled_by(name_lbl.id);
                ui.end_row();
                let name_lbl = ui.label("Winlink password");
                ui.add(egui::TextEdit::singleline(&mut self.s.wl.password).password(true)).labelled_by(name_lbl.id);
                ui.end_row();
                let name_lbl = ui.label("Locator");
                ui.horizontal(|ui| {
                    ui.text_edit_singleline(&mut self.s.wl.locator).labelled_by(name_lbl.id);
                    crate::widgets::locator_note(ui, &self.s.wl.locator);
                });
                ui.end_row();
                ui.label("Mailbox folder");
                ui.horizontal(|ui| {
                    ui.label(&self.s.mailbox);
                    if ui.button("Choose...").clicked()
                        && let Some(d) = crate::filedlg::FileDialog::new().pick_folder()
                    {
                        self.s.mailbox = d.to_string_lossy().into_owned();
                    }
                });
                ui.end_row();
                ui.label("Telnet to the CMS");
                ui.checkbox(&mut self.s.wl.telnet_enabled, "Allow (uses the internet)");
                ui.end_row();
                ui.label("Host and port");
                ui.horizontal(|ui| {
                    ui.text_edit_singleline(&mut self.s.wl.host);
                    ui.add(egui::DragValue::new(&mut self.s.wl.port));
                });
                ui.end_row();
            });
        });
        if self.s.mailbox.is_empty() {
            ui.label("Choose a mailbox folder in the settings.");
            return;
        }
        let mb = Mailbox::new(&self.s.mailbox);
        ui.horizontal(|ui| {
            for f in Folder::ALL {
                ui.selectable_value(&mut self.folder, f, f.name());
            }
            if self.job.running() {
                ui.spinner();
                if ui.button("Stop").clicked() {
                    self.cancel
                        .store(true, std::sync::atomic::Ordering::Relaxed);
                }
            } else if ui
                .add_enabled(
                    self.s.wl.telnet_enabled,
                    egui::Button::new("Connect (Telnet)"),
                )
                .clicked()
            {
                let (s, mb2, log) = (self.s.wl.clone(), mb.clone(), self.log.clone());
                self.cancel = Arc::new(AtomicBool::new(false));
                let cancel = self.cancel.clone();
                log.lock().expect("lock").clear();
                self.job = Job::start(move || {
                    let r = run_telnet_session(&s, &mb2, &cancel, |l| {
                        let mut g = log.lock().expect("lock");
                        if g.len() > 500 {
                            g.remove(0);
                        }
                        g.push(l.to_string());
                    })?;
                    Ok(format!(
                        "Session ended: {} received, {} sent",
                        r.received, r.sent
                    ))
                });
                self.status = "Connecting...".into();
            }
            ui.label(&self.status);
        });
        ui.columns(2, |c| {
            let ui = &mut c[0];
            egui::ScrollArea::vertical()
                .id_salt("ham_wl_list")
                .max_height(220.0)
                .show(ui, |ui| {
                    for e in mb.list(self.folder) {
                        let t = format!(
                            "{}  {}  {}",
                            e.date,
                            if self.folder == Folder::Inbox {
                                &e.from
                            } else {
                                &e.mid
                            },
                            e.subject
                        );
                        if ui.selectable_label(false, t).clicked() {
                            self.reading = mb
                                .load(self.folder, &e.mid)
                                .map(|m| (m.subject(), m.body_text()));
                        }
                    }
                });
            if let Some((s, b)) = &self.reading {
                ui.separator();
                ui.label(RichText::new(s).strong());
                egui::ScrollArea::vertical()
                    .id_salt("ham_wl_read")
                    .max_height(200.0)
                    .show(ui, |ui| ui.label(b));
            }
            let ui = &mut c[1];
            ui.label(RichText::new("New message").strong());
            ui.add(
                egui::TextEdit::singleline(&mut self.compose.to)
                    .hint_text("To (call or e-mail, comma separated)"),
            );
            ui.add(egui::TextEdit::singleline(&mut self.compose.subject).hint_text("Subject"));
            ui.add(egui::TextEdit::multiline(&mut self.compose.body).desired_rows(6));
            if ui.button("Put in the outbox").clicked() {
                let to: Vec<&str> = self
                    .compose
                    .to
                    .split(',')
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .collect();
                if to.is_empty() || self.s.wl.mycall.is_empty() {
                    self.status = "Enter your call sign and a recipient.".into();
                } else {
                    let m = make_message(
                        &self.s.wl.mycall.to_ascii_uppercase(),
                        &to,
                        &[],
                        &self.compose.subject,
                        &self.compose.body,
                        Vec::new(),
                        now_utc() as i64,
                    );
                    match mb.save(Folder::Outbox, &m) {
                        Ok(()) => {
                            self.compose = Compose::default();
                            self.status = "In the outbox".into();
                        }
                        Err(e) => self.status = e,
                    }
                }
            }
            egui::ScrollArea::vertical()
                .id_salt("ham_wl_log")
                .max_height(150.0)
                .stick_to_bottom(true)
                .show(ui, |ui| {
                    for l in self.log.lock().expect("lock").iter() {
                        ui.monospace(l);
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
