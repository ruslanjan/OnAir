// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The reception doctor and the self-calibration.

use super::*;

pub(super) struct DoctorPanel {
    pub(super) sh: SharedRc,
    pub(super) job: Option<Job<doctor::Report>>,
    pub(super) res: Option<doctor::Report>,
    pub(super) msg: String,
}

impl Panel for DoctorPanel {
    fn id(&self) -> &'static str {
        "tools_doctor"
    }
    fn title(&self) -> &str {
        "Reception doctor"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(j) = &mut self.job
            && let Some(r) = j.poll()
        {
            self.job = None;
            match r {
                Ok(a) => self.res = Some(a),
                Err(e) => self.msg = e,
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.label(
            "Why does it not decode? Capture the source (full band) first, with the mode selected.",
        );
        clip_line(ui, &self.sh);
        full_band_warning(ui, &self.sh);
        if self.job.is_some() {
            ui.spinner();
        } else if ui.button("Diagnose the clip").clicked()
            && let Some(c) = take_full_band_clip(&self.sh, &mut self.msg)
        {
            self.msg.clear();
            let info = rusty_air_sdr_modes::registry::info(cx.mode);
            let ctx = Context {
                rate_hz: c.rate,
                mode_bw_hz: info.map(|i| i.bandwidth).unwrap_or(0.0),
                mode_offset_hz: cx.offset,
                live: cx.snapshot.running,
                locked: cx.snapshot.status.locked,
                delivered_pct: -1.0,
                mode_id: cx.mode.0.to_string(),
                rf_hz: cx.center,
                ..Default::default()
            };
            self.job = Some(Job::spawn("doctor", move || {
                doctor::diagnose(&c.samples, &ctx, None)
            }));
        }
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
        let Some(r) = &self.res else { return };
        if !r.valid {
            ui.label("The clip is too short (at least 16 384 samples).");
            return;
        }
        ui.separator();
        for f in &r.findings {
            ui.horizontal(|ui| {
                let col = match f.severity {
                    Severity::Bad => egui::Color32::from_rgb(230, 80, 70),
                    Severity::Warn => egui::Color32::from_rgb(230, 180, 60),
                    Severity::Info => ui.visuals().text_color(),
                };
                ui.label(RichText::new(&f.text).color(col));
                match f.fix {
                    Fix::ApplyOffset => {
                        if ui.button("Fix: retune").clicked() {
                            cx.tune(None, Some(cx.offset + f.value));
                        }
                    }
                    Fix::SwitchMode => {
                        if let Some(d) = rusty_air_sdr_modes::registry::lookup(&f.mode_id)
                            && ui.button(format!("Fix: open {}", d.info.name)).clicked()
                        {
                            cx.set_mode(d.info.id);
                        }
                    }
                    Fix::LowerGain | Fix::RaiseGain => {
                        ui.label(format!("(change the gain by {:+.0} dB)", f.value));
                    }
                    _ => {}
                }
            });
        }
        let m = &r.m;
        ui.collapsing("Measurements", |ui| {
            ui.label(format!(
                "RMS {:.1} dBFS, peak {:.2}, clipped {:.3} %, floor {:.1} dBFS/bin, strongest {:.1} dB at {:+.0} Hz ({:.0} Hz wide), DC {:.1} dB, image rejection {:.1} dB",
                m.rms_dbfs, m.peak, m.clip_pct, m.floor_dbfs, m.strongest_over_floor_db, m.strongest_hz, m.strongest_bw_hz, m.dc_over_db, m.image_rej_db
            ));
        });
    }
}

// ------------------------------------------------------------------ self-calibration

#[derive(Default, Serialize, Deserialize)]
pub(super) struct SelfCalSaved {
    history: String,
    serial: String,
    group: String,
    label: String,
}

pub(super) struct SelfCalPanel {
    sh: SharedRc,
    refs: Vec<selfcal::RefChannel>,
    group: String,
    pick: usize,
    am_khz: f64,
    serial: String,
    tcxo: Tcxo,
    store: selfcal::Store,
    avg: PpmAverager,
    job: Option<Job<Estimate>>,
    last: Option<Estimate>,
    msg: String,
}

impl SelfCalPanel {
    pub(super) fn new(sh: SharedRc) -> SelfCalPanel {
        let mut refs = selfcal::all_references();
        refs.push(selfcal::am_carrier(0.0));
        SelfCalPanel {
            sh,
            refs,
            group: "FM".into(),
            pick: 0,
            am_khz: 1000.0,
            serial: "radio".into(),
            tcxo: Tcxo::Unknown,
            store: Default::default(),
            avg: Default::default(),
            job: None,
            last: None,
            msg: String::new(),
        }
    }
    pub(super) fn chosen(&self) -> Option<selfcal::RefChannel> {
        if self.group == "AM" {
            return Some(selfcal::am_carrier(self.am_khz * 1e3));
        }
        self.refs
            .iter()
            .filter(|r| r.group == self.group)
            .nth(self.pick)
            .cloned()
    }
}

impl Panel for SelfCalPanel {
    fn id(&self) -> &'static str {
        "tools_selfcal"
    }
    fn title(&self) -> &str {
        "Frequency calibration"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(j) = &mut self.job
            && let Some(r) = j.poll()
        {
            self.job = None;
            match r {
                Ok(e) => {
                    if e.valid {
                        self.avg.add(e.ppm, e.sigma_ppm);
                    } else {
                        self.msg = "No steady reference was found in the clip. Tune so that the reference is inside the capture, and capture at least 2 s.".into();
                    }
                    self.last = Some(e);
                }
                Err(e) => self.msg = e,
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.label("Measures the clock error (ppm) of the radio against a reference of known frequency in a source capture.");
        clip_line(ui, &self.sh);
        full_band_warning(ui, &self.sh);
        let groups = ["FM", "ATSC", "DVB-T", "DAB", "GSM", "Time", "AM"];
        ui.horizontal(|ui| {
            egui::ComboBox::from_id_salt("sc_group")
                .selected_text(self.group.clone())
                .show_ui(ui, |ui| {
                    for g in groups {
                        if ui.selectable_label(self.group == g, g).clicked() {
                            self.group = g.into();
                            self.pick = 0;
                        }
                    }
                });
            if self.group == "AM" {
                let name_lbl = ui.label("kHz:");
                ui.add(egui::DragValue::new(&mut self.am_khz).range(100.0..=30_000.0)).labelled_by(name_lbl.id);
            } else {
                let list: Vec<String> = self
                    .refs
                    .iter()
                    .filter(|r| r.group == self.group)
                    .map(|r| r.label.clone())
                    .collect();
                egui::ComboBox::from_id_salt("sc_ref")
                    .selected_text(list.get(self.pick).cloned().unwrap_or_default())
                    .height(300.0)
                    .show_ui(ui, |ui| {
                        for (i, l) in list.iter().enumerate() {
                            ui.selectable_value(&mut self.pick, i, l);
                        }
                    });
            }
        });
        let chosen = self.chosen();
        if let Some(r) = &chosen {
            ui.label(format!("{:.6} MHz. {}", r.nominal_hz / 1e6, r.note));
            if matches!(r.kind, RefKind::DecoderOffset | RefKind::GsmFcch) {
                ui.label("This reference needs the offset that its decoder measures; it cannot be measured on a clip here.");
            }
        }
        ui.horizontal(|ui| {
            let name_lbl = ui.label("Radio serial:");
            ui.text_edit_singleline(&mut self.serial).labelled_by(name_lbl.id);
            egui::ComboBox::from_id_salt("sc_tcxo")
                .selected_text(match self.tcxo {
                    Tcxo::Unknown => "TCXO: unknown",
                    Tcxo::No => "No TCXO",
                    Tcxo::Yes => "TCXO",
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.tcxo, Tcxo::Unknown, "TCXO: unknown");
                    ui.selectable_value(&mut self.tcxo, Tcxo::No, "No TCXO");
                    ui.selectable_value(&mut self.tcxo, Tcxo::Yes, "TCXO");
                });
        });
        ui.horizontal(|ui| {
            let measurable = chosen
                .as_ref()
                .is_some_and(|r| matches!(r.kind, RefKind::FmPilot | RefKind::Carrier));
            if self.job.is_some() {
                ui.spinner();
            } else if ui
                .add_enabled(measurable, egui::Button::new("Measure the clip"))
                .clicked()
                && let Some(c) = take_full_band_clip(&self.sh, &mut self.msg)
                && let Some(r) = chosen.clone()
            {
                self.msg.clear();
                let kind = if r.kind == RefKind::FmPilot {
                    LiveKind::FmStation
                } else {
                    LiveKind::Carrier
                };
                self.job = Some(Job::spawn("selfcal", move || {
                    selfcal::measure_clip(&c.samples, c.rate, c.center, kind, r.nominal_hz)
                }));
            }
            if ui.button("Reset the mean").clicked() {
                self.avg.reset();
                crate::notice::show(ui.ctx(), "The mean starts again from the next measurement");
            }
        });
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
        if let Some(e) = &self.last
            && e.valid
        {
            ui.label(format!(
                "Last: {:+.3} ppm (+-{:.3}), SNR {:.0} dB, {:.1} s",
                e.ppm, e.sigma_ppm, e.snr_db, e.seconds
            ));
        }
        if self.avg.count() > 0 {
            let sub = chosen.as_ref().is_some_and(|r| r.sub_carrier);
            let s = selfcal::check_ppm(self.avg.mean(), self.tcxo, sub, self.avg.ci95());
            ui.label(
                RichText::new(format!(
                    "Mean of {}: {:+.3} ppm, 95 % +-{:.3} ppm",
                    self.avg.count(),
                    self.avg.mean(),
                    self.avg.ci95()
                ))
                .strong(),
            );
            for n in &s.notes {
                ui.label(n);
            }
            if s.accepted && ui.button("Keep in the history").clicked() {
                self.store.add(selfcal::Entry {
                    serial: self.serial.clone(),
                    utc: std::time::SystemTime::now()
                        .duration_since(std::time::UNIX_EPOCH)
                        .map(|d| d.as_secs_f64())
                        .unwrap_or(0.0),
                    ppm: self.avg.mean(),
                    sigma_ppm: self.avg.sigma(),
                    temp_c: -999.0,
                    source: chosen.map(|r| r.label).unwrap_or_default(),
                });
            }
        }
        if let Some(v) = self.store.value(&self.serial) {
            ui.label(format!(
                "Value to put in the ppm setting of '{}': {:+.2}",
                self.serial, v
            ));
            if let Some(d) = self.store.drift(&self.serial, 3600.0) {
                ui.label(format!("Drift: {d:+.3} ppm per minute"));
            }
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&SelfCalSaved {
            history: self.store.to_text(),
            serial: self.serial.clone(),
            group: self.group.clone(),
            label: self.chosen().map(|r| r.label).unwrap_or_default(),
        })
        .ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<SelfCalSaved>(saved) {
            self.store = selfcal::Store::from_text(&s.history);
            self.serial = s.serial;
            if !s.group.is_empty() {
                self.group = s.group;
            }
            self.pick = self
                .refs
                .iter()
                .filter(|r| r.group == self.group)
                .position(|r| r.label == s.label)
                .unwrap_or(0);
        }
    }
}
