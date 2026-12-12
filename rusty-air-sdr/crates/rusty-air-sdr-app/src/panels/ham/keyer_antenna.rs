// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `ham_keyer` and `ham_antenna`: the CW keyer and the antenna designer.

use super::*;

#[derive(Serialize, Deserialize)]
#[serde(default)]
pub(super) struct KeyerSettings {
    cfg: KeyerCfg,
    tone_hz: f64,
    memories: Vec<String>,
}

impl Default for KeyerSettings {
    fn default() -> Self {
        KeyerSettings {
            cfg: KeyerCfg::default(),
            tone_hz: 700.0,
            memories: vec![
                "CQ CQ CQ DE {CALL} {CALL} K".into(),
                "TU 5NN".into(),
                "{CALL}".into(),
                "AGN?".into(),
            ],
        }
    }
}

/// 16-bit mono WAV.
pub(super) fn wav_bytes(a: &[f32], rate: u32) -> Vec<u8> {
    let data = (a.len() * 2) as u32;
    let mut v = Vec::with_capacity(44 + data as usize);
    v.extend_from_slice(b"RIFF");
    v.extend_from_slice(&(36 + data).to_le_bytes());
    v.extend_from_slice(b"WAVEfmt ");
    v.extend_from_slice(&16u32.to_le_bytes());
    v.extend_from_slice(&1u16.to_le_bytes());
    v.extend_from_slice(&1u16.to_le_bytes());
    v.extend_from_slice(&rate.to_le_bytes());
    v.extend_from_slice(&(rate * 2).to_le_bytes());
    v.extend_from_slice(&2u16.to_le_bytes());
    v.extend_from_slice(&16u16.to_le_bytes());
    v.extend_from_slice(b"data");
    v.extend_from_slice(&data.to_le_bytes());
    for x in a {
        v.extend_from_slice(&((x.clamp(-1.0, 1.0) * 32767.0 * 0.8) as i16).to_le_bytes());
    }
    v
}

/// The CW keyer: the memories as key timing and as a keyed tone (saved as WAV). Nothing is transmitted here.
#[derive(Default)]
pub(super) struct KeyerPanel {
    s: KeyerSettings,
    text: String,
    info: String,
    job: Job<Result<String, String>>,
}

impl KeyerPanel {
    pub(super) fn expand(&self, t: &str, call: &str) -> String {
        t.replace("{CALL}", if call.is_empty() { "N0CALL" } else { call })
    }
}

impl Panel for KeyerPanel {
    fn id(&self) -> &'static str {
        "ham_keyer"
    }
    fn title(&self) -> &str {
        "CW keyer"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(r) = self.job.poll() {
            self.info = r.unwrap_or_else(|e| e);
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let c = &mut self.s.cfg;
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_label("Mode")
                .selected_text(c.mode.name())
                .show_ui(ui, |ui| {
                    for m in KeyerMode::ALL {
                        ui.selectable_value(&mut c.mode, m, m.name());
                    }
                });
            ui.add(
                egui::DragValue::new(&mut c.wpm)
                    .range(5.0..=60.0)
                    .speed(0.2)
                    .suffix(" WPM"),
            );
            ui.label("Weight");
            ui.add(
                egui::DragValue::new(&mut c.weight)
                    .range(25.0..=75.0)
                    .speed(0.2)
                    .suffix(" %"),
            );
            ui.label("Dash");
            ui.add(
                egui::DragValue::new(&mut c.dash_ratio)
                    .range(2.5..=4.5)
                    .speed(0.01),
            );
            ui.checkbox(&mut c.swap, "Swap paddles");
            ui.label("Tone");
            ui.add(
                egui::DragValue::new(&mut self.s.tone_hz)
                    .range(300.0..=1200.0)
                    .speed(1.0)
                    .suffix(" Hz"),
            );
        });
        ui.separator();
        let call = cx.station.callsign.clone();
        let mut pick = None;
        for (i, m) in self.s.memories.iter_mut().enumerate() {
            ui.horizontal(|ui| {
                let name_lbl = ui.label(format!("M{}", i + 1));
                ui.add(egui::TextEdit::singleline(m).desired_width(260.0)).labelled_by(name_lbl.id);
                if ui.button("Use").clicked() {
                    pick = Some(i);
                }
            });
        }
        if let Some(i) = pick {
            self.text = self.expand(&self.s.memories[i], &call);
        }
        ui.horizontal(|ui| {
            let name_lbl = ui.label("Text");
            ui.add(egui::TextEdit::singleline(&mut self.text).desired_width(300.0)).labelled_by(name_lbl.id);
        });
        ui.horizontal(|ui| {
            let busy = self.job.running();
            if ui
                .add_enabled(
                    !self.text.trim().is_empty(),
                    egui::Button::new("Check timing"),
                )
                .clicked()
            {
                let e = keyer_text(&self.text, &self.s.cfg, 0.0);
                let (back, wpm) = keyer_decode(&e);
                let secs = e.last().map_or(0.0, |x| x.ms / 1000.0);
                self.info = format!(
                    "{} key-downs, {secs:.1} s; read back at {wpm:.0} WPM: {back}",
                    e.len() / 2
                );
            }
            if ui
                .add_enabled(
                    !busy && !self.text.trim().is_empty(),
                    egui::Button::new("Save tone as WAV"),
                )
                .clicked()
                && let Some(path) = save_file("Save the keyed tone", "cw.wav")
            {
                let (text, cfg, hz) = (self.text.clone(), self.s.cfg, self.s.tone_hz);
                self.job = Job::start(move || {
                    let a = keyer_audio(&keyer_text(&text, &cfg, 0.0), hz, 48000.0, 5.0);
                    std::fs::write(&path, wav_bytes(&a, 48000)).map_err(|e| e.to_string())?;
                    Ok(format!(
                        "Saved {} ({:.1} s)",
                        path.display(),
                        a.len() as f64 / 48000.0
                    ))
                });
            }
        });
        if !self.info.is_empty() {
            ui.label(&self.info);
        }
        ui.small("Nothing is transmitted here. A transmitter takes the keyer output through its own safety checks.");
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        self.s = load_json(saved);
    }
}

// ---------------------------------------------------------------- antenna designer

#[derive(Serialize, Deserialize)]
#[serde(default)]
pub(super) struct AntSettings {
    template: String,
    mhz: f64,
    ground: u8,
}

impl Default for AntSettings {
    fn default() -> Self {
        AntSettings {
            template: "dipole".into(),
            mhz: 14.15,
            ground: 0,
        }
    }
}

pub(super) struct AntResult {
    note: String,
    lines: Vec<(String, String)>,
    sweep: Vec<(f64, f64)>,
}

#[derive(Default)]
pub(super) struct AntennaPanel {
    s: AntSettings,
    params: Vec<rusty_air_sdr_ham::antd::templates::TParam>,
    params_for: (String, u64),
    params_job: Job<Vec<rusty_air_sdr_ham::antd::templates::TParam>>,
    job: Option<Job<AntResult>>,
    cancel: Arc<AtomicBool>,
    result: Option<AntResult>,
}

/// The ground of the "Ground" box: 0 free space, 1 perfect, 2 real. Free
/// space is a ground of its own, not the template's usual ground (finding
/// B18: a dipole in "Free space" got the real ground of an HF template).
pub(super) fn ground_choice(sel: u8) -> Ground {
    Ground {
        kind: match sel {
            1 => GroundType::Perfect,
            2 => GroundType::Real,
            _ => GroundType::Free,
        },
        ..Default::default()
    }
}

impl AntennaPanel {
    pub(super) fn compute(&mut self) {
        let id = self.s.template.clone();
        let f = self.s.mhz * 1e6;
        let prm = self.params.clone();
        let ground = Some(ground_choice(self.s.ground));
        let z0 = TEMPLATES.iter().find(|t| t.id == id).map_or(50.0, |t| t.z0);
        self.cancel = Arc::new(AtomicBool::new(false));
        let cancel = self.cancel.clone();
        self.job = Some(Job::start(move || {
            let (m, note) = build_template(&id, f, &prm, ground);
            let s = solve(&m, f);
            let mut lines = Vec::new();
            if !s.ok {
                return AntResult {
                    note,
                    lines: vec![("Error".into(), s.error)],
                    sweep: Vec::new(),
                };
            }
            let p = pattern(&m, &s, 5.0, 5.0);
            let fg = figures(&m, &s, &p);
            lines.push((
                "Feed impedance".into(),
                format!("{:.1} {:+.1}j Ω", s.zin.re, s.zin.im),
            ));
            lines.push((
                format!("SWR ({z0:.0} Ω)"),
                format!("{:.2}", vswr(s.zin, z0)),
            ));
            lines.push(("Gain".into(), format!("{:.2} dBi", fg.max_dbi)));
            lines.push(("Front to back".into(), format!("{:.1} dB", fg.fb_db)));
            lines.push((
                "Take-off angle".into(),
                if m.ground.kind == GroundType::Free {
                    "none (free space)".into()
                } else {
                    format!("{:.0}°", fg.takeoff_deg)
                },
            ));
            lines.push((
                "Efficiency".into(),
                format!("{:.0} %", fg.efficiency * 100.0),
            ));
            let c = cancel.clone();
            let sw = sweep(&m, f * 0.95, f * 1.05, 21, z0, &move || {
                c.load(std::sync::atomic::Ordering::Relaxed)
            });
            let sweep = sw
                .iter()
                .filter(|p| p.ok)
                .map(|p| (p.f_hz / 1e6, p.swr.min(10.0)))
                .collect();
            AntResult { note, lines, sweep }
        }));
    }
}

impl Panel for AntennaPanel {
    fn id(&self) -> &'static str {
        "ham_antenna"
    }
    fn title(&self) -> &str {
        "Antenna designer"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(j) = &mut self.job
            && let Some(r) = j.poll()
        {
            self.result = Some(r);
            self.job = None;
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.horizontal(|ui| {
            egui::ComboBox::from_label("Antenna")
                .selected_text(
                    TEMPLATES
                        .iter()
                        .find(|t| t.id == self.s.template)
                        .map_or("?", |t| t.name),
                )
                .show_ui(ui, |ui| {
                    for t in TEMPLATES {
                        ui.selectable_value(&mut self.s.template, t.id.to_string(), t.name);
                    }
                });
            ui.label("MHz");
            ui.add(
                egui::DragValue::new(&mut self.s.mhz)
                    .speed(0.01)
                    .range(0.1..=3000.0),
            );
            egui::ComboBox::from_label("Ground")
                .selected_text(["Free space", "Perfect", "Real"][self.s.ground.min(2) as usize])
                .show_ui(ui, |ui| {
                    for (i, n) in ["Free space", "Perfect", "Real"].iter().enumerate() {
                        ui.selectable_value(&mut self.s.ground, i as u8, *n);
                    }
                });
        });
        // the defaults of some templates are tuned by the solver: make them on a worker thread
        if let Some(p) = self.params_job.poll() {
            self.params = p;
        }
        let key = (self.s.template.clone(), self.s.mhz.to_bits());
        if self.params_for != key && !self.params_job.running() {
            let (id, f) = (self.s.template.clone(), self.s.mhz * 1e6);
            self.params_job = Job::start(move || template_params(&id, f));
            self.params_for = key;
        }
        if let Some(t) = TEMPLATES.iter().find(|t| t.id == self.s.template) {
            ui.label(t.blurb);
        }
        egui::Grid::new("ham_ant_params").show(ui, |ui| {
            for p in &mut self.params {
                ui.label(p.label);
                ui.add(
                    egui::DragValue::new(&mut p.value)
                        .speed((p.hi - p.lo) / 500.0)
                        .range(p.lo..=p.hi),
                );
                ui.end_row();
            }
        });
        ui.horizontal(|ui| {
            let busy = self.job.is_some() || self.params_job.running();
            if ui
                .add_enabled(!busy, egui::Button::new("Compute"))
                .clicked()
            {
                self.compute();
            }
            if busy {
                ui.spinner();
                if ui.button("Stop").clicked() {
                    self.cancel
                        .store(true, std::sync::atomic::Ordering::Relaxed);
                }
            }
        });
        if let Some(r) = &self.result {
            if !r.note.is_empty() {
                ui.label(&r.note);
            }
            egui::Grid::new("ham_ant_res").show(ui, |ui| {
                for (k, v) in &r.lines {
                    ui.label(k);
                    ui.label(RichText::new(v).strong());
                    ui.end_row();
                }
            });
            if !r.sweep.is_empty() {
                let pts: egui_plot::PlotPoints = r.sweep.iter().map(|&(f, s)| [f, s]).collect();
                egui_plot::Plot::new("ham_ant_swr")
                    .height(160.0)
                    .x_axis_label("MHz")
                    .y_axis_label("SWR")
                    .show(ui, |p| p.line(egui_plot::Line::new("SWR", pts)));
            }
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        self.s = load_json(saved);
    }
}
