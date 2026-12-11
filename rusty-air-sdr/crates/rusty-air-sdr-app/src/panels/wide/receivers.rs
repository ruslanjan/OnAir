// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The wideband receivers: many channels of one capture.

use super::*;

pub(super) struct Receivers {
    wide: Rc<Wide>,
    new_mode: ModeId,
    new_mhz: f64,
    new_name: String,
    search: String,
    selected: Option<ChannelId>,
    station: Option<Station>,
    quality: HashMap<ChannelId, QualityMeter>,
    error: String,
    /// Loaded channels that the worker has not shown yet (saved as they are).
    pending: Vec<ChannelSpec>,
}

impl Receivers {
    pub(super) fn new(wide: Rc<Wide>) -> Receivers {
        Receivers {
            wide,
            new_mode: ModeId("pocsag"),
            new_mhz: 0.0,
            new_name: String::new(),
            search: String::new(),
            selected: None,
            station: None,
            quality: HashMap::new(),
            error: String::new(),
            pending: Vec::new(),
        }
    }

    pub(super) fn add(&mut self, spec: ChannelSpec) {
        match self.wide.add(spec.clone()) {
            Ok(_) => self.error.clear(),
            Err(e) => self.error = e,
        }
    }
}

impl Panel for Receivers {
    fn id(&self) -> &'static str {
        "wide_receivers"
    }
    fn title(&self) -> &str {
        "Wide receivers"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }

    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        if engine.add_tap(Box::new(self.wide.tap())).is_none() {
            self.error = "the engine refused the wide tap".into();
        }
        match engine.decode_injector() {
            Some(inj) => {
                self.wide.set_output(Some(Box::new(inj)));
            }
            None => {
                self.wide.set_output(None);
            }
        }
    }

    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if self.station.as_ref() != Some(cx.station) {
            self.station = Some(cx.station.clone());
            self.wide.set_station(cx.station.clone());
        }
        let st = self.wide.status();
        if !st.bank.channels.is_empty() {
            self.pending.clear();
        }
        for c in &st.bank.channels {
            self.quality.entry(c.id).or_default().update(&c.status);
        }
        if self.quality.len() > st.bank.channels.len() {
            self.quality
                .retain(|i, _| st.bank.channels.iter().any(|c| c.id == *i));
        }
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let st = self.wide.status();
        let b = &st.bank;
        ui.horizontal_wrapped(|ui| {
            if b.rate > 0.0 {
                ui.label(format!(
                    "Span {} MHz, {:.3} Msps",
                    mhz(b.center),
                    b.rate / 1e6
                ));
            } else {
                ui.label("No span yet (start the radio).");
            }
            if b.bins > 0 {
                ui.label(format!("polyphase bank: {} bins", b.bins));
            }
            ui.label(format!("load {:.0} %", b.load * 100.0));
            if st.dropped_blocks > 0 {
                ui.colored_label(
                    egui::Color32::YELLOW,
                    format!("{} blocks dropped (too slow)", st.dropped_blocks),
                );
            }
            if b.dropped_decodes > 0 {
                ui.label(format!("{} decodes lost", b.dropped_decodes));
            }
        });
        ui.separator();
        // ---- add a channel
        ui.horizontal_wrapped(|ui| {
            ui.label("Add");
            mode_picker(ui, "wide-new-mode", &mut self.new_mode, &mut self.search);
            ui.label("at");
            ui.add(
                egui::DragValue::new(&mut self.new_mhz)
                    .range(0.0..=100_000.0)
                    .speed(0.001)
                    .max_decimals(6)
                    .suffix(" MHz"),
            );
            if ui
                .button("Here")
                .on_hover_text("The mode and frequency of the main receiver")
                .clicked()
            {
                self.new_mhz = (cx.center + cx.offset) / 1e6;
                self.new_mode = cx.mode;
            }
            ui.add(
                egui::TextEdit::singleline(&mut self.new_name)
                    .hint_text("name")
                    .desired_width(100.0),
            );
            if ui.button("Add").clicked() {
                let spec =
                    ChannelSpec::new(self.new_mode, self.new_mhz * 1e6).named(self.new_name.trim());
                self.add(spec);
                self.new_name.clear();
            }
        });
        if !self.error.is_empty() {
            ui.colored_label(egui::Color32::LIGHT_RED, &self.error);
        }
        ui.separator();
        // ---- the channels
        let mut remove = None;
        let mut toggle = None;
        egui::ScrollArea::vertical()
            .id_salt("wide-channels")
            .max_height(260.0)
            .show(ui, |ui| {
                egui::Grid::new("wide-channel-grid")
                    .num_columns(10)
                    .striped(true)
                    .show(ui, |ui| {
                        for h in [
                            "Name", "MHz", "Mode", "State", "Level", "SNR", "Quality", "Decodes",
                            "Last", "",
                        ] {
                            ui.strong(h);
                        }
                        ui.end_row();
                        for c in &b.channels {
                            let sel = self.selected == Some(c.id);
                            if ui.selectable_label(sel, c.spec.label()).clicked() {
                                self.selected = if sel { None } else { Some(c.id) };
                            }
                            ui.monospace(mhz(c.spec.freq_hz));
                            ui.label(registry::name(c.spec.mode));
                            let state = match c.state {
                                ChannelState::Running => egui::RichText::new(c.state.text()),
                                _ => egui::RichText::new(c.state.text()).weak(),
                            };
                            ui.label(state).on_hover_text(&c.path);
                            ui.monospace(if c.level_db > -190.0 {
                                format!("{:.1} dB", c.level_db)
                            } else {
                                "-".into()
                            });
                            ui.monospace(
                                c.status
                                    .snr_db
                                    .map(|s| format!("{s:.1} dB"))
                                    .unwrap_or_else(|| "-".into()),
                            );
                            let q = self.quality.get(&c.id).map(|q| q.report().clone());
                            ui.label(q.map_or("-".to_owned(), |q| {
                                if q.valid {
                                    format!("{} ({:.0} %)", q.label, q.percent)
                                } else {
                                    q.label.to_owned()
                                }
                            }));
                            ui.monospace(c.decodes.to_string());
                            ui.label(
                                c.recent
                                    .last()
                                    .map(|(_, s)| s.chars().take(48).collect::<String>())
                                    .unwrap_or_default(),
                            );
                            ui.horizontal(|ui| {
                                if ui
                                    .small_button("Listen")
                                    .on_hover_text("Tune the main receiver here")
                                    .clicked()
                                {
                                    let f = c.spec.freq_hz;
                                    if b.rate > 0.0 && (f - b.center).abs() < 0.45 * b.rate {
                                        cx.tune(None, Some(f - b.center));
                                    } else {
                                        cx.tune(Some(f), Some(0.0));
                                    }
                                    cx.set_mode(c.spec.mode);
                                }
                                let on = c.spec.enabled;
                                if ui.small_button(if on { "Off" } else { "On" }).clicked() {
                                    toggle = Some((c.id, !on));
                                }
                                if ui.small_button("Remove").clicked() {
                                    remove = Some(c.id);
                                }
                            });
                            ui.end_row();
                        }
                    });
            });
        if let Some(id) = remove {
            self.wide.remove(id);
            self.quality.remove(&id);
        }
        if let Some((id, on)) = toggle
            && let Some(c) = b.channels.iter().find(|c| c.id == id)
        {
            let mut s = c.spec.clone();
            s.enabled = on;
            self.wide.update(id, s);
        }
        // ---- the selected channel
        if let Some(c) = self
            .selected
            .and_then(|id| b.channels.iter().find(|c| c.id == id))
        {
            ui.separator();
            ui.strong(c.spec.label());
            if !c.status.text.is_empty() {
                ui.label(&c.status.text);
            }
            if !c.note.is_empty() {
                ui.colored_label(egui::Color32::YELLOW, &c.note);
            }
            egui::ScrollArea::vertical()
                .id_salt("wide-detail")
                .max_height(200.0)
                .show(ui, |ui| {
                    for (t, s) in c.recent.iter().rev() {
                        let age = t.elapsed().map(|d| d.as_secs()).unwrap_or(0);
                        ui.monospace(format!("{age:>5} s  {s}"));
                    }
                    if !c.text.is_empty() {
                        ui.separator();
                        let tail: String = c
                            .text
                            .chars()
                            .rev()
                            .take(2000)
                            .collect::<Vec<_>>()
                            .into_iter()
                            .rev()
                            .collect();
                        ui.monospace(tail);
                    }
                    for t in &c.tables {
                        ui.separator();
                        ui.strong(&t.title);
                        egui::Grid::new(format!("wide-table-{}-{}", c.id.0, t.key))
                            .striped(true)
                            .show(ui, |ui| {
                                for h in &t.columns {
                                    ui.strong(h);
                                }
                                ui.end_row();
                                for r in t.rows.iter().take(50) {
                                    for v in r {
                                        ui.label(v);
                                    }
                                    ui.end_row();
                                }
                            });
                    }
                });
        }
        if !b.notes.is_empty() {
            ui.separator();
            ui.collapsing(format!("Notes ({})", b.notes.len()), |ui| {
                for n in b.notes.iter().rev() {
                    ui.label(n);
                }
            });
        }
    }

    fn save(&self) -> Option<String> {
        // the channels as the worker has them (a receiver may have moved one)
        let st = self.wide.status();
        // (the channels of the automatic search are not saved)
        let mut v: Vec<&ChannelSpec> = st
            .bank
            .channels
            .iter()
            .filter(|c| c.id.0 < AUTO_ID_BASE)
            .map(|c| &c.spec)
            .collect();
        if v.is_empty() {
            v = self.pending.iter().collect();
        }
        serde_json::to_string(&v).ok()
    }

    fn load(&mut self, saved: &str) {
        let Ok(v) = serde_json::from_str::<Vec<ChannelSpec>>(saved) else {
            return;
        };
        for s in v.into_iter().take(rusty_air_sdr_wide::bank::MAX_CHANNELS) {
            if registry::get(s.mode).is_some() {
                self.pending.push(s.clone());
                self.add(s);
            }
        }
    }
}
