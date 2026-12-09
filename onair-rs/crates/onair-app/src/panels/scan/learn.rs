// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the Learn tab: watchlists, automation rules and decode
//! triggers.

use super::*;


#[derive(Default)]
pub(super) struct WatchPanel {
    w: Watcher,
    alerts: VecDeque<String>,
    edit_values: Vec<String>,
}

impl Panel for WatchPanel {
    fn id(&self) -> &'static str {
        "scan_watchlists"
    }
    fn title(&self) -> &str {
        "Watchlists"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if self.w.lists.is_empty() || cx.new_decodes.is_empty() {
            return;
        }
        let now = wall_now();
        for ev in decode_events(cx) {
            for a in self.w.process(&ev, now) {
                let mut line = format!("{} {}: {}", clock(now), a.title, a.body);
                if !a.hit.delivered {
                    line += &format!(" (not sent: {})", a.hit.why);
                } else if !a.requests.is_empty() {
                    line += " (push sending is not in this build: see the net package)";
                }
                for e in &a.errors {
                    line += &format!(" [{e}]");
                }
                push_row(&mut self.alerts, line);
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.checkbox(&mut self.w.settings.enabled, "Alerts on");
        ui.horizontal(|ui| {
            ui.label("Same thing again after");
            ui.add(egui::DragValue::new(&mut self.w.settings.cooldown_s).range(0.0..=86_400.0).suffix(" s"));
            ui.label("At most per hour (0: no limit)");
            ui.add(egui::DragValue::new(&mut self.w.settings.max_per_hour).range(0..=10_000));
        });
        if self.edit_values.len() != self.w.lists.len() {
            self.edit_values = self.w.lists.iter().map(|l| watchlist::join_values(&l.values)).collect();
        }
        let mut remove = None;
        for (i, l) in self.w.lists.iter_mut().enumerate() {
            ui.separator();
            ui.horizontal(|ui| {
                ui.checkbox(&mut l.enabled, "");
                ui.text_edit_singleline(&mut l.name);
                egui::ComboBox::from_id_salt(("watch_kind", i)).selected_text(l.kind.name()).show_ui(ui, |ui| {
                    for k in WatchKind::ALL {
                        ui.selectable_value(&mut l.kind, k, k.name());
                    }
                });
                if ui.small_button("Remove").clicked() {
                    remove = Some(i);
                }
            });
            ui.label("Values (one per line or comma separated; a trailing * is a prefix):");
            if ui.add(egui::TextEdit::multiline(&mut self.edit_values[i]).desired_rows(2).desired_width(f32::INFINITY)).changed() {
                l.values = watchlist::split_values(&self.edit_values[i]);
            }
        }
        if let Some(i) = remove {
            self.w.lists.remove(i);
            self.edit_values.remove(i);
        }
        if ui.button("Add a list").clicked() {
            self.w.lists.push(WatchList { id: format!("list{}", self.w.lists.len() + 1), ..WatchList::default() });
        }
        ui.separator();
        ui.label(format!("Alerts ({} sent)", self.w.alerts_sent()));
        egui::ScrollArea::vertical().id_salt("watch_alerts").max_height(200.0).show(ui, |ui| {
            for a in self.alerts.iter().rev() {
                ui.label(a);
            }
        });
    }
    fn save(&self) -> Option<String> {
        Some(watchlist::to_json(&self.w.lists, &self.w.settings))
    }
    fn load(&mut self, saved: &str) {
        if let Ok((l, s)) = watchlist::from_json(saved) {
            self.w = Watcher::new(l, s);
            self.edit_values.clear();
        }
    }
}

// =============================================================================================== rules

#[derive(Default, Serialize, Deserialize)]
#[serde(default)]
struct RulesSaved {
    rules: Vec<AutoRule>,
    settings: EngineSettings,
}

#[derive(Default)]
pub(super) struct RulesPanel {
    saved: RulesSaved,
    runner: Option<AutoRunner>,
    text: String,
    note: String,
    notices: VecDeque<String>,
}

impl RulesPanel {
    fn runner(&mut self) -> &AutoRunner {
        if self.runner.is_none() {
            let r = AutoRunner::spawn();
            r.send(AutoCmd::Settings(self.saved.settings.clone()));
            r.send(AutoCmd::Rules(self.saved.rules.clone()));
            self.runner = Some(r);
        }
        self.runner.as_ref().expect("made above")
    }
}

impl Panel for RulesPanel {
    fn id(&self) -> &'static str {
        "scan_rules"
    }
    fn title(&self) -> &str {
        "Automation rules"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if self.saved.rules.is_empty() && self.runner.is_none() {
            return;
        }
        let events = decode_events(cx);
        let r = self.runner();
        for e in events {
            r.submit(e);
        }
        for q in r.take_requests() {
            match q.kind.as_str() {
                "tune" => {
                    let f = q.p.get("freq_mhz").and_then(|s| s.trim().parse::<f64>().ok());
                    if let Some(m) = q.p.get("mode").filter(|m| !m.is_empty()) {
                        cx.set_mode(ModeId::intern(m));
                    }
                    if let Some(f) = f.filter(|f| *f > 0.0) {
                        cx.tune(Some(f * 1e6), Some(0.0));
                    }
                }
                "webhook" => push_row(&mut self.notices, format!("{} webhook built, not sent (sending comes with the net package)", clock(wall_now()))),
                k => {
                    let t = q.p.get("title").cloned().unwrap_or_default();
                    let b = q.p.get("body").cloned().unwrap_or_default();
                    push_row(&mut self.notices, format!("{} {k}: {t} {b}", clock(wall_now())));
                }
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.label("The rules as JSON (a list). The 'run' action is not available.");
        if self.text.is_empty() {
            self.text = serde_json::to_string_pretty(&self.saved.rules).unwrap_or_default();
        }
        egui::ScrollArea::vertical().id_salt("rules_text").max_height(220.0).show(ui, |ui| {
            ui.add(egui::TextEdit::multiline(&mut self.text).code_editor().desired_width(f32::INFINITY));
        });
        ui.horizontal(|ui| {
            if ui.button("Apply").clicked() {
                match serde_json::from_str::<Vec<AutoRule>>(&self.text) {
                    Err(e) => self.note = format!("bad JSON: {e}"),
                    Ok(mut rules) => {
                        let mut problems = Vec::new();
                        for r in &mut rules {
                            if r.id.is_empty() {
                                r.id = automation::make_id(&r.name);
                            }
                            if let Some(p) = automation::validate_rule(r) {
                                problems.push(format!("{}: {p}", r.name));
                            }
                        }
                        if problems.is_empty() {
                            self.saved.rules = rules;
                            let rr = self.saved.rules.clone();
                            self.runner().send(AutoCmd::Rules(rr));
                            self.note = "Applied.".into();
                        } else {
                            self.note = problems.join("; ");
                        }
                    }
                }
            }
            if ui.button("Add an example").clicked() {
                let mut v: Vec<AutoRule> = serde_json::from_str(&self.text).unwrap_or_default();
                v.push(AutoRule {
                    name: "Emergency squawk".into(),
                    trigger: "adsb.*".into(),
                    when: "squawk == \"7700\"".into(),
                    actions: vec![automation::ActionSpec::new("notify", &[("title", "Squawk 7700"), ("body", "{{callsign}} {{hex}}")])],
                    ..AutoRule::default()
                });
                self.text = serde_json::to_string_pretty(&v).unwrap_or_default();
            }
        });
        if !self.note.is_empty() {
            ui.label(&self.note);
        }
        if let Some(r) = &self.runner {
            let (firings, stats) = r.firings();
            egui::CollapsingHeader::new("Rule counters").show(ui, |ui| {
                for (id, s, err) in &stats {
                    ui.label(format!("{id}: matched {}, fired {}, held back {}, errors {} {err}", s.matched, s.fired, s.suppressed, s.errors));
                }
                if r.dropped() > 0 {
                    ui.label(format!("{} events dropped (queue full)", r.dropped()));
                }
            });
            egui::CollapsingHeader::new(format!("Firings ({})", firings.len())).default_open(true).show(ui, |ui| {
                egui::ScrollArea::vertical().id_salt("rules_fire").max_height(160.0).show(ui, |ui| {
                    for f in firings.iter().rev() {
                        ui.label(format!("{} {} {} {} {}", clock(f.time), f.rule, f.event_type, f.summary, f.actions.join(", ")));
                    }
                });
            });
        }
        egui::CollapsingHeader::new("Notices").show(ui, |ui| {
            for n in self.notices.iter().rev() {
                ui.label(n);
            }
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.saved).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<RulesSaved>(saved) {
            self.saved = s;
            self.text.clear();
            if let Some(r) = &self.runner {
                r.send(AutoCmd::Rules(self.saved.rules.clone()));
            }
        }
    }
}

// =============================================================================================== triggers

#[derive(Default, Serialize, Deserialize)]
#[serde(default)]
struct TriggerSaved {
    rules: Vec<trigger::Rule>,
    settings: trigger::Settings,
}

#[derive(Default)]
pub(super) struct TriggerPanel {
    saved: TriggerSaved,
    compiled: Vec<Compiled>,
    planner: Planner,
    matches: VecDeque<String>,
    clips: VecDeque<String>,
}

impl TriggerPanel {
    fn compile(&mut self) {
        self.compiled = self.saved.rules.iter().filter(|r| r.enabled).cloned().map(Compiled::new).collect();
        self.planner.settings = self.saved.settings.clone();
    }
}

impl Panel for TriggerPanel {
    fn id(&self) -> &'static str {
        "scan_triggers"
    }
    fn title(&self) -> &str {
        "Decode triggers"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if self.compiled.len() != self.saved.rules.iter().filter(|r| r.enabled).count() {
            self.compile();
        }
        let now = wall_now();
        if !self.compiled.is_empty() {
            for ev in decode_events(cx) {
                for c in &self.compiled {
                    if let Some(text) = c.matches(&ev) {
                        let name = c.rule.name.clone();
                        push_row(&mut self.matches, format!("{} {name}: {text}", clock(now)));
                        self.planner.on_match(now, &name, &text, &ev.mode, ev.freq_hz);
                    }
                }
            }
        }
        for c in self.planner.poll(now) {
            push_row(
                &mut self.clips,
                format!("clip {} to {} ({} matches): not recorded, the IQ recorder comes with the audio package", clock(c.start), clock(c.end), c.matches.len()),
            );
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let mut changed = false;
        let mut remove = None;
        for (i, r) in self.saved.rules.iter_mut().enumerate() {
            ui.horizontal(|ui| {
                changed |= ui.checkbox(&mut r.enabled, "").changed();
                changed |= ui.add(egui::TextEdit::singleline(&mut r.name).desired_width(100.0)).changed();
                egui::ComboBox::from_id_salt(("trig_kind", i)).selected_text(r.kind.name()).show_ui(ui, |ui| {
                    for k in trigger::Kind::ALL {
                        changed |= ui.selectable_value(&mut r.kind, k, k.name()).changed();
                    }
                });
                ui.label("mode");
                changed |= ui.add(egui::TextEdit::singleline(&mut r.mode).desired_width(60.0)).changed();
                ui.label("pattern");
                changed |= ui.add(egui::TextEdit::singleline(&mut r.pattern).desired_width(160.0)).changed();
                if let Some(p) = trigger::rule_problem(r) {
                    ui.colored_label(egui::Color32::LIGHT_RED, p);
                }
                if ui.small_button("Remove").clicked() {
                    remove = Some(i);
                }
            });
        }
        if let Some(i) = remove {
            self.saved.rules.remove(i);
            changed = true;
        }
        if ui.button("Add a trigger").clicked() {
            self.saved.rules.push(trigger::Rule { id: format!("t{}", self.saved.rules.len() + 1), ..trigger::Rule::default() });
            changed = true;
        }
        ui.horizontal(|ui| {
            ui.label("Before");
            changed |= ui.add(egui::DragValue::new(&mut self.saved.settings.pre_s).range(0.0..=600.0).suffix(" s")).changed();
            ui.label("After");
            changed |= ui.add(egui::DragValue::new(&mut self.saved.settings.post_s).range(0.0..=600.0).suffix(" s")).changed();
        });
        if changed {
            self.compile();
        }
        egui::CollapsingHeader::new(format!("Matches ({})", self.matches.len())).default_open(true).show(ui, |ui| {
            egui::ScrollArea::vertical().id_salt("trig_m").max_height(160.0).show(ui, |ui| {
                for m in self.matches.iter().rev() {
                    ui.label(m);
                }
            });
        });
        egui::CollapsingHeader::new("Planned clips").show(ui, |ui| {
            for c in self.clips.iter().rev() {
                ui.label(c);
            }
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.saved).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<TriggerSaved>(saved) {
            self.saved = s;
            self.compile();
        }
    }
}
