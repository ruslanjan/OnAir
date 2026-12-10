// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `scan_scheduler`: timed jobs that tune the radio.

use super::*;

#[derive(Default)]
pub(super) struct SchedulerPanel {
    jobs: Vec<Job>,
    settings: sched::Settings,
    runner: Option<SchedRunner>,
    messages: VecDeque<String>,
    // the "add a job" form
    name: String,
    freq_mhz: f64,
    mode: String,
    hour: u32,
    minute: u32,
    duration_min: i64,
    cron: String,
    note: String,
}

impl SchedulerPanel {
    fn runner(&mut self) -> &SchedRunner {
        if self.runner.is_none() {
            let s = Scheduler::new(self.jobs.clone(), self.settings.clone());
            self.runner = Some(SchedRunner::spawn(s, None));
        }
        self.runner.as_ref().expect("made above")
    }
    fn push_jobs(&mut self) {
        let j = self.jobs.clone();
        if !self.runner().send(SchedCmd::SetJobs(j)) {
            self.note = "The scheduler is busy: try again.".into();
        }
    }
}

impl Panel for SchedulerPanel {
    fn id(&self) -> &'static str {
        "scan_scheduler"
    }
    fn title(&self) -> &str {
        "Scheduler"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if self.jobs.is_empty() && self.runner.is_none() {
            return;
        }
        let radio = RadioState {
            freq_hz: cx.center + cx.offset,
            mode: cx.mode.as_str().to_owned(),
            gain_db: -1.0,
            running: cx.snapshot.running,
        };
        let r = self.runner();
        r.set_radio(radio);
        for q in r.take_requests() {
            match q {
                HostRequest::Apply(a) => {
                    if !a.mode.is_empty() {
                        cx.set_mode(ModeId::intern(&a.mode));
                    }
                    if a.freq_hz > 0.0 {
                        cx.tune(Some(a.freq_hz), Some(0.0));
                    }
                    if a.gain_db >= 0.0 {
                        cx.send(Command::SetGain(Some(a.gain_db as f32)));
                    }
                }
                HostRequest::Restore(s) => {
                    if !s.mode.is_empty() {
                        cx.set_mode(ModeId::intern(&s.mode));
                    }
                    if s.freq_hz > 0.0 {
                        cx.tune(Some(s.freq_hz), Some(0.0));
                    }
                }
                HostRequest::Warn(w) => {
                    push_row(&mut self.messages, format!("{} {w}", clock(wall_now())))
                }
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let view = self.runner.as_ref().map(|r| r.view()).unwrap_or_default();
        ui.label(format!(
            "Times are in the zone: {}",
            self.settings.zone.describe()
        ));
        if let Some((id, end)) = &view.active {
            ui.horizontal(|ui| {
                ui.label(format!("Running: {id}, ends {}", clock(*end as f64)));
                if ui.button("Stop").clicked() {
                    self.runner().send(SchedCmd::StopActive);
                }
            });
        }
        if !view.warning.is_empty() {
            ui.colored_label(egui::Color32::YELLOW, &view.warning);
        }
        egui::CollapsingHeader::new("Add a daily job").show(ui, |ui| {
            egui::Grid::new("sched_add").num_columns(2).show(ui, |ui| {
                ui.label("Name");
                ui.text_edit_singleline(&mut self.name);
                ui.end_row();
                ui.label("Frequency (0: leave)");
                ui.add(
                    egui::DragValue::new(&mut self.freq_mhz)
                        .range(0.0..=10_000.0)
                        .speed(0.01)
                        .suffix(" MHz"),
                );
                ui.end_row();
                ui.label("Mode (empty: leave)");
                ui.text_edit_singleline(&mut self.mode);
                ui.end_row();
                ui.label("Time");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut self.hour).range(0..=23));
                    ui.label(":");
                    ui.add(egui::DragValue::new(&mut self.minute).range(0..=59));
                });
                ui.end_row();
                ui.label("Or a cron line");
                ui.text_edit_singleline(&mut self.cron);
                ui.end_row();
                ui.label("Duration");
                ui.add(
                    egui::DragValue::new(&mut self.duration_min)
                        .range(1..=1440)
                        .suffix(" min"),
                );
                ui.end_row();
            });
            if ui.button("Add").clicked() {
                let when = if self.cron.trim().is_empty() {
                    Schedule::Daily {
                        hour: self.hour,
                        minute: self.minute,
                    }
                } else {
                    Schedule::Cron {
                        line: self.cron.trim().to_owned(),
                    }
                };
                if let Some(p) = when.problem() {
                    self.note = p;
                } else {
                    let mut j = Job {
                        id: sched::new_job_id(&self.jobs),
                        name: if self.name.trim().is_empty() {
                            "Job".into()
                        } else {
                            self.name.trim().into()
                        },
                        when,
                        duration_s: self.duration_min.max(1) * 60,
                        ..Job::default()
                    };
                    j.action.freq_hz = self.freq_mhz * 1e6;
                    j.action.mode = self.mode.trim().to_owned();
                    self.jobs.push(j);
                    self.note.clear();
                    self.push_jobs();
                }
            }
            if !self.note.is_empty() {
                ui.label(&self.note);
            }
        });
        egui::CollapsingHeader::new(format!("Jobs ({})", self.jobs.len()))
            .default_open(true)
            .show(ui, |ui| {
                let mut remove = None;
                let mut toggled = false;
                let mut run = None;
                for (i, j) in self.jobs.iter_mut().enumerate() {
                    ui.horizontal(|ui| {
                        toggled |= ui.checkbox(&mut j.enabled, "").changed();
                        ui.label(format!(
                            "{}: {}, {} min, {}",
                            j.name,
                            j.when.describe(),
                            j.duration_s / 60,
                            if j.action.freq_hz > 0.0 {
                                mhz(j.action.freq_hz)
                            } else {
                                "no retune".into()
                            }
                        ));
                        if ui.small_button("Run now").clicked() {
                            run = Some(j.id.clone());
                        }
                        if ui.small_button("Remove").clicked() {
                            remove = Some(i);
                        }
                    });
                }
                if let Some(i) = remove {
                    self.jobs.remove(i);
                    toggled = true;
                }
                if toggled {
                    self.push_jobs();
                }
                if let Some(id) = run {
                    self.runner().send(SchedCmd::RunNow(id));
                }
            });
        egui::CollapsingHeader::new("Next runs").show(ui, |ui| {
            for p in view.upcoming.iter().take(30) {
                ui.label(format!(
                    "{} {} to {} {}",
                    p.job_id,
                    clock(p.start as f64),
                    clock(p.end as f64),
                    p.note
                ));
            }
        });
        egui::CollapsingHeader::new(format!("History ({})", view.history.len())).show(ui, |ui| {
            if ui.button("Clear").clicked() {
                self.runner().send(SchedCmd::ClearHistory);
            }
            egui::ScrollArea::vertical()
                .id_salt("sched_hist")
                .max_height(180.0)
                .show(ui, |ui| {
                    for r in view.history.iter().rev() {
                        ui.label(format!(
                            "{} {} {} {}",
                            clock(r.planned as f64),
                            r.job_name,
                            r.result.name(),
                            r.error
                        ));
                    }
                });
        });
        egui::CollapsingHeader::new("Messages").show(ui, |ui| {
            for m in self.messages.iter().rev() {
                ui.label(m);
            }
        });
    }
    fn save(&self) -> Option<String> {
        Some(sched::to_json(&self.jobs, &self.settings))
    }
    fn load(&mut self, saved: &str) {
        if let Ok((j, s)) = sched::from_json(saved) {
            self.jobs = j;
            self.settings = s;
            if let Some(r) = &self.runner {
                r.send(SchedCmd::SetJobs(self.jobs.clone()));
                r.send(SchedCmd::SetSettings(self.settings.clone()));
            }
        }
    }
}
