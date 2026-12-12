// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `store_bandplans`: the band plans.

use super::*;

pub(super) struct BandPlansPanel {
    sh: Sh,
    reg: Option<Registry>,
    plan: String,
    status: String,
}

impl BandPlansPanel {
    pub(super) fn new(sh: Sh) -> Self {
        BandPlansPanel {
            sh,
            reg: None,
            plan: String::new(),
            status: String::new(),
        }
    }
}

impl Panel for BandPlansPanel {
    fn id(&self) -> &'static str {
        "store_bandplans"
    }
    fn title(&self) -> &str {
        "Band plans"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Data
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        if self.reg.is_none() {
            let dir = self.sh.borrow_mut().root().join("bandplans");
            let r = Registry::with_user_dir(&dir);
            if self.plan.is_empty() {
                let loc = std::env::var("LC_ALL")
                    .or_else(|_| std::env::var("LANG"))
                    .unwrap_or_default();
                self.plan = r.default_for("", &loc).unwrap_or_else(|| "eu".into());
            }
            if !r.log.is_empty() {
                self.status = r.log.join("; ");
            }
            self.reg = Some(r);
        }
        let reg = self.reg.as_ref().expect("loaded above");
        let here = cx.center + cx.offset;
        let mut tune: Option<f64> = None;
        ui.horizontal(|ui| {
            let cur = reg
                .find(&self.plan)
                .map(|p| p.name.clone())
                .unwrap_or_else(|| "(choose)".into());
            egui::ComboBox::from_id_salt("store-bp-plan")
                .selected_text(cur)
                .show_ui(ui, |ui| {
                    for p in reg.plans() {
                        ui.selectable_value(
                            &mut self.plan,
                            p.id.clone(),
                            format!("{} {}", p.name, if p.builtin { "" } else { "(yours)" }),
                        );
                    }
                });
        });
        let Some(plan) = reg.find(&self.plan).cloned() else {
            return;
        };
        if !plan.note.is_empty() {
            ui.label(&plan.note);
        }
        if !plan.verified {
            ui.colored_label(
                egui::Color32::YELLOW,
                "Some channel numbers or limits of this plan are not checked.",
            );
        }
        let at: Vec<String> = plan
            .bands_at(here)
            .iter()
            .map(|b| match b.channel_at(here, None) {
                Some(c) => format!(
                    "{} channel {}",
                    b.name,
                    if c.label.is_empty() {
                        freq_text(c.centre_hz)
                    } else {
                        c.label
                    }
                ),
                None => b.name.clone(),
            })
            .collect();
        ui.label(format!(
            "{}: {}",
            freq_text(here),
            if at.is_empty() {
                "in no band of this plan".into()
            } else {
                at.join(", ")
            }
        ));
        egui::ScrollArea::vertical()
            .id_salt("store-bp-bands")
            .max_height(360.0)
            .show(ui, |ui| {
                for (i, b) in plan.bands.iter().enumerate() {
                    let head = format!(
                        "{}  {} - {}  ({})",
                        b.name,
                        freq_text(b.start_hz),
                        freq_text(b.end_hz),
                        b.service
                    );
                    egui::CollapsingHeader::new(head)
                        .id_salt(("store-bp-band", i))
                        .show(ui, |ui| {
                            if !b.modes.is_empty() {
                                ui.label(format!("Modes: {}", b.modes.join(", ")));
                            }
                            if !b.note.is_empty() {
                                ui.label(&b.note);
                            }
                            let ch = b.list(2000);
                            if ch.is_empty() {
                                if ui.small_button("Tune to the middle").clicked() {
                                    tune = Some((b.start_hz + b.end_hz) / 2.0);
                                }
                            } else {
                                ui.horizontal_wrapped(|ui| {
                                    for c in &ch {
                                        let label = if c.label.is_empty() {
                                            freq_text(c.centre_hz)
                                        } else {
                                            c.label.clone()
                                        };
                                        if ui
                                            .small_button(label)
                                            .on_hover_text(freq_text(c.centre_hz))
                                            .clicked()
                                        {
                                            tune = Some(c.centre_hz);
                                        }
                                    }
                                });
                            }
                        });
                }
            });
        if let Some(hz) = tune {
            cx.tune(Some(hz), Some(0.0));
        }
        ui.horizontal(|ui| {
            if ui.button("Import a plan (CSV / JSON)...").clicked()
                && let Some(path) = crate::filedlg::FileDialog::new()
                    .add_filter("Band plan", &["csv", "json"])
                    .pick_file()
            {
                let text = std::fs::read(&path).map(|b| String::from_utf8_lossy(&b).into_owned());
                let r = self.reg.as_mut().expect("loaded above");
                self.status = match text
                    .map_err(|e| e.to_string())
                    .and_then(|t| r.import_text(&t))
                {
                    Ok((id, replaced)) => {
                        self.plan = id.clone();
                        format!("{} {id}", if replaced { "replaced" } else { "imported" })
                    }
                    Err(e) => e,
                };
            }
            if !plan.builtin && ui.button("Delete this plan").clicked() {
                let r = self.reg.as_mut().expect("loaded above");
                self.status = r
                    .remove(&plan.id)
                    .map(|_| "deleted".to_string())
                    .unwrap_or_else(|e| e);
            }
            if ui.button("Export...").clicked()
                && let Some(path) = crate::filedlg::FileDialog::new()
                    .set_file_name(format!("{}.csv", bandplan::slug(&plan.name)))
                    .add_filter("CSV", &["csv"])
                    .add_filter("JSON", &["json"])
                    .save_file()
            {
                let json = path.extension().is_some_and(|e| e == "json");
                let text = if json {
                    bandplan::to_json(&plan)
                } else {
                    bandplan::to_csv(&plan)
                };
                self.status = super::write_now(&path, text.as_bytes());
            }
        });
        ui.label(&self.status);
    }

    fn save(&self) -> Option<String> {
        Some(self.plan.clone())
    }

    fn load(&mut self, saved: &str) {
        self.plan = saved.chars().take(80).collect();
    }
}
