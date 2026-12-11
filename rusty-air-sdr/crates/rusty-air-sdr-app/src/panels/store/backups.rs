// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `store_backup` and `store_packs`: backup, restore and the data packs.

use super::*;

pub(super) struct BackupPanel {
    sh: Sh,
    ticked: Vec<bool>,
    job: Option<Receiver<Result<String, String>>>,
    restore: Option<(Vec<backup::Entry>, backup::Manifest)>,
    replace: bool,
    status: String,
}

impl BackupPanel {
    pub(super) fn new(sh: Sh) -> Self {
        BackupPanel {
            sh,
            ticked: vec![true; backup::CATALOG.len()],
            job: None,
            restore: None,
            replace: false,
            status: String::new(),
        }
    }
}

impl Panel for BackupPanel {
    fn id(&self) -> &'static str {
        "store_backup"
    }
    fn title(&self) -> &str {
        "Backup and restore"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Data
    }

    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(r) = poll(&mut self.job) {
            self.status = r.unwrap_or_else(|e| e);
        }
    }

    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let root = self.sh.borrow_mut().root();
        ui.label(format!("Data folder: {}", root.display()));
        for (i, item) in backup::CATALOG.iter().enumerate() {
            ui.checkbox(&mut self.ticked[i], item.label);
        }
        let ids: Vec<&'static str> = backup::CATALOG
            .iter()
            .zip(&self.ticked)
            .filter(|(_, t)| **t)
            .map(|(d, _)| d.id)
            .collect();
        ui.horizontal(|ui| {
            if ui.button("Make a backup...").clicked()
                && self.job.is_none()
                && let Some(path) = crate::filedlg::FileDialog::new()
                    .set_file_name(format!(
                        "rusty-air-sdr-{}{}",
                        util::stamp(util::now_ms()),
                        backup::EXT
                    ))
                    .add_filter("RustyAirSDR backup", &["onairbackup"])
                    .save_file()
            {
                let (tx, rx) = channel();
                let root = root.clone();
                let ids = ids.clone();
                crate::panels::spawn_job(move || {
                    let r = backup::create(&root, &ids, env!("CARGO_PKG_VERSION"), util::now_ms())
                        .and_then(|(bytes, m)| {
                            util::write_atomic(&path, &bytes)
                                .map(|_| {
                                    format!("{} files saved in {}", m.files.len(), path.display())
                                })
                                .map_err(|e| e.to_string())
                        });
                    let _ = tx.send(r);
                });
                self.job = Some(rx);
                self.status = "making the backup...".into();
            }
            if ui.button("Open a backup...").clicked()
                && let Some(path) = crate::filedlg::FileDialog::new()
                    .add_filter("RustyAirSDR backup", &["onairbackup", "zip"])
                    .pick_file()
            {
                match std::fs::read(&path)
                    .map_err(|e| e.to_string())
                    .and_then(|b| backup::open(&b, env!("CARGO_PKG_VERSION")))
                {
                    Ok((entries, man, warn)) => {
                        self.status = warn.unwrap_or_else(|| {
                            format!("backup of {} with {} files", man.created, man.files.len())
                        });
                        self.restore = Some((entries, man));
                    }
                    Err(e) => self.status = e,
                }
            }
        });
        let mut done = false;
        if let Some((entries, man)) = &self.restore {
            ui.group(|ui| {
                for (id, files, bytes) in &man.items {
                    ui.label(format!("{id}: {files} files, {bytes} bytes"));
                }
                ui.checkbox(
                    &mut self.replace,
                    "Replace my files (else only add the missing ones)",
                );
                if ui.button("Restore the ticked items").clicked() {
                    let ids: std::collections::BTreeSet<String> =
                        ids.iter().map(|s| s.to_string()).collect();
                    let existing = backup::list_data(&root).into_iter().collect();
                    let mode = if self.replace {
                        backup::Mode::Replace
                    } else {
                        backup::Mode::Merge
                    };
                    let plan = backup::plan_restore(man, &ids, mode, &existing);
                    let rep = backup::extract_to(&root, entries, &plan, false);
                    self.status = format!(
                        "{} files written, {} kept{}. Restart RustyAirSDR to read them.",
                        rep.written,
                        rep.skipped,
                        if rep.errors.is_empty() {
                            String::new()
                        } else {
                            format!("; errors: {}", rep.errors.join("; "))
                        }
                    );
                    done = true;
                }
            });
        }
        if done {
            self.restore = None;
        }
        ui.label(&self.status);
    }
}

// ---------------------------------------------------------------- Data packs

pub(super) struct PacksPanel {
    sh: Sh,
    mgr: Option<packs::PackManager>,
    allow_network: bool,
    status: String,
}

impl PacksPanel {
    pub(super) fn new(sh: Sh) -> Self {
        PacksPanel {
            sh,
            mgr: None,
            allow_network: false,
            status: String::new(),
        }
    }
}

impl Panel for PacksPanel {
    fn id(&self) -> &'static str {
        "store_packs"
    }
    fn title(&self) -> &str {
        "Data packs"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Data
    }

    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let root = self.sh.borrow_mut().root();
        let mgr = self.mgr.get_or_insert_with(|| {
            packs::PackManager::new(&root, &rusty_air_sdr_store::default_cache(&root))
        });
        ui.label(
            "Packs are files for use without the internet. Nothing is fetched until you press Get.",
        );
        if ui
            .checkbox(&mut self.allow_network, "Allow data pack downloads (this build has no HTTPS fetcher yet: only file:// packs work)")
            .changed()
        {
            mgr.set_allow_network(self.allow_network);
        }
        let state = mgr.state();
        if state == packs::State::Fetching {
            let (b, t, f, nf) = mgr.progress();
            ui.label(format!(
                "{}: {f}/{nf} files, {} of {} kB",
                mgr.active(),
                b / 1024,
                t / 1024
            ));
            if ui.button("Cancel").clicked() {
                mgr.cancel();
            }
            ui.ctx().request_repaint_after(Duration::from_millis(250));
        } else if state == packs::State::Failed {
            ui.colored_label(egui::Color32::YELLOW, mgr.error());
        }
        let cat: Vec<packs::Pack> = mgr.catalog().to_vec();
        let mut start = None;
        egui::ScrollArea::vertical()
            .id_salt("store-packs")
            .max_height(320.0)
            .show(ui, |ui| {
                egui::Grid::new("store-packs-grid")
                    .striped(true)
                    .show(ui, |ui| {
                        for p in &cat {
                            ui.label(&p.title).on_hover_text(format!(
                                "{}\nLicence: {}\nCredit: {}",
                                p.source, p.licence, p.attribution
                            ));
                            ui.label(format!("{} kB", p.est_bytes / 1024));
                            match mgr.installed(&p.id) {
                                Some(i) => {
                                    ui.label(format!("installed, {} files", i.files));
                                    if ui.small_button("Check").clicked() {
                                        let v = mgr.verify(&p.id);
                                        self.status = format!(
                                            "{}: {} checked, {} changed, {} missing",
                                            p.id, v.checked, v.bad, v.missing
                                        );
                                    }
                                    if ui.small_button("Delete").clicked() {
                                        mgr.remove(&p.id);
                                    }
                                }
                                None => {
                                    ui.label("");
                                    if ui.small_button("Get").clicked() {
                                        start = Some(p.id.clone());
                                    }
                                    ui.label("");
                                }
                            }
                            ui.end_row();
                        }
                    });
            });
        if let Some(id) = start {
            self.status = match mgr.start(&id) {
                Ok(()) => format!("getting {id}"),
                Err(e) => e,
            };
        }
        if ui
            .button("Add packs from a catalog file (TSV)...")
            .clicked()
            && let Some(path) = crate::filedlg::FileDialog::new()
                .add_filter("Pack catalog", &["tsv", "txt"])
                .pick_file()
        {
            let text = std::fs::read_to_string(&path).unwrap_or_default();
            let (extra, errs) = packs::parse_catalog_tsv(&text);
            let mut c = mgr.catalog().to_vec();
            c.extend(extra);
            mgr.set_catalog(c);
            self.status = if errs.is_empty() {
                "catalog added".into()
            } else {
                errs.join("; ")
            };
        }
        ui.label(&self.status);
    }

    fn save(&self) -> Option<String> {
        Some(self.allow_network.to_string())
    }

    fn load(&mut self, saved: &str) {
        self.allow_network = saved.trim() == "true";
    }
}
