// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Help > Voice codecs (as the C++ app): the status of every speech codec
//! plug-in, the folders searched, the extra folder of the settings, "Open
//! codecs folder", "Rescan" and the command line of the build helper.
//! RustyAirSDR ships no patented codec: the user builds the plug-ins.

use egui::{Context, Grid, Id, RichText, ScrollArea};
use rusty_air_sdr_codecs::{Codecs, IDS, Status};
use std::path::{Path, PathBuf};

/// What the window state keeps between frames.
#[derive(Default)]
pub struct CodecsWindow {
    pub open: bool,
    /// The extra folder field while it is edited.
    dir_text: Option<String>,
    message: Option<String>,
}

/// Opens a folder in the file manager of the OS (makes it first when it is missing).
pub fn open_folder(p: &Path) -> Result<(), String> {
    std::fs::create_dir_all(p).map_err(|e| format!("cannot make {}: {e}", p.display()))?;
    let prog = if cfg!(windows) {
        "explorer"
    } else if cfg!(target_os = "macos") {
        "open"
    } else {
        "xdg-open"
    };
    std::process::Command::new(prog).arg(p).spawn().map(|_| ()).map_err(|e| format!("cannot open {}: {e}", p.display()))
}

/// The status text of one id for the table (also tested).
pub fn status_text(s: &Status) -> String {
    match s {
        Status::Working => "working".into(),
        Status::Missing => "missing".into(),
        Status::WrongAbi(v) => format!("wrong ABI (version {v})"),
        Status::LoadError(_) => "load error".into(),
        Status::Stopped(_) => "stopped (crashed or hung)".into(),
    }
}

impl CodecsWindow {
    /// Shows the window. `extra` is the extra folder of the settings; it
    /// changes when the user sets another one (the codecs are searched again).
    pub fn show(&mut self, ctx: &Context, codecs: &Codecs, extra: &mut String) {
        let mut open = self.open;
        let window = egui::Window::new("Voice codecs").id(Id::unique("voice-codecs-window")).open(&mut open).default_width(720.0);
        super::sheet::sheet(ctx, window)
            .show(ctx, |ui| self.body(ui, codecs, extra));
        self.open = open;
    }

    fn body(&mut self, ui: &mut egui::Ui, codecs: &Codecs, extra: &mut String) {
        // the phone layout: the rows wrap in the width of the sheet, and a list replaces the table
        let phone = super::sheet::area(ui.ctx()).is_some();
        if phone {
            ui.set_max_width(ui.available_width());
        }
        ui.label(
            "The digital voice modes play sound through speech codec plug-ins that you build yourself \
             (rusty-air-sdr-codec-<id>, the same files as the C++ OnAir). OnAir does not include, download or ship them.",
        );
        if cfg!(target_os = "android") {
            ui.label("On this phone: import libmbe-neo.so, libmbe.so or rusty-air-sdr-codec-<id>.so files that were built for Android (arm64-v8a), or a .zip of them. The app checks each file before it installs it.");
            if ui.button("Import .so or .zip…").clicked() {
                // an error is shown as a notice (`picker::start`)
                let _ = crate::picker::start(crate::picker::PickFor::Codecs);
            }
        }
        ui.add_space(4.0);
        let states = codecs.states();
        let status_color = |ui: &egui::Ui, s: &Status| match s {
            Status::Working => egui::Color32::from_rgb(80, 190, 90),
            Status::Missing => ui.visuals().weak_text_color(),
            _ => egui::Color32::from_rgb(230, 120, 60),
        };
        // the phone: one row that wraps for each codec (the sheet scrolls, and a table is too wide for it)
        for st in states.iter().filter(|_| phone) {
            let modes = IDS.iter().find(|c| c.id == st.id).map_or("", |c| c.modes);
            ui.horizontal_wrapped(|ui| {
                ui.monospace(st.id);
                ui.label(RichText::new(status_text(&st.status)).color(status_color(ui, &st.status)));
                ui.weak(modes);
            });
        }
        let table = |ui: &mut egui::Ui| {
            Grid::new("codec-table").striped(true).num_columns(4).show(ui, |ui| {
                ui.strong("Id");
                ui.strong("Modes");
                ui.strong("Status");
                ui.strong("File");
                ui.end_row();
                for st in &states {
                    let modes = IDS.iter().find(|c| c.id == st.id).map_or("", |c| c.modes);
                    ui.monospace(st.id);
                    ui.label(modes);
                    let t = status_text(&st.status);
                    let col = status_color(ui, &st.status);
                    ui.label(RichText::new(t).color(col)).on_hover_text(st.line());
                    let file = st.path.as_ref().map(|p| p.display().to_string()).unwrap_or_else(|| rusty_air_sdr_codecs::file_name(st.id));
                    ui.label(file).on_hover_text(st.searched.iter().map(|p| p.display().to_string()).collect::<Vec<_>>().join("\n"));
                    ui.end_row();
                }
            });
        };
        if !phone {
            ScrollArea::vertical().max_height(260.0).show(ui, table);
        }
        for st in &states {
            if !matches!(st.status, Status::Working | Status::Missing) {
                ui.colored_label(egui::Color32::from_rgb(230, 120, 60), st.line());
            }
            for n in &st.near_misses {
                ui.label(format!("{}: rename it to {}", n.display(), rusty_air_sdr_codecs::file_name(st.id)));
            }
            for s in &st.shadowed {
                ui.weak(format!("{}: ignored copy of {}", s.display(), st.id));
            }
        }
        ui.separator();
        ui.label(RichText::new("Folders searched (the first that has the file wins)").strong());
        for d in codecs.dirs() {
            row(ui, phone, |ui| {
                ui.monospace(d.path.display().to_string());
                ui.weak(format!("({}{})", d.source, if d.path.is_dir() { "" } else { ", not there" }));
            });
        }
        ui.weak(format!(
            "In each folder RustyAirSDR also looks in the subfolder \"{}\"; the environment variable RUSTYAIRSDR_CODEC_DIR adds a folder. The codecs folder of OnAir SDR is only read.",
            rusty_air_sdr_codecs::paths::os_subfolder()
        ));
        row(ui, phone, |ui| {
            ui.label("Extra folder:");
            let t = self.dir_text.get_or_insert_with(|| extra.clone());
            let width = if phone { (ui.available_width() - 8.0).clamp(80.0, 360.0) } else { 360.0 };
            let r = ui.add(egui::TextEdit::singleline(t).desired_width(width));
            if ui.button("Browse…").clicked()
                && let Some(p) = crate::filedlg::FileDialog::new().pick_folder()
            {
                *t = p.display().to_string();
            }
            let apply = ui.button("Use").clicked() || (r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)));
            if apply {
                let changed = t.trim() != extra.as_str();
                *extra = t.trim().to_owned();
                let d = (!extra.is_empty()).then(|| PathBuf::from(&*extra));
                codecs.set_extra_dir(d);
                self.message = Some(if changed { "Searched again with the new folder." } else { "Searched again." }.into());
            }
        });
        ui.horizontal(|ui| {
            if ui.button("Open codecs folder").clicked() {
                self.message = match codecs.main_dir() {
                    Some(d) => open_folder(&d).err(),
                    None => Some("No codecs folder is known on this computer.".into()),
                };
            }
            if ui.button("Rescan").clicked() {
                codecs.rescan();
                let n = codecs.states().iter().filter(|s| s.status == Status::Working).count();
                self.message =
                    Some(format!("Searched again: {n} codec(s) working. A call that is open keeps its old codec until it ends."));
            }
        });
        if let Some(m) = &self.message {
            ui.label(m);
        }
        ui.separator();
        ui.label(RichText::new("Install helper: build the plug-ins on your computer (outside RustyAirSDR)").strong());
        ui.label(
            "Run this in the RustyAirSDR source folder, with git, cmake and a C compiler (Windows: MSYS2 with gcc, cmake and ninja). \
             The helper shows a notice and asks before it downloads the codec source.",
        );
        for (os, cmd) in rusty_air_sdr_codecs::BUILD_COMMANDS {
            row(ui, phone, |ui| {
                ui.label(format!("{os}:"));
                ui.monospace(*cmd);
                if ui.small_button("Copy").clicked() {
                    ui.ctx().copy_text((*cmd).to_owned());
                }
            });
        }
        ui.label(
            "Read the notice, type yes, then press Rescan. The files go to the first folder above; add -Out <folder> (Windows) \
             or --out <folder> for another one. Do not commit the plug-in files to a repository.",
        );
        ui.add_space(4.0);
        ui.label(RichText::new(rusty_air_sdr_codecs::NOTICE).italics());
        ui.separator();
        super::plugins::section(ui, &mut self.message);
    }
}

/// One row of controls: on a phone the row wraps in the width of the sheet.
fn row(ui: &mut egui::Ui, phone: bool, f: impl FnOnce(&mut egui::Ui)) {
    if phone {
        ui.horizontal_wrapped(f);
    } else {
        ui.horizontal(f);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn words() {
        assert_eq!(status_text(&Status::Working), "working");
        assert_eq!(status_text(&Status::WrongAbi(2)), "wrong ABI (version 2)");
        assert_eq!(status_text(&Status::LoadError("x".into())), "load error");
    }
}
