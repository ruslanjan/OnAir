// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tools > Plugins (port of the plugin manager window of the C++ program,
//! `app/panels/plugins_ui.cpp`, for the WebAssembly plugins of
//! `docs/PLUGINS.md`): the plugins of this run, install from a folder,
//! remove, enable and disable, and safe mode. The state is `state.toml` in
//! the user plugin folder (`rusty_air_sdr_plugin::State`). The program loads
//! plugins one time at the start, so a change has an effect at the next
//! start. The plugin store of the C++ program is not ported, because it
//! uses the RustyAirSDR server.

use crate::panels::{Panel, PanelCtx, PanelGroup};
use egui::{Color32, RichText, Ui};
use rusty_air_sdr_plugin::manage::{install_from, is_user_plugin, plugin_folders, remove};
use rusty_air_sdr_plugin::{Manifest, PluginSet, State};
use std::path::{Path, PathBuf};

/// What this run did with a plugin folder.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) enum Status {
    Loaded,
    /// Not loaded: disabled, or safe mode.
    Skipped(&'static str),
    /// Not used, with the reason.
    Rejected(String),
    /// Installed after the start.
    New,
}

/// One line of the list.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Row {
    pub(super) dir: PathBuf,
    /// Empty when the manifest cannot be read.
    pub(super) id: String,
    pub(super) title: String,
    /// Author, licence, description and what the plugin adds.
    pub(super) detail: String,
    pub(super) status: Status,
    /// In the user plugin folder: it can be removed.
    pub(super) removable: bool,
}

fn detail(m: &Manifest) -> String {
    let mut lines = Vec::new();
    let by: Vec<&str> = [m.author.as_str(), m.license.as_str()].into_iter().filter(|s| !s.is_empty()).collect();
    if !by.is_empty() {
        lines.push(by.join(", "));
    }
    if !m.description.is_empty() {
        lines.push(m.description.clone());
    }
    let mut list = |what: &str, ids: Vec<&str>| {
        if !ids.is_empty() {
            lines.push(format!("{what}: {}", ids.join(", ")));
        }
    };
    list("Modes", m.modes.iter().map(|x| x.id.as_str()).collect());
    list("Codecs", m.codecs.iter().map(|x| x.id.as_str()).collect());
    list("Signatures", m.signatures.iter().map(|x| x.name.as_str()).collect());
    lines.join("\n")
}

fn row(dir: &Path, m: Option<&Manifest>, status: Status, user: Option<&Path>) -> Row {
    let folder = dir.file_name().unwrap_or_default().to_string_lossy().into_owned();
    Row {
        dir: dir.to_path_buf(),
        id: m.map_or(String::new(), |m| m.id.clone()),
        title: m.map_or(folder, |m| format!("{} {}", if m.name.is_empty() { &m.id } else { &m.name }, m.version).trim().to_string()),
        detail: m.map_or(String::new(), detail),
        status,
        removable: user.is_some_and(|u| is_user_plugin(dir, u)),
    }
}

/// The list: the plugins of this run that are still on the disk, then the
/// folders that were installed after the start.
pub(super) fn rows(set: Option<&PluginSet>, user: Option<&Path>) -> Vec<Row> {
    let mut v = Vec::new();
    if let Some(set) = set {
        v.extend(set.plugins.iter().map(|p| row(&p.dir, Some(&p.manifest), Status::Loaded, user)));
        v.extend(set.skipped.iter().map(|k| row(&k.dir, Some(&k.manifest), Status::Skipped(k.why), user)));
        v.extend(set.rejected.iter().map(|r| row(&r.dir, None, Status::Rejected(r.why.clone()), user)));
    }
    v.retain(|r| r.dir.join("plugin.toml").is_file());
    for dir in user.map(plugin_folders).unwrap_or_default() {
        if !v.iter().any(|r| r.dir == dir) {
            let m = std::fs::read_to_string(dir.join("plugin.toml")).ok().and_then(|t| rusty_air_sdr_plugin::manifest::parse(&t).ok());
            v.push(row(&dir, m.as_ref(), Status::New, user));
        }
    }
    v
}

pub(crate) struct PluginsPanel {
    /// The user plugin folder; None when the machine has none.
    user: Option<PathBuf>,
    pub(super) state: State,
    pub(super) list: Vec<Row>,
    /// Read the folders again before the next frame.
    stale: bool,
    pub(super) note: String,
    /// The folder that waits for the second click on Remove.
    pub(super) confirm: Option<PathBuf>,
}

impl PluginsPanel {
    pub(crate) fn new() -> Self {
        PluginsPanel::with_dir(rusty_air_sdr_plugin::user_plugin_dir())
    }

    pub(super) fn with_dir(user: Option<PathBuf>) -> Self {
        let state = user.as_deref().map(State::load).unwrap_or_default();
        PluginsPanel { user, state, list: Vec::new(), stale: true, note: String::new(), confirm: None }
    }

    pub(super) fn refresh(&mut self, set: Option<&PluginSet>) {
        self.list = rows(set, self.user.as_deref());
        self.stale = false;
    }

    fn save_state(&mut self) {
        let Some(dir) = &self.user else { return };
        self.note = match self.state.save(dir) {
            Ok(()) => "Saved. The change has an effect at the next start of the program.".into(),
            Err(e) => format!("Could not save the plugin state: {e}"),
        };
    }

    pub(super) fn set_safe_mode(&mut self, on: bool) {
        self.state.safe_mode = on;
        self.save_state();
    }

    pub(super) fn set_enabled(&mut self, id: &str, on: bool) {
        self.state.set_enabled(id, on);
        self.save_state();
    }

    pub(super) fn install(&mut self, src: &Path) {
        let Some(dir) = &self.user else { return };
        self.note = match install_from(src, dir) {
            Ok(id) => format!("Installed the plugin {id}. It loads at the next start of the program."),
            Err(e) => format!("Could not install the plugin: {e}"),
        };
        self.stale = true;
    }

    pub(super) fn remove(&mut self, dir: &Path) {
        let Some(user) = &self.user else { return };
        self.note = match remove(dir, user) {
            Ok(()) => "Removed the plugin. If it is loaded, it stays in use until the program stops.".into(),
            Err(e) => format!("Could not remove the plugin: {e}"),
        };
        self.confirm = None;
        self.stale = true;
    }

    fn row_ui(&mut self, ui: &mut Ui, r: &Row) {
        ui.horizontal_wrapped(|ui| {
            if !r.id.is_empty() {
                let mut on = !self.state.is_disabled(&r.id);
                if crate::widgets::named_checkbox(ui, &mut on, &format!("Load {}", r.id)).on_hover_text("Load this plugin at the start of the program.").changed() {
                    self.set_enabled(&r.id, on);
                }
            }
            ui.label(RichText::new(&r.title).strong());
            if !r.id.is_empty() {
                ui.weak(&r.id);
            }
            let (text, color) = match &r.status {
                Status::Loaded => ("loaded".to_string(), Color32::from_rgb(90, 190, 90)),
                Status::Skipped(why) => (format!("not loaded ({why})"), Color32::from_rgb(230, 170, 40)),
                Status::Rejected(why) => (format!("not used: {why}"), Color32::from_rgb(230, 80, 70)),
                Status::New => ("loads at the next start".to_string(), Color32::from_rgb(230, 170, 40)),
            };
            ui.label(RichText::new(text).color(color));
            if r.removable {
                if self.confirm.as_deref() == Some(&r.dir) {
                    if ui.button("Remove: are you sure?").clicked() {
                        self.remove(&r.dir);
                    }
                    if ui.button("Cancel").clicked() {
                        self.confirm = None;
                    }
                } else if ui.button("Remove").on_hover_text("Delete the folder of this plugin from the user plugin folder.").clicked() {
                    self.confirm = Some(r.dir.clone());
                }
            }
        });
        if !r.detail.is_empty() {
            ui.label(&r.detail);
        }
        ui.weak(r.dir.display().to_string());
        ui.separator();
    }
}

impl Panel for PluginsPanel {
    fn id(&self) -> &'static str {
        "toolbox_plugins"
    }
    fn title(&self) -> &str {
        "Plugins"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        if self.stale {
            self.refresh(rusty_air_sdr_plugin::installed().as_deref());
        }
        ui.label(
            "A plugin adds modes, voice codecs and signals for Identify. It is a folder with a plugin.toml file and a \
             WebAssembly file. Plugins are loaded when the program starts.",
        );
        let Some(user) = self.user.clone() else {
            ui.label("This machine has no user plugin folder.");
            return;
        };
        ui.horizontal_wrapped(|ui| {
            if ui.button("Install from a folder...").clicked()
                && let Some(src) = crate::filedlg::FileDialog::new().pick_folder()
            {
                self.install(&src);
            }
            if ui.button("Open plugins folder").clicked()
                && let Err(e) = crate::widgets::codecs::open_folder(&user)
            {
                self.note = e;
            }
            if ui.button("Refresh").clicked() {
                self.state = State::load(&user);
                self.stale = true;
                crate::notice::show(ui.ctx(), "Read the plugin folder again");
            }
            let mut safe = self.state.safe_mode;
            if ui.checkbox(&mut safe, "Safe mode").on_hover_text("Load no plugin at the start of the program.").changed() {
                self.set_safe_mode(safe);
            }
        });
        if !self.note.is_empty() {
            ui.label(&self.note);
        }
        ui.separator();
        if self.list.is_empty() {
            ui.weak("No plugins are installed.");
        }
        egui::ScrollArea::vertical().id_salt("plugins_list").show(ui, |ui| {
            for r in self.list.clone() {
                self.row_ui(ui, &r);
            }
        });
    }
}
