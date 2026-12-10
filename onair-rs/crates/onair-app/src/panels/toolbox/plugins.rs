// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tools > Plugins (port of the manager of `app/plugin/plugin_app.cpp`):
//! the installed plugins, install from a folder, enable and disable, remove,
//! safe mode, and "Use" (the mode "Plugins" runs the plugin). The manager is
//! `onair_mode_plugins::manager`. The plugin store is not ported (it uses
//! the OnAir server).

use crate::panels::{Panel, PanelCtx, PanelGroup};
use egui::{Color32, RichText, Ui};
use onair_core::ModeId;
use onair_engine::Command;
use onair_mode_plugins::manager::Manager;
use std::path::{Path, PathBuf};

/// The mode that runs a plugin.
pub(super) const PLUGINS_MODE: ModeId = ModeId("plugins");

pub(crate) struct PluginsPanel {
    pub(super) mgr: Manager,
    /// The selected plugin (its folder).
    pub(super) sel: Option<String>,
    pub(super) note: String,
    /// "Remove" was pressed once (it asks again).
    confirm_remove: bool,
}

impl PluginsPanel {
    pub(crate) fn new(data_dir: PathBuf) -> Self {
        PluginsPanel { mgr: Manager::open(data_dir.join("plugins")), sel: None, note: String::new(), confirm_remove: false }
    }

    pub(super) fn install(&mut self, path: &Path) {
        self.note = match self.mgr.install_from(path) {
            Ok(id) => {
                self.sel = Some(id.clone());
                format!("Installed {id}. Install only plugins that you trust: a plugin is a program that runs on this computer.")
            }
            Err(e) => format!("Not installed: {e}"),
        };
    }

    /// Run the plugin in the mode "Plugins".
    pub(super) fn use_plugin(&mut self, folder: &str, cx: &mut PanelCtx<'_>) {
        match self.mgr.command_for(folder) {
            Ok((cmd, input)) => {
                cx.set_mode(PLUGINS_MODE);
                cx.send(Command::SetParam { key: "input".into(), value: input });
                cx.send(Command::SetParam { key: "command".into(), value: cmd });
                self.note = format!("The mode Plugins runs {folder}.");
            }
            Err(e) => self.note = e,
        }
    }

    /// Safe mode on: a plugin that runs in the current mode is stopped.
    pub(super) fn set_safe_mode(&mut self, on: bool, cx: &mut PanelCtx<'_>) {
        if let Err(e) = self.mgr.set_safe_mode(on) {
            self.note = format!("Could not save the state: {e}");
        }
        if on && cx.mode == PLUGINS_MODE {
            cx.send(Command::SetParam { key: "command".into(), value: String::new() });
        }
    }

    fn details(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>, folder: &str) {
        let Some(p) = self.mgr.list().iter().find(|p| p.folder == folder).cloned() else {
            ui.weak("Select a plugin.");
            return;
        };
        match &p.manifest {
            Ok(m) => {
                ui.strong(format!("{} {}", m.name, m.version));
                ui.weak(format!("Author: {}    Licence: {}    Input: {}", m.author, m.license, m.input));
                if !m.homepage.is_empty() {
                    ui.weak(&m.homepage);
                }
                if !m.description.is_empty() {
                    ui.label(&m.description);
                }
                ui.monospace(format!("{} {}", m.program, m.args.join(" ")));
            }
            Err(e) => {
                ui.label(RichText::new(format!("This plugin cannot run: {e}")).color(Color32::from_rgb(230, 80, 70)));
            }
        }
        let mut en = p.enabled;
        if ui.checkbox(&mut en, "Enabled").changed()
            && let Err(e) = self.mgr.set_enabled(folder, en)
        {
            self.note = e;
        }
        ui.horizontal(|ui| {
            let can = p.enabled && p.manifest.is_ok() && !self.mgr.safe_mode();
            if ui.add_enabled(can, egui::Button::new("Use")).on_hover_text("Run it in the mode Plugins").clicked() {
                self.use_plugin(folder, cx);
            }
            let label = if self.confirm_remove { "Remove: press again" } else { "Remove" };
            if ui.button(label).clicked() {
                if self.confirm_remove {
                    if let Err(e) = self.mgr.remove(folder) {
                        self.note = e;
                    }
                    self.sel = None;
                }
                self.confirm_remove = !self.confirm_remove;
            }
        });
        ui.weak(format!("Folder: {}", p.dir.display()));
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
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        if self.mgr.safe_mode() {
            ui.label(RichText::new("Safe mode: no plugin starts.").color(Color32::from_rgb(230, 170, 40)));
        }
        ui.horizontal_wrapped(|ui| {
            if ui.button("Install from file...").on_hover_text("Choose the manifest.json of a plugin: its folder is copied").clicked()
                && let Some(p) = rfd::FileDialog::new().add_filter("Plugin manifest", &["json"]).pick_file()
            {
                self.install(&p);
            }
            if ui.button("Refresh").clicked() {
                self.mgr.scan();
            }
            let mut sm = self.mgr.safe_mode();
            if ui.checkbox(&mut sm, "Safe mode (no plugins)").changed() {
                self.set_safe_mode(sm, cx);
            }
        });
        ui.weak(format!("Plugins folder: {}", self.mgr.dir().display()));
        ui.weak("A plugin is a program that gets the IQ or the FM audio and sends decodes back (JSON lines). Install only plugins that you trust.");
        if !self.note.is_empty() {
            ui.label(&self.note);
        }
        ui.separator();
        if self.mgr.list().is_empty() {
            ui.weak("No plugins installed.");
            return;
        }
        ui.columns(2, |cols| {
            egui::ScrollArea::vertical().id_salt("plug_list").show(&mut cols[0], |ui| {
                for p in self.mgr.list() {
                    let name = p.manifest.as_ref().map_or(p.folder.clone(), |m| format!("{} {}", m.name, m.version));
                    let name = if p.enabled { name } else { format!("{name} (disabled)") };
                    if ui.selectable_label(self.sel.as_deref() == Some(&p.folder), name).clicked() {
                        self.sel = Some(p.folder.clone());
                        self.confirm_remove = false;
                    }
                }
            });
            match self.sel.clone() {
                Some(f) => self.details(&mut cols[1], cx, &f),
                None => {
                    cols[1].weak("Select a plugin.");
                }
            }
        });
    }
}
