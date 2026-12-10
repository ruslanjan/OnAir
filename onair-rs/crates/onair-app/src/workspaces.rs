// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Workspaces (File > Save / Load / Delete workspace) and profiles
//! (Settings > Profiles): named copies of all the settings of the app
//! (source, mode, frequency, view, panels that are open). Each one is a
//! JSON file in the `workspaces` folder beside the saved settings, so a
//! file can be copied to another computer.

use crate::settings::Settings;
use std::path::{Path, PathBuf};

/// The folder of the workspace files (None: the system gives no data folder).
pub fn dir() -> Option<PathBuf> {
    eframe::storage_dir("rustyairsdr").map(|d| d.join("workspaces"))
}

/// A name that is safe as a file name: letters, digits, space, "-" and "_".
pub fn clean_name(name: &str) -> String {
    let n: String = name
        .trim()
        .chars()
        .filter(|c| c.is_alphanumeric() || matches!(c, ' ' | '-' | '_'))
        .take(48)
        .collect();
    n.trim().to_owned()
}

fn path(dir: &Path, name: &str) -> PathBuf {
    dir.join(format!("{}.json", clean_name(name)))
}

/// The names of the saved workspaces, in the order of the alphabet.
pub fn list(dir: &Path) -> Vec<String> {
    let Ok(rd) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut v: Vec<String> = rd
        .flatten()
        .filter_map(|e| {
            let p = e.path();
            (p.extension().and_then(|x| x.to_str()) == Some("json"))
                .then(|| p.file_stem()?.to_str().map(str::to_owned))
                .flatten()
        })
        .collect();
    v.sort_by_key(|n| n.to_lowercase());
    v
}

pub fn save(dir: &Path, name: &str, s: &Settings) -> Result<(), String> {
    if clean_name(name).is_empty() {
        return Err("Give the workspace a name (letters and digits).".to_owned());
    }
    std::fs::create_dir_all(dir).map_err(|e| format!("cannot make {}: {e}", dir.display()))?;
    let text = serde_json::to_string_pretty(s).map_err(|e| e.to_string())?;
    let p = path(dir, name);
    onair_store::util::write_atomic(&p, text.as_bytes())
        .map_err(|e| format!("cannot write {}: {e}", p.display()))
}

pub fn load(dir: &Path, name: &str) -> Result<Settings, String> {
    load_file(&path(dir, name))
}

/// Reads a workspace file (also one from another computer).
pub fn load_file(p: &Path) -> Result<Settings, String> {
    let text =
        std::fs::read_to_string(p).map_err(|e| format!("cannot read {}: {e}", p.display()))?;
    serde_json::from_str::<Settings>(&text)
        .map(Settings::sanitized)
        .map_err(|e| format!("{} is not a workspace file: {e}", p.display()))
}

pub fn delete(dir: &Path, name: &str) -> Result<(), String> {
    let p = path(dir, name);
    std::fs::remove_file(&p).map_err(|e| format!("cannot delete {}: {e}", p.display()))
}

/// The controls: the list with Load and Delete, "Save as", and the file
/// import and export. Used by the File menu and by Settings > Profiles.
pub fn ui(ui: &mut egui::Ui, s: &mut Settings) {
    let Some(dir) = dir() else {
        ui.weak("This system gives no folder for the workspace files.");
        return;
    };
    let msg_id = egui::Id::unique("workspace-message");
    let name_id = egui::Id::unique("workspace-name");
    let mut msg: Option<Result<String, String>> = None;
    ui.vertical(|ui| {
        for name in list(&dir) {
            ui.horizontal(|ui| {
                ui.label(&name);
                if ui
                    .small_button("Load")
                    .on_hover_text("Use the settings of this workspace now")
                    .clicked()
                {
                    msg = Some(load(&dir, &name).map(|l| {
                        *s = l;
                        format!("Loaded \"{name}\".")
                    }));
                }
                if ui
                    .small_button("Delete")
                    .on_hover_text("Delete the file of this workspace")
                    .clicked()
                {
                    msg = Some(delete(&dir, &name).map(|()| format!("Deleted \"{name}\".")));
                }
            });
        }
        ui.horizontal(|ui| {
            let mut name = ui
                .data(|d| d.get_temp::<String>(name_id))
                .unwrap_or_default();
            let edit = ui.add(
                egui::TextEdit::singleline(&mut name)
                    .hint_text("name")
                    .desired_width(140.0),
            );
            edit.widget_info(|| {
                egui::WidgetInfo::labeled(egui::Role::TextInput, true, "Workspace name")
            });
            if ui
                .button("Save as")
                .on_hover_text("Save all the settings as they are now, under this name")
                .clicked()
            {
                msg = Some(
                    save(&dir, &name, s).map(|()| format!("Saved \"{}\".", clean_name(&name))),
                );
            }
            ui.data_mut(|d| d.insert_temp(name_id, name));
        });
        ui.horizontal(|ui| {
            if ui.small_button("Import file…").clicked()
                && let Some(p) = rfd::FileDialog::new()
                    .add_filter("Workspace", &["json"])
                    .pick_file()
            {
                msg = Some(load_file(&p).map(|l| {
                    *s = l;
                    "Loaded the file.".to_owned()
                }));
            }
            if ui.small_button("Export file…").clicked()
                && let Some(p) = rfd::FileDialog::new()
                    .add_filter("Workspace", &["json"])
                    .set_file_name("onair-workspace.json")
                    .save_file()
            {
                msg = Some(
                    serde_json::to_string_pretty(s)
                        .map_err(|e| e.to_string())
                        .and_then(|t| {
                            onair_store::util::write_atomic(&p, t.as_bytes())
                                .map_err(|e| e.to_string())
                        })
                        .map(|()| "Saved the file.".to_owned()),
                );
            }
        });
        if let Some(m) = msg {
            ui.data_mut(|d| d.insert_temp(msg_id, m));
        }
        match ui.data(|d| d.get_temp::<Result<String, String>>(msg_id)) {
            Some(Ok(t)) => drop(ui.weak(t)),
            Some(Err(t)) => drop(ui.colored_label(ui.visuals().error_fg_color, t)),
            None => {}
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn save_list_load_delete() {
        let dir = std::env::temp_dir().join(format!("onair-ws-{}", std::process::id()));
        let mut s = Settings::default();
        (s.center, s.zoom, s.show_left) = (433.92e6, 4.0, false);
        assert!(save(&dir, "  ", &s).is_err());
        save(&dir, "Field day/../x", &s).unwrap();
        save(&dir, "airband", &Settings::default()).unwrap();
        // the name cannot leave the folder
        assert_eq!(list(&dir), ["airband", "Field dayx"]);
        let l = load(&dir, "Field dayx").unwrap();
        assert_eq!((l.center, l.zoom, l.show_left), (433.92e6, 4.0, false));
        delete(&dir, "airband").unwrap();
        assert_eq!(list(&dir), ["Field dayx"]);
        assert!(load(&dir, "airband").is_err());
        std::fs::write(dir.join("bad.json"), "{ not json").unwrap();
        assert!(load(&dir, "bad").is_err());
        std::fs::remove_dir_all(&dir).ok();
    }
}
