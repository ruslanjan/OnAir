// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The plugin manager (port of the manager part of `core/src/plugin` for the Rust plugin model):
//! the installed plugins of a folder, each in its own sub-folder with a `manifest.json`;
//! install from a folder, remove, enable and disable, and safe mode (no plugin starts).
//! The state (safe mode, the disabled plugins) is `state.json` of the folder.
//!
//! The manifest of a Rust plugin:
//! `{"id": "burst-finder", "name": "Burst finder", "version": "1.0", "author": "...",
//! "license": "GPL-3.0-or-later", "description": "...", "homepage": "...",
//! "program": "bin/finder", "args": ["--fast"], "input": "iq"}`.
//! `program` is a path in the plugin's folder, or a program name on PATH.
//! The plugin store of the C++ program is not ported (it uses the OnAir server).

use serde_json::{Value, json};
use std::path::{Path, PathBuf};

/// The largest manifest read.
const MAX_MANIFEST: u64 = 64 << 10;
/// The most bytes and files copied by one install.
const MAX_INSTALL_BYTES: u64 = 256 << 20;
const MAX_INSTALL_FILES: usize = 2000;
/// The deepest folder copied.
const MAX_DEPTH: usize = 8;

/// What a plugin says about itself.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Manifest {
    pub id: String,
    pub name: String,
    pub version: String,
    pub author: String,
    pub license: String,
    pub description: String,
    pub homepage: String,
    pub program: String,
    pub args: Vec<String>,
    /// "iq" or "fm audio".
    pub input: String,
}

/// A plugin id: 1 to 64 characters of `[a-z0-9._-]`, not starting with a dot.
pub fn valid_id(id: &str) -> bool {
    !id.is_empty()
        && id.len() <= 64
        && !id.starts_with('.')
        && id
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b"._-".contains(&b))
}

fn text_of(o: &serde_json::Map<String, Value>, k: &str, max: usize) -> String {
    let s = o.get(k).and_then(Value::as_str).unwrap_or("");
    s.chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .take(max)
        .collect()
}

/// Read a manifest; the error says what is wrong.
pub fn parse_manifest(text: &str) -> Result<Manifest, String> {
    let v: Value = serde_json::from_str(text).map_err(|e| format!("manifest.json: {e}"))?;
    let o = v.as_object().ok_or("manifest.json: not a JSON object")?;
    let id = text_of(o, "id", 65);
    if !valid_id(&id) {
        return Err(format!(
            "manifest.json: bad id \"{id}\" (use a-z, 0-9, '.', '_', '-')"
        ));
    }
    let program = text_of(o, "program", 512);
    if program.trim().is_empty() {
        return Err("manifest.json: no \"program\"".into());
    }
    if program.chars().any(char::is_whitespace) {
        return Err("manifest.json: the program path must not hold spaces".into());
    }
    let p = Path::new(&program);
    if p.is_absolute()
        || p.components()
            .any(|c| matches!(c, std::path::Component::ParentDir))
    {
        return Err("manifest.json: the program must be in the plugin's folder".into());
    }
    let args: Vec<String> = match o.get("args") {
        None => Vec::new(),
        Some(Value::Array(a)) => a
            .iter()
            .take(32)
            .map(|x| {
                x.as_str()
                    .map(str::to_string)
                    .ok_or("manifest.json: \"args\" must be texts")
            })
            .collect::<Result<_, _>>()?,
        Some(_) => return Err("manifest.json: \"args\" must be a list".into()),
    };
    if args
        .iter()
        .any(|a| a.is_empty() || a.chars().any(char::is_whitespace))
    {
        return Err("manifest.json: an argument must not be empty or hold spaces".into());
    }
    let input = match o.get("input").and_then(Value::as_str).unwrap_or("iq") {
        "iq" => "iq",
        "fm audio" | "audio" => "fm audio",
        x => return Err(format!("manifest.json: input \"{x}\": iq or fm audio")),
    };
    let name = text_of(o, "name", 80);
    Ok(Manifest {
        name: if name.trim().is_empty() {
            id.clone()
        } else {
            name
        },
        id,
        version: text_of(o, "version", 32),
        author: text_of(o, "author", 120),
        license: text_of(o, "license", 64),
        description: text_of(o, "description", 2000),
        homepage: text_of(o, "homepage", 300),
        program,
        args,
        input: input.into(),
    })
}

fn read_manifest(dir: &Path) -> Result<Manifest, String> {
    let p = dir.join("manifest.json");
    let len = std::fs::metadata(&p)
        .map_err(|_| "no manifest.json".to_string())?
        .len();
    if len > MAX_MANIFEST {
        return Err("manifest.json is too large".into());
    }
    parse_manifest(&std::fs::read_to_string(&p).map_err(|e| format!("manifest.json: {e}"))?)
}

/// One plugin of the folder.
#[derive(Debug, Clone, PartialEq)]
pub struct Installed {
    /// The sub-folder name (the id, when the manifest is good).
    pub folder: String,
    pub dir: PathBuf,
    /// The manifest, or what is wrong with it.
    pub manifest: Result<Manifest, String>,
    pub enabled: bool,
}

/// The installed plugins and their state.
#[derive(Debug, Clone)]
pub struct Manager {
    dir: PathBuf,
    safe_mode: bool,
    disabled: Vec<String>,
    list: Vec<Installed>,
}

impl Manager {
    /// The plugins of `dir` (made when it is missing, at the first install).
    pub fn open(dir: PathBuf) -> Manager {
        let st: Value = std::fs::read_to_string(dir.join("state.json"))
            .ok()
            .and_then(|t| serde_json::from_str(&t).ok())
            .unwrap_or(Value::Null);
        let disabled = st["disabled"]
            .as_array()
            .map(|a| {
                a.iter()
                    .filter_map(|x| x.as_str().map(str::to_string))
                    .collect()
            })
            .unwrap_or_default();
        let mut m = Manager {
            dir,
            safe_mode: st["safe_mode"].as_bool().unwrap_or(false),
            disabled,
            list: Vec::new(),
        };
        m.scan();
        m
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    pub fn list(&self) -> &[Installed] {
        &self.list
    }

    pub fn safe_mode(&self) -> bool {
        self.safe_mode
    }

    /// Read the folder again.
    pub fn scan(&mut self) {
        let mut v: Vec<Installed> = std::fs::read_dir(&self.dir)
            .map(|rd| {
                rd.flatten()
                    .filter(|e| e.file_type().is_ok_and(|t| t.is_dir()))
                    .take(500)
                    .map(|e| {
                        let folder = e.file_name().to_string_lossy().into_owned();
                        Installed {
                            enabled: !self.disabled.contains(&folder),
                            manifest: read_manifest(&e.path()),
                            dir: e.path(),
                            folder,
                        }
                    })
                    .collect()
            })
            .unwrap_or_default();
        v.sort_by(|a, b| a.folder.cmp(&b.folder));
        self.list = v;
    }

    fn save_state(&self) -> Result<(), String> {
        std::fs::create_dir_all(&self.dir).map_err(|e| e.to_string())?;
        let t = json!({ "safe_mode": self.safe_mode, "disabled": self.disabled }).to_string();
        std::fs::write(self.dir.join("state.json"), t).map_err(|e| e.to_string())
    }

    pub fn set_safe_mode(&mut self, on: bool) -> Result<(), String> {
        self.safe_mode = on;
        self.save_state()
    }

    pub fn set_enabled(&mut self, folder: &str, on: bool) -> Result<(), String> {
        self.disabled.retain(|d| d != folder);
        if !on {
            self.disabled.push(folder.to_string());
        }
        for p in self.list.iter_mut().filter(|p| p.folder == folder) {
            p.enabled = on;
        }
        self.save_state()
    }

    /// Install the plugin whose `manifest.json` is in `src` (its whole folder is copied).
    /// An installed plugin of the same id is replaced. Returns the id.
    pub fn install_from(&mut self, src: &Path) -> Result<String, String> {
        let src = if src.is_file() {
            src.parent().ok_or("no folder")?
        } else {
            src
        };
        let m = read_manifest(src)?;
        let dst = self.dir.join(&m.id);
        if src.canonicalize().ok() == dst.canonicalize().ok() {
            return Err("this plugin is installed from here already".into());
        }
        let tmp = self.dir.join(format!(".installing-{}", m.id));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).map_err(|e| e.to_string())?;
        let mut budget = (MAX_INSTALL_BYTES, MAX_INSTALL_FILES);
        if let Err(e) = copy_tree(src, &tmp, 0, &mut budget) {
            let _ = std::fs::remove_dir_all(&tmp);
            return Err(e);
        }
        let _ = std::fs::remove_dir_all(&dst);
        std::fs::rename(&tmp, &dst).map_err(|e| e.to_string())?;
        self.scan();
        Ok(m.id)
    }

    /// Delete an installed plugin's folder.
    pub fn remove(&mut self, folder: &str) -> Result<(), String> {
        let p = self
            .list
            .iter()
            .find(|p| p.folder == folder)
            .ok_or("no such plugin")?;
        std::fs::remove_dir_all(&p.dir).map_err(|e| e.to_string())?;
        self.disabled.retain(|d| d != folder);
        let _ = self.save_state();
        self.scan();
        Ok(())
    }

    /// The `command` setting of the "plugins" mode for this plugin, and its input.
    /// Refused in safe mode, for a disabled plugin and for a bad manifest.
    pub fn command_for(&self, folder: &str) -> Result<(String, String), String> {
        if self.safe_mode {
            return Err("Safe mode is on: no plugin starts.".into());
        }
        let p = self
            .list
            .iter()
            .find(|p| p.folder == folder)
            .ok_or("no such plugin")?;
        if !p.enabled {
            return Err("This plugin is disabled.".into());
        }
        let m = p.manifest.as_ref().map_err(Clone::clone)?;
        let local = p.dir.join(&m.program);
        let prog = if local.is_file() {
            local.to_string_lossy().into_owned()
        } else if !m.program.contains(['/', '\\']) {
            m.program.clone()
        } else {
            return Err(format!("{} is missing", local.display()));
        };
        if prog.chars().any(char::is_whitespace) {
            return Err(format!(
                "The plugin's path holds a space: {prog}. Move the data folder to a path without spaces."
            ));
        }
        let mut cmd = prog;
        for a in &m.args {
            cmd.push(' ');
            cmd.push_str(a);
        }
        Ok((cmd, m.input.clone()))
    }
}

/// Copy a folder (no links), inside the budget (bytes, files).
fn copy_tree(
    src: &Path,
    dst: &Path,
    depth: usize,
    budget: &mut (u64, usize),
) -> Result<(), String> {
    if depth > MAX_DEPTH {
        return Err("the plugin's folder is too deep".into());
    }
    for e in std::fs::read_dir(src).map_err(|e| e.to_string())?.flatten() {
        let t = e.file_type().map_err(|e| e.to_string())?;
        let to = dst.join(e.file_name());
        if t.is_dir() {
            std::fs::create_dir_all(&to).map_err(|e| e.to_string())?;
            copy_tree(&e.path(), &to, depth + 1, budget)?;
        } else if t.is_file() {
            let len = e.metadata().map_err(|e| e.to_string())?.len();
            if budget.1 == 0 || len > budget.0 {
                return Err("the plugin's folder is too large".into());
            }
            budget.0 -= len;
            budget.1 -= 1;
            std::fs::copy(e.path(), &to).map_err(|e| e.to_string())?;
        }
    }
    Ok(())
}

#[cfg(test)]
#[path = "manager_tests.rs"]
mod tests;
