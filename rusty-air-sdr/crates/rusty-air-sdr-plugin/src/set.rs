// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The plugins of this run: found in the folders, checked, and given to
//! the program (modes, codecs, signatures).

use crate::codec::WasmDecoder;
use crate::manifest::{self, MAX_MANIFEST, Manifest};
use crate::mode::WasmReceiver;
use crate::paths::{PluginDir, system_dirs, user_plugin_dir};
use crate::runtime::{Code, MAX_WASM};
use crate::slots;
use crate::state::State;
use rusty_air_sdr_core::codec::{SpeechCodecs, SpeechDecoder};
use rusty_air_sdr_core::extend::SignatureDef;
use rusty_air_sdr_core::{ModeDef, extend};
use std::path::{Path, PathBuf};
use std::sync::{Arc, RwLock};

/// A plugin that was loaded.
pub struct Plugin {
    pub manifest: Manifest,
    pub dir: PathBuf,
    /// The checked WebAssembly module; None for a plugin with signatures only.
    code: Option<Code>,
}

/// A plugin folder that was not used, and why.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Rejected {
    pub dir: PathBuf,
    pub why: String,
}

/// A plugin folder that the user's state told the program not to load.
#[derive(Debug, Clone, PartialEq)]
pub struct Skipped {
    pub dir: PathBuf,
    /// The manifest; the WebAssembly file was not read.
    pub manifest: Manifest,
    pub why: &'static str,
}

/// All plugins of this run.
#[derive(Default)]
pub struct PluginSet {
    pub dirs: Vec<PluginDir>,
    pub plugins: Vec<Plugin>,
    pub rejected: Vec<Rejected>,
    /// The plugins that are disabled, or all plugins in safe mode.
    pub skipped: Vec<Skipped>,
    /// The state that was used for the load.
    pub state: State,
    /// Notes for the user (for example a mode that the mode list refused).
    pub notes: Vec<String>,
}

fn read_limited(path: &Path, max: u64) -> Result<Vec<u8>, String> {
    let name = path
        .file_name()
        .unwrap_or_default()
        .to_string_lossy()
        .into_owned();
    let meta = std::fs::metadata(path).map_err(|e| format!("{name}: {e}"))?;
    if meta.len() > max {
        return Err(format!("{name} is larger than {max} bytes"));
    }
    std::fs::read(path).map_err(|e| format!("{name}: {e}"))
}

impl Plugin {
    /// Loads the plugin in the folder `dir`.
    pub fn load(dir: &Path) -> Result<Plugin, String> {
        let text = read_limited(&dir.join("plugin.toml"), MAX_MANIFEST)?;
        let text = String::from_utf8(text).map_err(|_| "plugin.toml is not UTF-8 text")?;
        let manifest = manifest::parse(&text)?;
        let code = if manifest.wasm.is_empty() {
            None
        } else {
            let wasm = read_limited(&dir.join(&manifest.wasm), MAX_WASM)?;
            let code = Code::new(&manifest.id, &wasm, manifest.memory_mb)?;
            for (what, name) in [
                (!manifest.modes.is_empty(), "rusty_air_sdr_mode_open"),
                (!manifest.modes.is_empty(), "rusty_air_sdr_mode_process"),
                (!manifest.codecs.is_empty(), "rusty_air_sdr_codec_open"),
                (!manifest.codecs.is_empty(), "rusty_air_sdr_codec_decode"),
            ] {
                if what && !code.exports(name) {
                    return Err(format!(
                        "the WebAssembly file does not export the function {name}"
                    ));
                }
            }
            Some(code)
        };
        Ok(Plugin {
            manifest,
            dir: dir.to_path_buf(),
            code,
        })
    }

    /// A new receiver of mode number `index` of the manifest.
    pub fn receiver(&self, index: usize) -> Option<WasmReceiver> {
        let entry = self.manifest.modes.get(index)?;
        Some(WasmReceiver::new(self.code.clone()?, entry.clone(), index))
    }

    /// A new decoder of codec number `index` of the manifest.
    pub fn decoder(&self, index: usize) -> Result<WasmDecoder, String> {
        let c = self.manifest.codecs.get(index).ok_or("no such codec")?;
        let code = self.code.as_ref().ok_or("the plugin has no code")?;
        WasmDecoder::open(code, index, &c.id, c.sample_rate)
    }
}

impl PluginSet {
    /// Loads each plugin folder of `dirs`. A plugin id that was found in an earlier folder wins.
    pub fn load(dirs: Vec<PluginDir>) -> PluginSet {
        PluginSet::load_with(dirs, State::default())
    }

    /// Loads each plugin folder of `dirs`, but not the plugins that `state`
    /// disables (in safe mode: no plugin). Those are in `skipped`.
    pub fn load_with(dirs: Vec<PluginDir>, state: State) -> PluginSet {
        let mut set = PluginSet {
            dirs,
            state,
            ..PluginSet::default()
        };
        for d in set.dirs.clone() {
            for dir in crate::manage::plugin_folders(&d.path).into_iter().take(256) {
                if !set.skip(&dir) {
                    set.add(&dir);
                }
            }
        }
        set
    }

    /// True when the state says that this folder is not loaded.
    fn skip(&mut self, dir: &Path) -> bool {
        if !self.state.safe_mode && self.state.disabled.is_empty() {
            return false;
        }
        // A manifest that cannot be read goes to `add`, which gives the reason.
        let Some(manifest) = read_limited(&dir.join("plugin.toml"), MAX_MANIFEST)
            .ok()
            .and_then(|b| String::from_utf8(b).ok())
            .and_then(|t| manifest::parse(&t).ok())
        else {
            return false;
        };
        let why = if self.state.safe_mode {
            "safe mode"
        } else if self.state.is_disabled(&manifest.id) {
            "disabled"
        } else {
            return false;
        };
        self.skipped.push(Skipped {
            dir: dir.to_path_buf(),
            manifest,
            why,
        });
        true
    }

    fn add(&mut self, dir: &Path) {
        let reject = |why: String| Rejected {
            dir: dir.to_path_buf(),
            why,
        };
        let p = match Plugin::load(dir) {
            Ok(p) => p,
            Err(why) => return self.rejected.push(reject(why)),
        };
        if let Some(first) = self.plugins.iter().find(|x| x.manifest.id == p.manifest.id) {
            let why = format!(
                "the plugin id \"{}\" was found before in {}",
                p.manifest.id,
                first.dir.display()
            );
            return self.rejected.push(reject(why));
        }
        let taken = |id: &str| {
            self.plugins
                .iter()
                .any(|x| x.manifest.modes.iter().any(|m| m.id == id))
        };
        if let Some(m) = p.manifest.modes.iter().find(|m| taken(&m.id)) {
            let why = format!("another plugin has the mode id \"{}\"", m.id);
            return self.rejected.push(reject(why));
        }
        self.plugins.push(p);
    }

    /// The entries of the mode list for all plugin modes. Call it one time: each call uses new slots.
    pub fn mode_defs(&mut self) -> Vec<ModeDef> {
        let mut defs = Vec::new();
        for p in &self.plugins {
            let Some(code) = &p.code else { continue };
            for (i, m) in p.manifest.modes.iter().enumerate() {
                match slots::mode_def(code, m, i) {
                    Some(d) => defs.push(d),
                    None => self.notes.push(format!(
                        "mode \"{}\" of plugin {} is not used: the program has room for {} plugin modes",
                        m.id,
                        p.manifest.id,
                        slots::SLOTS
                    )),
                }
            }
        }
        defs
    }

    /// The signatures of all plugins.
    pub fn signatures(&self) -> Vec<SignatureDef> {
        self.plugins
            .iter()
            .flat_map(|p| p.manifest.signatures.iter().cloned())
            .collect()
    }

    /// The plugin and the number of the codec with this id (the first plugin that has it).
    fn codec(&self, id: &str) -> Option<(&Plugin, usize)> {
        self.plugins.iter().find_map(|p| {
            p.manifest
                .codecs
                .iter()
                .position(|c| c.id == id)
                .map(|i| (p, i))
        })
    }

    /// The ids of all plugin codecs.
    pub fn codec_ids(&self) -> Vec<&str> {
        self.plugins
            .iter()
            .flat_map(|p| p.manifest.codecs.iter().map(|c| c.id.as_str()))
            .collect()
    }
}

impl SpeechCodecs for PluginSet {
    fn decoder(&self, id: &str) -> Option<Box<dyn SpeechDecoder>> {
        let (p, i) = self.codec(id)?;
        match p.decoder(i) {
            Ok(d) => Some(Box::new(d)),
            Err(e) => {
                log::warn!("plugin codec {id}: {e}");
                None
            }
        }
    }

    fn available(&self, id: &str) -> bool {
        self.codec(id).is_some()
    }
}

/// Loads the plugins of this machine and gives their modes, signatures and codecs to the
/// program. Call it one time at the start, before the mode list is used.
pub fn install_system() -> Arc<PluginSet> {
    let state = user_plugin_dir().map(|d| State::load(&d)).unwrap_or_default();
    let mut set = PluginSet::load_with(system_dirs(), state);
    let defs = set.mode_defs();
    if !defs.is_empty() && !extend::add_modes(defs) {
        set.notes
            .push("the plugin modes were not added: the mode list was built before".into());
    }
    let rows = set.signatures();
    if !rows.is_empty() && !extend::add_signatures(rows) {
        set.notes
            .push("the plugin signatures were not added: the table was built before".into());
    }
    for r in &set.rejected {
        log::warn!("plugin {} not used: {}", r.dir.display(), r.why);
    }
    let set = Arc::new(set);
    rusty_air_sdr_core::codec::install_extra(set.clone());
    *INSTALLED.write().unwrap_or_else(|e| e.into_inner()) = Some(set.clone());
    set
}

static INSTALLED: RwLock<Option<Arc<PluginSet>>> = RwLock::new(None);

/// The plugins that [`install_system`] loaded, for a status screen; None before it was called.
pub fn installed() -> Option<Arc<PluginSet>> {
    INSTALLED.read().unwrap_or_else(|e| e.into_inner()).clone()
}

/// Text for `--list-plugins`: the folders, the plugins and the folders that were refused.
pub fn report(set: &PluginSet) -> String {
    let mut s = String::from("Plugin folders (first wins):\n");
    for d in &set.dirs {
        let there = if d.path.is_dir() { "" } else { " - not there" };
        s.push_str(&format!("  {} ({}){there}\n", d.path.display(), d.source));
    }
    s.push_str(if set.plugins.is_empty() {
        "Plugins: none\n"
    } else {
        "Plugins:\n"
    });
    for p in &set.plugins {
        let m = &p.manifest;
        let runtime = p.code.as_ref().map_or("no code", |c| c.runtime().name());
        s.push_str(&format!(
            "  {} {} - {} ({}; {runtime})\n",
            m.id,
            m.version,
            m.name,
            p.dir.display()
        ));
        let list = |what: &str, ids: Vec<&str>| {
            if ids.is_empty() {
                String::new()
            } else {
                format!("    {what}: {}\n", ids.join(", "))
            }
        };
        s.push_str(&list(
            "modes",
            m.modes.iter().map(|x| x.id.as_str()).collect(),
        ));
        s.push_str(&list(
            "codecs",
            m.codecs.iter().map(|x| x.id.as_str()).collect(),
        ));
        s.push_str(&list(
            "signatures",
            m.signatures.iter().map(|x| x.name.as_str()).collect(),
        ));
    }
    for k in &set.skipped {
        s.push_str(&format!("  not loaded ({}): {} ({})\n", k.why, k.manifest.id, k.dir.display()));
    }
    for r in &set.rejected {
        s.push_str(&format!("  not used: {}: {}\n", r.dir.display(), r.why));
    }
    for n in &set.notes {
        s.push_str(&format!("  note: {n}\n"));
    }
    s
}
