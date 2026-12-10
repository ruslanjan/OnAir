// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Loads the speech codec plug-ins that the user built: the same files
//! (`onair-codec-<id>.dll / .so / .dylib`) and the same folders as the C++
//! OnAir. OnAir ships no patented codec; see `onair-rs/docs/CODECS.md`.
//!
//! [`Codecs`] searches the folders, keeps the status of each id and gives
//! decoders through the [`onair_core::codec::SpeechCodecs`] trait. The app
//! and the CLI make one at start and install it with
//! [`onair_core::codec::install`]; the voice modes then find it without a
//! dependency on this crate. [`Codecs::rescan`] looks again without a
//! restart.

pub mod mbelib;
pub mod paths;
pub mod plugin;

use onair_core::codec::{SpeechCodecs, SpeechDecoder};
pub use paths::{CodecDir, file_name, system_dirs, user_codec_dir};
use mbelib::{Kind, Mbelib};
use plugin::{OpenError, Plugin};
use std::path::PathBuf;
use std::sync::{Arc, RwLock};

/// One plug-in id that OnAir knows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CodecId {
    pub id: &'static str,
    pub name: &'static str,
    /// The modes that use it.
    pub modes: &'static str,
    /// True when the build helper (tools/codec-builder) makes it.
    pub helper: bool,
}

/// Every plug-in id, in the order of the C++ Help > Voice codecs.
pub const IDS: &[CodecId] = &[
    CodecId {
        id: "tetra",
        name: "TETRA ACELP",
        modes: "TETRA",
        helper: true,
    },
    CodecId {
        id: "ambe2",
        name: "AMBE+2 (3600x2450)",
        modes: "DMR, NXDN, dPMR, P25 phase 2",
        helper: true,
    },
    CodecId {
        id: "ambe",
        name: "AMBE (3600x2400)",
        modes: "D-STAR",
        helper: true,
    },
    CodecId {
        id: "imbe",
        name: "IMBE (7200x4400)",
        modes: "P25 phase 1",
        helper: true,
    },
    CodecId {
        id: "ysf",
        name: "AMBE+2 (Yaesu)",
        modes: "Yaesu System Fusion",
        helper: true,
    },
    CodecId {
        id: "aeroambe",
        name: "AMBE 4800x3600",
        modes: "Inmarsat Aero voice",
        helper: false,
    },
    CodecId {
        id: "iridium",
        name: "AMBE family (Iridium)",
        modes: "Iridium voice",
        helper: false,
    },
    CodecId {
        id: "tetrapol",
        name: "TETRAPOL RP-CELP",
        modes: "TETRAPOL",
        helper: false,
    },
];

/// The command lines of the build helper (run in the OnAir source folder).
/// Each one asks before it downloads the codec source; `-Out <folder>`
/// (Windows) or `--out <folder>` puts the files in another codecs folder.
pub const BUILD_COMMANDS: &[(&str, &str)] = &[
    (
        "Windows",
        r"powershell -ExecutionPolicy Bypass -File onair-rs\tools\codecs\build-codecs.ps1 -Ids all",
    ),
    (
        "macOS",
        "bash tools/codec-builder/build-codecs.sh --ids all",
    ),
    (
        "Linux",
        "bash tools/codec-builder/build-codecs.sh --ids all",
    ),
];

/// The build command for this OS.
pub fn build_command() -> &'static str {
    if cfg!(windows) {
        BUILD_COMMANDS[0].1
    } else {
        BUILD_COMMANDS[2].1
    }
}

/// The legal note (the same in spirit as the C++ app's notice).
pub const NOTICE: &str = "Some voice codecs are covered by patents in some countries. OnAir does not include, \
download or ship them. You build them yourself; whether you install and use them is your choice and your \
responsibility. Follow the law where you live on listening to radio traffic. Encrypted calls are never decoded.";

/// The state of one plug-in id.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Status {
    /// Loaded; decoders work.
    Working,
    /// No file in any folder.
    Missing,
    /// The file says another interface version.
    WrongAbi(i32),
    /// The file is there but did not load.
    LoadError(String),
}

impl Status {
    /// A short word for tables: working, missing, wrong ABI, load error.
    pub fn word(&self) -> &'static str {
        match self {
            Status::Working => "working",
            Status::Missing => "missing",
            Status::WrongAbi(_) => "wrong ABI",
            Status::LoadError(_) => "load error",
        }
    }
}

/// The result of the search for one id.
#[derive(Debug, Clone)]
pub struct CodecState {
    pub id: &'static str,
    pub status: Status,
    /// The file used (or that failed), when one was found.
    pub path: Option<PathBuf>,
    /// The PCM rate of a working plug-in.
    pub sample_rate: Option<u32>,
    /// Every place that was looked at, in order.
    pub searched: Vec<PathBuf>,
    /// Files with the same name in later folders: not used.
    pub shadowed: Vec<PathBuf>,
    /// Files with a nearly correct name (rename them).
    pub near_misses: Vec<PathBuf>,
}

impl CodecState {
    /// One line for the user: the status and why.
    pub fn line(&self) -> String {
        let p = self
            .path
            .as_ref()
            .map(|p| p.display().to_string())
            .unwrap_or_default();
        match &self.status {
            Status::Working => format!(
                "{}: working, {} Hz, {p}",
                self.id,
                self.sample_rate.unwrap_or(0)
            ),
            Status::Missing => {
                let mut s = format!("{}: missing ({} not found)", self.id, file_name(self.id));
                if let Some(n) = self.near_misses.first() {
                    s.push_str(&format!(
                        "; {} has a nearly correct name: rename it to {}",
                        n.display(),
                        file_name(self.id)
                    ));
                }
                s
            }
            Status::WrongAbi(_) | Status::LoadError(_) => {
                let why = match &self.status {
                    Status::WrongAbi(v) => OpenError::WrongAbi(*v).to_string(),
                    Status::LoadError(e) => e.clone(),
                    _ => String::new(),
                };
                format!("{}: {}, {p}: {why}", self.id, self.status.word())
            }
        }
    }
}

struct Entry {
    state: CodecState,
    plugin: Option<Arc<Plugin>>,
    /// No plug-in file of the id: the mbelib of the user decodes it.
    mbe: Option<(Arc<Mbelib>, Kind)>,
}

/// The first mbelib file of the folders (`mbelib::lib_names`), loaded: the
/// path and the library or the reason why it did not load.
fn find_mbelib(dirs: &[CodecDir]) -> Option<(PathBuf, Result<Arc<Mbelib>, String>)> {
    let mut failed = None;
    for d in dirs {
        for sub in [d.path.clone(), d.path.join(paths::os_subfolder())] {
            for name in mbelib::lib_names() {
                let p = sub.join(name);
                if !p.is_file() {
                    continue;
                }
                match Mbelib::load(&p) {
                    Ok(lib) => return Some((p, Ok(lib))),
                    Err(e) => failed = failed.or(Some((p, Err(e)))),
                }
            }
        }
    }
    failed
}

struct Inner {
    extra: Option<PathBuf>,
    /// Fixed folders (tests); None: the folders of this machine.
    fixed: Option<Vec<CodecDir>>,
    dirs: Vec<CodecDir>,
    entries: Vec<Entry>,
}

/// The plug-ins of this run. Share it with an `Arc`; install it with
/// [`onair_core::codec::install`].
pub struct Codecs {
    inner: RwLock<Inner>,
}

impl Codecs {
    /// Searches the folders of this machine (with the extra folder of the
    /// settings) and loads every plug-in it finds.
    pub fn new(extra: Option<PathBuf>) -> Codecs {
        let c = Codecs {
            inner: RwLock::new(Inner {
                extra,
                fixed: None,
                dirs: Vec::new(),
                entries: Vec::new(),
            }),
        };
        c.rescan();
        c
    }

    /// Searches only `dirs` (for tests and tools).
    pub fn with_dirs(dirs: Vec<PathBuf>) -> Codecs {
        let fixed = dirs
            .into_iter()
            .map(|path| CodecDir {
                path,
                source: "extra",
            })
            .collect();
        let c = Codecs {
            inner: RwLock::new(Inner {
                extra: None,
                fixed: Some(fixed),
                dirs: Vec::new(),
                entries: Vec::new(),
            }),
        };
        c.rescan();
        c
    }

    /// Changes the extra folder and searches again.
    pub fn set_extra_dir(&self, extra: Option<PathBuf>) {
        self.write().extra = extra;
        self.rescan();
    }

    /// The extra folder.
    pub fn extra_dir(&self) -> Option<PathBuf> {
        self.read().extra.clone()
    }

    fn read(&self) -> std::sync::RwLockReadGuard<'_, Inner> {
        self.inner.read().unwrap_or_else(|e| e.into_inner())
    }

    fn write(&self) -> std::sync::RwLockWriteGuard<'_, Inner> {
        self.inner.write().unwrap_or_else(|e| e.into_inner())
    }

    /// Searches all folders again and loads the plug-ins (no restart).
    /// Decoders that are open keep their old plug-in until their call ends.
    pub fn rescan(&self) {
        let (extra, fixed) = {
            let g = self.read();
            (g.extra.clone(), g.fixed.clone())
        };
        let dirs = fixed.unwrap_or_else(|| system_dirs(extra.as_deref()));
        let mbe = find_mbelib(&dirs);
        if let Some((p, Ok(lib))) = &mbe {
            log::info!("voice codec library: {} ({})", p.display(), lib.name());
        }
        let entries = IDS.iter().map(|c| scan_one(c.id, &dirs, mbe.as_ref())).collect();
        let mut g = self.write();
        g.dirs = dirs;
        g.entries = entries;
        for e in &g.entries {
            log::info!("voice codec {}", e.state.line());
        }
    }

    /// The folders searched, in order.
    pub fn dirs(&self) -> Vec<CodecDir> {
        self.read().dirs.clone()
    }

    /// The state of every id, in the order of [`IDS`].
    pub fn states(&self) -> Vec<CodecState> {
        self.read()
            .entries
            .iter()
            .map(|e| e.state.clone())
            .collect()
    }

    /// The state of one id.
    pub fn state(&self, id: &str) -> Option<CodecState> {
        self.read()
            .entries
            .iter()
            .find(|e| e.state.id == id)
            .map(|e| e.state.clone())
    }

    /// The folder that "Open codecs folder" opens: the user folder (or the
    /// first folder searched).
    pub fn main_dir(&self) -> Option<PathBuf> {
        let g = self.read();
        g.dirs.first().map(|d| d.path.clone())
    }
}

fn scan_one(id: &'static str, dirs: &[CodecDir], mbelib: Option<&(PathBuf, Result<Arc<Mbelib>, String>)>) -> Entry {
    let mut st = CodecState {
        id,
        status: Status::Missing,
        path: None,
        sample_rate: None,
        searched: Vec::new(),
        shadowed: Vec::new(),
        near_misses: Vec::new(),
    };
    let mut plugin = None;
    for d in dirs {
        for p in paths::candidates(&d.path, id) {
            st.searched.push(p.clone());
            if !p.is_file() {
                continue;
            }
            if st.path.is_some() && st.status == Status::Working {
                st.shadowed.push(p);
                continue;
            }
            // the first file that loads wins; one that fails is reported unless a later one works
            match Plugin::load(&p) {
                Ok(pl) => {
                    st.status = Status::Working;
                    st.sample_rate = Some(pl.sample_rate());
                    st.path = Some(p);
                    plugin = Some(pl);
                }
                Err(e) if st.path.is_none() => {
                    st.status = match e {
                        OpenError::WrongAbi(v) => Status::WrongAbi(v),
                        OpenError::Load(s) => Status::LoadError(s),
                    };
                    st.path = Some(p);
                }
                Err(_) => {}
            }
        }
        if st.status == Status::Missing {
            st.near_misses.extend(paths::near_misses(&d.path, id));
        }
    }
    // no plug-in file of this id: the mbelib of the user, when it has the codec
    let mut mbe = None;
    if let (Status::Missing, Some(kind), Some((path, lib))) = (&st.status, Kind::of(id), mbelib) {
        match lib {
            Ok(lib) if lib.has(kind) && Mbelib::open(lib, kind).is_some() => {
                st.status = Status::Working;
                st.sample_rate = Some(8000);
                st.path = Some(path.clone());
                mbe = Some((Arc::clone(lib), kind));
            }
            Ok(_) => {}
            Err(e) => {
                st.status = Status::LoadError(e.clone());
                st.path = Some(path.clone());
            }
        }
    }
    Entry { state: st, plugin, mbe }
}

impl SpeechCodecs for Codecs {
    fn decoder(&self, id: &str) -> Option<Box<dyn SpeechDecoder>> {
        let (plugin, mbe) = {
            let g = self.read();
            let e = g.entries.iter().find(|e| e.state.id == id)?;
            (e.plugin.clone(), e.mbe.clone())
        };
        if let Some(p) = plugin {
            return Plugin::open(&p).map(|d| Box::new(d) as Box<dyn SpeechDecoder>);
        }
        let (lib, kind) = mbe?;
        Mbelib::open(&lib, kind).map(|d| Box::new(d) as Box<dyn SpeechDecoder>)
    }

    fn available(&self, id: &str) -> bool {
        self.read()
            .entries
            .iter()
            .any(|e| e.state.id == id && (e.plugin.is_some() || e.mbe.is_some()))
    }
}

/// Makes the codecs of this machine and installs them for the voice
/// modes. Returns them for the status panel and rescans.
pub fn install_system(extra: Option<PathBuf>) -> Arc<Codecs> {
    let c = Arc::new(Codecs::new(extra));
    onair_core::codec::install(c.clone());
    c
}

/// Text for `--list-codecs`: the folders and the status of every id.
pub fn report(c: &Codecs) -> String {
    let mut s = String::from("Codec folders (first wins):\n");
    for d in c.dirs() {
        s.push_str(&format!(
            "  {} ({}){}\n",
            d.path.display(),
            d.source,
            if d.path.is_dir() { "" } else { " - not there" }
        ));
    }
    s.push_str("Voice codecs:\n");
    for st in c.states() {
        s.push_str(&format!("  {}\n", st.line()));
        for sh in &st.shadowed {
            s.push_str(&format!("    ignored copy: {}\n", sh.display()));
        }
    }
    s.push_str(&format!(
        "Build the plug-ins yourself, outside OnAir: {}\n",
        build_command()
    ));
    s
}
