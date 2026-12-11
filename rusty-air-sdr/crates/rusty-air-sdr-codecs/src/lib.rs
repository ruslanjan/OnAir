// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Loads the speech codec plug-ins that the user built: the same files
//! (`rusty-air-sdr-codec-<id>.dll / .so / .dylib`) and the same folders as the C++
//! RustyAirSDR. RustyAirSDR ships no patented codec; see `rusty-air-sdr/docs/CODECS.md`.
//!
//! [`Codecs`] searches the folders, keeps the status of each id and gives
//! decoders through the [`rusty_air_sdr_core::codec::SpeechCodecs`] trait. The app
//! and the CLI make one at start and install it with
//! [`rusty_air_sdr_core::codec::install`]; the voice modes then find it without a
//! dependency on this crate. [`Codecs::rescan`] looks again without a
//! restart.
//!
//! A plug-in is never loaded into RustyAirSDR itself. Each plug-in file runs in a
//! helper process of its own ([`host`]) and OnAir watches it ([`guard`]):
//! a plug-in that crashes, aborts or hangs stops only that codec. A program
//! that uses this crate calls [`host::serve_if_requested`] first in `main`.

mod direct;
pub mod guard;
pub mod host;
pub mod limits;
pub mod mbelib;
pub mod paths;
pub mod plugin;
mod wire;

use guard::Guard;
use rusty_air_sdr_core::codec::{SpeechCodecs, SpeechDecoder};
pub use paths::{CodecDir, file_name, system_dirs, user_codec_dir};
use plugin::{OpenError, Plugin};
use std::path::PathBuf;
use std::sync::{Arc, RwLock};

/// One plug-in id that RustyAirSDR knows.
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

/// The command lines of the build helper (run in the RustyAirSDR source folder).
/// Each one asks before it downloads the codec source; `-Out <folder>`
/// (Windows) or `--out <folder>` puts the files in another codecs folder.
pub const BUILD_COMMANDS: &[(&str, &str)] = &[
    (
        "Windows",
        r"powershell -ExecutionPolicy Bypass -File rusty-air-sdr\tools\codecs\build-codecs.ps1 -Ids all",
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
pub const NOTICE: &str = "Some voice codecs are covered by patents in some countries. RustyAirSDR does not include, \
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
    /// It loaded and then crashed, hung or misbehaved in a call: stopped
    /// until the next search (the text says why).
    Stopped(String),
}

impl Status {
    /// A short word for tables: working, missing, wrong ABI, load error.
    pub fn word(&self) -> &'static str {
        match self {
            Status::Working => "working",
            Status::Missing => "missing",
            Status::WrongAbi(_) => "wrong ABI",
            Status::LoadError(_) => "load error",
            Status::Stopped(_) => "stopped",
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
            Status::Stopped(why) => format!("{}: stopped, {p}: {why}", self.id),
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
    plugin: Option<Arc<Guard>>,
    /// The codec in the process of the program (Android, see `direct`).
    direct: Option<direct::Direct>,
}

impl Entry {
    /// The state now: a plug-in that was stopped after it loaded says so.
    fn state(&self) -> CodecState {
        let mut st = self.state.clone();
        if let Some(why) = self.plugin.as_ref().and_then(|g| g.stopped()) {
            st.status = Status::Stopped(why);
        }
        st
    }
}

struct Inner {
    extra: Option<PathBuf>,
    /// Fixed folders (tests); None: the folders of this machine.
    fixed: Option<Vec<CodecDir>>,
    dirs: Vec<CodecDir>,
    entries: Vec<Entry>,
}

/// The plug-ins of this run. Share it with an `Arc`; install it with
/// [`rusty_air_sdr_core::codec::install`].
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
        let mbe = direct::find_mbelib(&dirs);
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
        self.read().entries.iter().map(Entry::state).collect()
    }

    /// The state of one id.
    pub fn state(&self, id: &str) -> Option<CodecState> {
        self.read()
            .entries
            .iter()
            .find(|e| e.state.id == id)
            .map(Entry::state)
    }

    /// The folder that "Open codecs folder" opens: the user folder (or the
    /// first folder searched).
    pub fn main_dir(&self) -> Option<PathBuf> {
        let g = self.read();
        g.dirs.first().map(|d| d.path.clone())
    }
}

fn scan_one(id: &'static str, dirs: &[CodecDir], mbelib: Option<&direct::FoundMbelib>) -> Entry {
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
    let mut in_app = None;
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
            // a helper process for the plug-in; on Android the plug-in is loaded into the app (`direct`)
            let loaded = if direct::in_process() {
                Plugin::load(&p).map(|pl| (pl.sample_rate(), None, Some(direct::Direct::Plugin(pl))))
            } else {
                Guard::start(id, &p).map(|g| (g.sample_rate(), Some(g), None))
            };
            match loaded {
                Ok((rate, guard, direct)) => {
                    st.status = Status::Working;
                    st.sample_rate = Some(rate);
                    st.path = Some(p);
                    (plugin, in_app) = (guard, direct);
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
    // no plug-in file of this id: the mbelib of the user, when it has the codec (`direct`)
    if let (Status::Missing, Some(found)) = (&st.status, mbelib) {
        match direct::mbelib_for(id, found) {
            Some(Ok(d)) => {
                (st.status, st.sample_rate, st.path) = (Status::Working, Some(8000), Some(found.0.clone()));
                in_app = Some(d);
            }
            Some(Err(e)) => (st.status, st.path) = (Status::LoadError(e), Some(found.0.clone())),
            None => {}
        }
    }
    Entry { state: st, plugin, direct: in_app }
}

impl SpeechCodecs for Codecs {
    fn decoder(&self, id: &str) -> Option<Box<dyn SpeechDecoder>> {
        let (plugin, direct) = {
            let g = self.read();
            let e = g.entries.iter().find(|e| e.state.id == id)?;
            (e.plugin.clone(), e.direct.clone())
        };
        if let Some(d) = direct {
            return d.open();
        }
        Guard::open(&plugin?).map(|d| Box::new(d) as Box<dyn SpeechDecoder>)
    }

    fn available(&self, id: &str) -> bool {
        self.read()
            .entries
            .iter()
            .any(|e| e.state.id == id && (e.direct.is_some() || e.plugin.as_ref().is_some_and(|g| g.stopped().is_none())))
    }
}

/// Makes the codecs of this machine and installs them for the voice
/// modes. Returns them for the status panel and rescans.
pub fn install_system(extra: Option<PathBuf>) -> Arc<Codecs> {
    let c = Arc::new(Codecs::new(extra));
    rusty_air_sdr_core::codec::install(c.clone());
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
        "Build the plug-ins yourself, outside RustyAirSDR: {}\n",
        build_command()
    ));
    s
}
