// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Codecs in the process of the program, for a system that cannot start
//! the codec helper process (`host`, `guard`). This is Android: an app
//! cannot start a program from its data folder, and the app has no program
//! file of its own to start again. There the plug-in files are loaded into
//! the app itself (`plugin`), and a user-installed mbelib is used directly
//! (`mbelib`), as the OnAir SDR app for Android does it.
//!
//! The price: a codec that crashes stops the app. On each other system the
//! helper process is used, and this module does nothing.

use crate::mbelib::{self, Kind, Mbelib};
use crate::paths::{self, CodecDir};
use crate::plugin::{Plugin, PluginDecoder};
use rusty_air_sdr_core::codec::SpeechDecoder;
use std::path::PathBuf;
use std::sync::Arc;

/// True on a system where the codecs run in the process of the program.
pub(crate) fn in_process() -> bool {
    cfg!(target_os = "android")
}

/// A codec that is loaded into the program.
#[derive(Clone)]
pub(crate) enum Direct {
    /// A plug-in file `rusty-air-sdr-codec-<id>`.
    Plugin(Arc<Plugin>),
    /// The mbelib of the user, for one codec of it.
    Mbe(Arc<Mbelib>, Kind),
}

impl Direct {
    /// A new decoder.
    pub(crate) fn open(&self) -> Option<Box<dyn SpeechDecoder>> {
        match self {
            Direct::Plugin(p) => {
                let rate = p.sample_rate();
                Plugin::open(p).map(|d| Box::new(DirectDecoder { d, rate }) as Box<dyn SpeechDecoder>)
            }
            Direct::Mbe(lib, kind) => Mbelib::open(lib, *kind).map(|d| Box::new(d) as Box<dyn SpeechDecoder>),
        }
    }
}

/// A decoder of a plug-in that is loaded into the program.
struct DirectDecoder {
    d: PluginDecoder,
    rate: u32,
}

// SAFETY: the state of the plug-in belongs to this decoder only. It is used through &mut self (one thread at a
// time), and the plug-in interface does not tie a state to the thread that opened it (the C++ app also moves
// decoders between threads).
unsafe impl Send for DirectDecoder {}

impl SpeechDecoder for DirectDecoder {
    fn sample_rate(&self) -> u32 {
        self.rate
    }

    fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
        self.d.decode(coded)
    }
}

/// An mbelib file that was found: its path, and the library or the reason
/// why it did not load.
pub(crate) type FoundMbelib = (PathBuf, Result<Arc<Mbelib>, String>);

/// The first mbelib file of the folders (`mbelib::lib_names`), loaded.
/// `None` when the codecs do not run in the program, or no file is there.
pub(crate) fn find_mbelib(dirs: &[CodecDir]) -> Option<FoundMbelib> {
    if !in_process() {
        return None;
    }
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

/// The mbelib codec of `id`, when the library has it and a decoder starts.
pub(crate) fn mbelib_for(id: &str, found: &FoundMbelib) -> Option<Result<Direct, String>> {
    let kind = Kind::of(id)?;
    match &found.1 {
        Ok(lib) if lib.has(kind) && Mbelib::open(lib, kind).is_some() => Some(Ok(Direct::Mbe(Arc::clone(lib), kind))),
        Ok(_) => None,
        Err(e) => Some(Err(e.clone())),
    }
}
