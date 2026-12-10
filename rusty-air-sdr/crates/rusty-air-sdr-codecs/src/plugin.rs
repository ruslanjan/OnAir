// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Opens one plug-in file and calls it. This is the only `unsafe` code of
//! the crate. It is necessary: a plug-in is a shared library written in C
//! (the C++ OnAir loads the same files), and to load a library and call its
//! functions Rust must trust the library. The interface is the C ABI of
//! `core/include/dect2/codec/speech_codec.h`:
//!
//! ```c
//! void* rusty_air_sdr_speech_open(void);
//! void  rusty_air_sdr_speech_close(void* state);
//! int   rusty_air_sdr_speech_sample_rate(void);
//! int   rusty_air_sdr_speech_decode(void* state, const uint8_t* coded, size_t nbytes,
//!                           int16_t* pcm, size_t max_samples);
//! int   rusty_air_sdr_speech_abi(void);   /* optional, must return 1 */
//! ```
//!
//! A plug-in built for OnAir SDR has the same functions with the names
//! `onair_speech_*`; they are used when the new names are not there.
//!
//! What this module does to keep the calls sound:
//! * the function types are exactly those of the header;
//! * the library stays loaded while a decoder of it exists (an `Arc`);
//! * a state pointer is used only by its own decoder, closed once, and
//!   never leaves the thread that opened it (a decoder is not `Send`; the
//!   helper calls the plug-in from one thread only);
//! * the PCM buffer is larger than the size that the plug-in is told, and a
//!   sample count larger than the buffer is not believed.
//!
//! What it cannot do: stop a plug-in that crashes, aborts or never
//! returns. So this module is used only in the codec helper process
//! (`host`): a fault there ends the helper, not RustyAirSDR (`guard`).
//! A codec can also be written as a plugin (`docs/PLUGINS.md`): it runs in
//! the WebAssembly sandbox of `rusty-air-sdr-plugin`. `rusty_air_sdr_core::codec` asks the
//! plugin codecs when no file of this crate has the id.

use libloading::Library;
use rusty_air_sdr_core::codec::SPEECH_ABI;
use std::ffi::c_void;
use std::path::Path;
use std::sync::Arc;

type OpenFn = unsafe extern "C" fn() -> *mut c_void;
type CloseFn = unsafe extern "C" fn(*mut c_void);
type RateFn = unsafe extern "C" fn() -> i32;
type DecodeFn = unsafe extern "C" fn(*mut c_void, *const u8, usize, *mut i16, usize) -> i32;
type AbiFn = unsafe extern "C" fn() -> i32;

/// The most samples one frame may give (a bit over one second at 16 kHz).
pub(crate) const MAX_SAMPLES: usize = 16_000;

/// Why a plug-in file was not used.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OpenError {
    /// The plug-in says another interface version.
    WrongAbi(i32),
    /// The file did not load, a function is missing, or open failed.
    Load(String),
}

impl std::fmt::Display for OpenError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            OpenError::WrongAbi(v) => write!(
                f,
                "it was built for codec interface version {v}, this OnAir uses version {SPEECH_ABI}: build it again (docs/CODECS.md)"
            ),
            OpenError::Load(s) => f.write_str(s),
        }
    }
}

/// A loaded plug-in. Cheap to share; each [`Plugin::open`] gives a new
/// decoder.
pub struct Plugin {
    open: OpenFn,
    close: CloseFn,
    decode: DecodeFn,
    rate: u32,
    // Last field: the functions above point into it, so it is dropped last.
    _lib: Library,
}

pub(crate) fn load_library(path: &Path) -> Result<Library, String> {
    #[cfg(windows)]
    let r = {
        use libloading::os::windows::{LOAD_WITH_ALTERED_SEARCH_PATH, Library as WinLib};
        // An absolute path and the altered search path: Windows then finds the DLLs that the plug-in needs
        // (libgcc_s_seh-1.dll, libwinpthread-1.dll) in the plug-in's own folder, as in the C++ app.
        let abs = std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf());
        // SAFETY: loading runs the library's start-up code. The user put this file in a codecs folder as a codec plug-in.
        unsafe { WinLib::load_with_flags(&abs, LOAD_WITH_ALTERED_SEARCH_PATH) }.map(Library::from)
    };
    #[cfg(unix)]
    let r = {
        use libloading::os::unix::{Library as UnixLib, RTLD_LOCAL, RTLD_NOW};
        // SAFETY: as above; RTLD_NOW finds a missing symbol now and not in the middle of a call.
        unsafe { UnixLib::open(Some(path), RTLD_NOW | RTLD_LOCAL) }.map(Library::from)
    };
    #[cfg(not(any(windows, unix)))]
    // SAFETY: as above.
    let r = unsafe { Library::new(path) };
    r.map_err(|e| {
        let t = e.to_string();
        let hint = if t.contains("(os error 126)") {
            " (a DLL the plug-in needs is missing: put it in the same folder)"
        } else if t.contains("(os error 193)") {
            " (wrong bit width: use a 64-bit plug-in)"
        } else if t.contains("incompatible architecture") || t.contains("wrong ELF class") {
            " (the plug-in was built for another processor)"
        } else {
            ""
        };
        format!("the file would not load: {t}{hint}")
    })
}

/// The function `rusty_air_sdr_speech_<name>` of the plug-in, else
/// `onair_speech_<name>` (a plug-in built for OnAir SDR).
///
/// # Safety
/// As [`Library::get`]: `T` must be the type of the function.
unsafe fn sym<T: Copy>(lib: &Library, name: &str) -> Option<T> {
    ["rusty_air_sdr_speech_", "onair_speech_"].iter().find_map(|prefix| {
        let n = format!("{prefix}{name}\0");
        // SAFETY: see the function text.
        unsafe { lib.get::<T>(n.as_bytes()) }.map(|s| *s).ok()
    })
}

impl Plugin {
    /// Loads the plug-in file, checks its functions and its interface
    /// version, and asks its sample rate.
    pub fn load(path: &Path) -> Result<Arc<Plugin>, OpenError> {
        let lib = load_library(path).map_err(OpenError::Load)?;
        // SAFETY: the types are those of speech_codec.h. A copy of each function pointer is kept only while `lib` is loaded
        // (it is a field of the same Plugin, dropped last).
        let (open, close, rate, decode, abi) = unsafe {
            (
                sym::<OpenFn>(&lib, "open"),
                sym::<CloseFn>(&lib, "close"),
                sym::<RateFn>(&lib, "sample_rate"),
                sym::<DecodeFn>(&lib, "decode"),
                sym::<AbiFn>(&lib, "abi"),
            )
        };
        let (Some(open), Some(close), Some(rate), Some(decode)) = (open, close, rate, decode)
        else {
            let mut miss = String::new();
            for (ok, n) in [
                (open.is_some(), "rusty_air_sdr_speech_open"),
                (close.is_some(), "rusty_air_sdr_speech_close"),
                (rate.is_some(), "rusty_air_sdr_speech_sample_rate"),
                (decode.is_some(), "rusty_air_sdr_speech_decode"),
            ] {
                if !ok {
                    miss.push(' ');
                    miss.push_str(n);
                }
            }
            return Err(OpenError::Load(format!(
                "it does not export the codec functions (missing:{miss})"
            )));
        };
        // the handshake is optional: plug-ins built before it existed do not export it
        if let Some(abi) = abi {
            // SAFETY: a C function without arguments that returns an int.
            let v = unsafe { abi() };
            if v != SPEECH_ABI {
                return Err(OpenError::WrongAbi(v));
            }
        }
        // SAFETY: a C function without arguments that returns an int.
        let r = unsafe { rate() };
        // a rate that no speech codec has is not believed (as the C++ app)
        let rate = if (4000..=96_000).contains(&r) {
            r as u32
        } else {
            8000
        };
        let p = Arc::new(Plugin {
            open,
            close,
            decode,
            rate,
            _lib: lib,
        });
        // a decoder must start once, else the file is no use
        if Plugin::open(&p).is_none() {
            return Err(OpenError::Load("its decoder would not start".into()));
        }
        Ok(p)
    }

    /// The PCM rate of the plug-in, Hz.
    pub fn sample_rate(&self) -> u32 {
        self.rate
    }

    /// A new decoder (a new state of the plug-in), or None when the
    /// plug-in gives no state.
    pub fn open(this: &Arc<Plugin>) -> Option<PluginDecoder> {
        // SAFETY: rusty_air_sdr_speech_open takes nothing and gives a state or null.
        let state = unsafe { (this.open)() };
        (!state.is_null()).then(|| PluginDecoder {
            plugin: Arc::clone(this),
            state,
            pcm: vec![0; MAX_SAMPLES + 4096],
        })
    }
}

/// One decoder state of a plug-in; closed when dropped.
pub struct PluginDecoder {
    plugin: Arc<Plugin>,
    state: *mut c_void,
    pcm: Vec<i16>,
}

impl PluginDecoder {
    /// One coded frame in, its PCM samples out (none when the plug-in
    /// refuses the frame).
    pub fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
        if coded.is_empty() {
            return Vec::new();
        }
        // SAFETY: the state is live (closed only in drop), `coded` is valid for its length and the PCM buffer has room
        // for more than the MAX_SAMPLES that the plug-in is told.
        let n = unsafe {
            (self.plugin.decode)(
                self.state,
                coded.as_ptr(),
                coded.len(),
                self.pcm.as_mut_ptr(),
                MAX_SAMPLES,
            )
        };
        if n <= 0 {
            return Vec::new();
        }
        self.pcm[..(n as usize).min(MAX_SAMPLES)].to_vec()
    }
}

impl Drop for PluginDecoder {
    fn drop(&mut self) {
        // SAFETY: the state came from this plug-in's open and is closed once, here.
        unsafe { (self.plugin.close)(self.state) };
    }
}
