// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MP3 files through the LAME library (libmp3lame), as in the C++ app: the
//! library is not part of RustyAirSDR, it is looked for when the first MP3
//! recording starts. When it is missing, [`mp3_available`] is false and the
//! user interface does not offer MP3. This file and the codec plug-in loader
//! hold the only `unsafe` code of the recorders.

use crate::wav::to_i16;
use libloading::Library;
use std::ffi::{c_int, c_void};
use std::fs::File;
use std::io::{BufWriter, Error, Result, Write};
use std::path::Path;
use std::sync::OnceLock;

/// Bit rate of the recordings, kbit/s.
pub const MP3_KBPS: i32 = 128;

type SetFn = unsafe extern "C" fn(*mut c_void, c_int) -> c_int;

struct Api {
    _lib: Library,
    init: unsafe extern "C" fn() -> *mut c_void,
    set_rate: SetFn,
    set_ch: SetFn,
    set_mode: SetFn,
    set_brate: SetFn,
    set_quality: SetFn,
    init_params: unsafe extern "C" fn(*mut c_void) -> c_int,
    encode: unsafe extern "C" fn(*mut c_void, *const i16, *const i16, c_int, *mut u8, c_int) -> c_int,
    encode_inter: unsafe extern "C" fn(*mut c_void, *const i16, c_int, *mut u8, c_int) -> c_int,
    flush: unsafe extern "C" fn(*mut c_void, *mut u8, c_int) -> c_int,
    close: unsafe extern "C" fn(*mut c_void) -> c_int,
}

const NAMES: &[&str] = &[
    "libmp3lame.so.0",
    "libmp3lame.so",
    "libmp3lame.0.dylib",
    "libmp3lame.dylib",
    "/opt/homebrew/lib/libmp3lame.dylib",
    "/usr/local/lib/libmp3lame.dylib",
    "libmp3lame.dll",
    "libmp3lame-0.dll",
    "mp3lame.dll",
];

/// File names looked for in a codecs folder.
const DIR_NAMES: &[&str] =
    &["libmp3lame.dll", "libmp3lame-0.dll", "mp3lame.dll", "libmp3lame.so", "libmp3lame.so.0", "libmp3lame.dylib", "libmp3lame.0.dylib"];

fn load() -> Option<Api> {
    // SAFETY: LAME is a plain C library without load-time side effects; the
    // function types below are those of its public header (lame.h).
    let lib = NAMES.iter().find_map(|n| unsafe { Library::new(*n) }.ok());
    // The codecs folders, the same as for the codec plug-ins (user folder,
    // RUSTYAIRSDR_CODEC_DIR, the folder of OnAir SDR, next to the program),
    // as the C++ app looks in its codecs folder. On Android the app imports
    // the library there, and the system has no LAME of its own.
    let lib = lib.or_else(|| {
        let sub = rusty_air_sdr_codecs::paths::os_subfolder();
        rusty_air_sdr_codecs::system_dirs(None).iter().flat_map(|d| [d.path.clone(), d.path.join(sub)]).find_map(|d| {
            // SAFETY: as above.
            DIR_NAMES.iter().find_map(|n| unsafe { Library::new(d.join(n)) }.ok())
        })
    })?;
    macro_rules! sym {
        ($name:literal) => {
            // SAFETY: the type of each field is the C prototype of the name.
            *unsafe { lib.get(concat!($name, "\0").as_bytes()) }.ok()?
        };
    }
    Some(Api {
        init: sym!("lame_init"),
        set_rate: sym!("lame_set_in_samplerate"),
        set_ch: sym!("lame_set_num_channels"),
        set_mode: sym!("lame_set_mode"),
        set_brate: sym!("lame_set_brate"),
        set_quality: sym!("lame_set_quality"),
        init_params: sym!("lame_init_params"),
        encode: sym!("lame_encode_buffer"),
        encode_inter: sym!("lame_encode_buffer_interleaved"),
        flush: sym!("lame_encode_flush"),
        close: sym!("lame_close"),
        _lib: lib,
    })
}

fn api() -> Option<&'static Api> {
    static API: OnceLock<Option<Api>> = OnceLock::new();
    API.get_or_init(load).as_ref()
}

/// True when the LAME library is installed.
pub fn mp3_available() -> bool {
    api().is_some()
}

/// Writes one MP3 file. Used on one thread (the recorder's writer).
pub struct Mp3Writer {
    api: &'static Api,
    gf: *mut c_void,
    out: BufWriter<File>,
    channels: u16,
    bytes: u64,
    pcm: Vec<i16>,
    buf: Vec<u8>,
}

// SAFETY: the LAME handle has no thread affinity; the writer owns it and
// `&mut self` keeps the calls one at a time.
unsafe impl Send for Mp3Writer {}

impl Mp3Writer {
    pub fn create(path: &Path, rate: u32, channels: u16) -> Result<Mp3Writer> {
        let api = api().ok_or_else(|| Error::other("MP3 needs the LAME library (libmp3lame), which is not installed"))?;
        let channels = channels.clamp(1, 2);
        let out = BufWriter::new(File::create(path)?);
        // SAFETY: the handle comes from lame_init and is checked for null;
        // the setters take that handle and plain numbers.
        let gf = unsafe { (api.init)() };
        if gf.is_null() {
            return Err(Error::other("LAME did not start"));
        }
        let ok = unsafe {
            (api.set_rate)(gf, rate as c_int);
            (api.set_ch)(gf, c_int::from(channels));
            (api.set_mode)(gf, if channels == 2 { 1 } else { 3 }); // joint stereo or mono
            (api.set_brate)(gf, MP3_KBPS);
            (api.set_quality)(gf, 5);
            (api.init_params)(gf) >= 0
        };
        if !ok {
            // SAFETY: the handle is valid and not used after this.
            unsafe { (api.close)(gf) };
            return Err(Error::other(format!("LAME does not accept {rate} Hz audio")));
        }
        Ok(Mp3Writer { api, gf, out, channels, bytes: 0, pcm: Vec::new(), buf: Vec::new() })
    }

    pub fn channels(&self) -> u16 {
        self.channels
    }

    /// Bytes of MP3 data made so far.
    pub fn bytes(&self) -> u64 {
        self.bytes
    }

    /// Samples in -1..1; interleaved when stereo.
    pub fn write_f32(&mut self, samples: &[f32]) -> Result<()> {
        self.pcm.clear();
        self.pcm.extend(samples.iter().map(|&x| to_i16(x)));
        let frames = self.pcm.len() / usize::from(self.channels);
        if frames == 0 {
            return Ok(());
        }
        self.buf.resize(frames * 5 / 4 + 7200, 0);
        let (n, size) = (frames as c_int, self.buf.len() as c_int);
        // SAFETY: `pcm` holds `frames` frames and `buf` has the size LAME
        // asks for (1.25 x frames + 7200 bytes).
        let r = unsafe {
            if self.channels == 2 {
                (self.api.encode_inter)(self.gf, self.pcm.as_ptr(), n, self.buf.as_mut_ptr(), size)
            } else {
                (self.api.encode)(self.gf, self.pcm.as_ptr(), std::ptr::null(), n, self.buf.as_mut_ptr(), size)
            }
        };
        self.put(r)
    }

    fn put(&mut self, r: c_int) -> Result<()> {
        if r < 0 {
            return Err(Error::other(format!("LAME error {r}")));
        }
        self.out.write_all(&self.buf[..r as usize])?;
        self.bytes += r as u64;
        Ok(())
    }

    /// Writes the last frames and closes the file.
    pub fn finish(mut self) -> Result<u64> {
        self.buf.resize(7200, 0);
        // SAFETY: the buffer has the 7200 bytes that lame_encode_flush needs.
        let r = unsafe { (self.api.flush)(self.gf, self.buf.as_mut_ptr(), 7200) };
        self.put(r)?;
        self.out.flush()?;
        Ok(self.bytes)
    }
}

impl Drop for Mp3Writer {
    fn drop(&mut self) {
        // SAFETY: the handle is valid until here and is not used again.
        unsafe { (self.api.close)(self.gf) };
    }
}
