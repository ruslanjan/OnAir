// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Direct use of a user-installed mbelib (`libmbe`) or mbelib-neo
//! (`libmbe-neo`), as the C++ OnAir does it (its `core/src/source/mbe_dyn.h`).
//! With one of these libraries in a codecs folder, the ids `ambe2`, `ambe`,
//! `imbe` and `ysf` work without the `onair-codec-<id>` plug-in files. A
//! plug-in file of an id is used before the library.
//!
//! This module has `unsafe` code for the same reason as `plugin`: the
//! library is C code. What it does to keep the calls sound:
//! * mbelib-neo kept the function names of mbelib 1.3 but changed the
//!   arguments of the frame functions. The library is told apart by the
//!   functions that only mbelib-neo has, and each one is called with its
//!   own arguments;
//! * the layout of `mbe_parms` is not used: each of the three parameter
//!   blocks is 16 kB of zeroed memory (the struct is 1.4 kB in mbelib and
//!   2.9 kB in mbelib-neo), filled by `mbe_initMbeParms`;
//! * each buffer of a call is on the heap and larger than necessary;
//! * the library stays loaded while a decoder of it exists.
//!
//! A library that crashes stops the program; this risk is accepted for a
//! file that the user installed (see `plugin`).

use libloading::Library;
use onair_core::codec::SpeechDecoder;
use std::ffi::{c_char, c_void};
use std::path::Path;
use std::sync::Arc;

/// The codec of an id that mbelib decodes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// AMBE+2 3600x2450: 4 code words of 24 bits.
    Ambe2,
    /// AMBE 3600x2400 (D-STAR): 4 code words of 24 bits.
    Ambe,
    /// IMBE 7200x4400 (P25 phase 1): 8 code words of 23 bits.
    Imbe,
    /// AMBE+2 voice bits without error correction (Yaesu V/D mode 2): 49 bits.
    Ysf,
}

impl Kind {
    /// The kind of a plug-in id (`None`: mbelib does not decode this id).
    pub fn of(id: &str) -> Option<Kind> {
        match id {
            "ambe2" => Some(Kind::Ambe2),
            "ambe" => Some(Kind::Ambe),
            "imbe" => Some(Kind::Imbe),
            "ysf" => Some(Kind::Ysf),
            _ => None,
        }
    }

    fn symbol(self) -> &'static str {
        match self {
            Kind::Ambe2 => "mbe_processAmbe3600x2450Frame",
            Kind::Ambe => "mbe_processAmbe3600x2400Frame",
            Kind::Imbe => "mbe_processImbe7200x4400Frame",
            Kind::Ysf => "mbe_processAmbe2450Data",
        }
    }

    /// (rows, columns) of the code word bits; the Yaesu kind has none.
    fn frame(self) -> (usize, usize) {
        match self {
            Kind::Imbe => (8, 23),
            Kind::Ysf => (0, 0),
            _ => (4, 24),
        }
    }
}

/// The file names of the library on this OS, in the order of the search.
pub fn lib_names() -> &'static [&'static str] {
    if cfg!(windows) {
        &["libmbe-neo.dll", "mbe-neo.dll", "libmbe.dll", "mbe.dll"]
    } else if cfg!(target_os = "macos") {
        &["libmbe-neo.dylib", "libmbe.dylib"]
    } else {
        &["libmbe-neo.so", "libmbe.so", "libmbe-neo.so.2", "libmbe.so.1"]
    }
}

type InitFn = unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void);
/// mbelib 1.3: (out, errs, errs2, err_str, fr, d, cur, prev, prev_enh, uvquality).
type ClassicFrame = unsafe extern "C" fn(*mut c_void, *mut i32, *mut i32, *mut c_char, *mut c_char, *mut c_char, *mut c_void, *mut c_void, *mut c_void, i32);
/// mbelib 1.3: (out, errs, errs2, err_str, d, cur, prev, prev_enh, uvquality).
type ClassicData = unsafe extern "C" fn(*mut c_void, *mut i32, *mut i32, *mut c_char, *mut c_char, *mut c_void, *mut c_void, *mut c_void, i32);
/// mbelib-neo: (out, result, fr, d, cur, prev, prev_enh).
type NeoFrame = unsafe extern "C" fn(*mut c_void, *mut c_void, *const c_char, *mut c_char, *mut c_void, *mut c_void, *mut c_void) -> i32;
/// mbelib-neo: (out, result, d, cur, prev, prev_enh).
type NeoData = unsafe extern "C" fn(*mut c_void, *mut c_void, *const c_char, *mut c_void, *mut c_void, *mut c_void) -> i32;

/// The unvoiced quality that the C++ OnAir gives to mbelib 1.3.
const UV_QUALITY: i32 = 3;
/// The gain of the float output (as the C++ OnAir): the 16-bit functions of
/// the library clip loud speech.
const FLOAT_GAIN: f32 = 4.0;
/// Samples of one frame (20 ms at 8 kHz).
const FRAME_SAMPLES: usize = 160;

/// The frame function of one kind, with the arguments of its library.
#[derive(Clone, Copy)]
enum Call {
    ClassicFrame(ClassicFrame),
    ClassicData(ClassicData),
    NeoFrame(NeoFrame),
    NeoData(NeoData),
}

/// A loaded mbelib or mbelib-neo.
pub struct Mbelib {
    /// The library is mbelib-neo.
    neo: bool,
    init: InitFn,
    // Last field: the functions point into it, so it is dropped last.
    lib: Library,
}

impl Mbelib {
    /// Loads the library file and finds `mbe_initMbeParms`.
    pub fn load(path: &Path) -> Result<Arc<Mbelib>, String> {
        let lib = crate::plugin::load_library(path)?;
        // SAFETY: only the presence of these symbols is used; they are not called.
        let neo = unsafe { lib.get::<*const c_void>(b"mbe_versionString\0").is_ok() || lib.get::<*const c_void>(b"mbe_initProcessResult\0").is_ok() };
        // SAFETY: the type is that of mbelib.h in the two libraries; the pointer is kept only while `lib` is loaded.
        let init = unsafe { lib.get::<InitFn>(b"mbe_initMbeParms\0").map(|s| *s) }.map_err(|_| "it is not mbelib (mbe_initMbeParms is missing)".to_owned())?;
        Ok(Arc::new(Mbelib { neo, init, lib }))
    }

    /// "mbelib-neo" or "mbelib".
    pub fn name(&self) -> &'static str {
        if self.neo { "mbelib-neo" } else { "mbelib" }
    }

    /// The frame function of `kind`: the float one when the library has it.
    /// The bool is true for the float one.
    fn call(&self, kind: Kind) -> Option<(Call, bool)> {
        let get = |name: &str| -> Option<*const c_void> {
            // SAFETY: the address of the symbol is read; the caller gives it the type of its library.
            unsafe { self.lib.get::<*const c_void>(format!("{name}\0").as_bytes()).ok().map(|s| *s) }.filter(|p| !p.is_null())
        };
        let (p, float) = match get(&format!("{}f", kind.symbol())) {
            Some(p) => (p, true),
            None => (get(kind.symbol())?, false),
        };
        // SAFETY: `p` is the address of a function of the loaded library, and the type is the one of mbelib.h for
        // this library (mbelib 1.3 or mbelib-neo) and this function; the float functions have the same arguments
        // with a float output buffer, which is passed as an untyped pointer.
        let call = unsafe {
            match (self.neo, kind == Kind::Ysf) {
                (true, false) => Call::NeoFrame(std::mem::transmute::<*const c_void, NeoFrame>(p)),
                (true, true) => Call::NeoData(std::mem::transmute::<*const c_void, NeoData>(p)),
                (false, false) => Call::ClassicFrame(std::mem::transmute::<*const c_void, ClassicFrame>(p)),
                (false, true) => Call::ClassicData(std::mem::transmute::<*const c_void, ClassicData>(p)),
            }
        };
        Some((call, float))
    }

    /// True when the library can decode `kind`.
    pub fn has(&self, kind: Kind) -> bool {
        self.call(kind).is_some()
    }

    /// A new decoder of `kind`.
    pub fn open(this: &Arc<Mbelib>, kind: Kind) -> Option<MbeDecoder> {
        let (call, float) = this.call(kind)?;
        let mut d = MbeDecoder {
            lib: Arc::clone(this),
            kind,
            call,
            float,
            parms: [vec![0.0; 2048], vec![0.0; 2048], vec![0.0; 2048]],
            out_i: vec![0; FRAME_SAMPLES + 512],
            out_f: vec![0.0; FRAME_SAMPLES + 512],
            result: vec![0; 64],
            err: vec![0; 512],
            fr: vec![0; 8 * 24 + 256],
            data: vec![0; 128 + 256],
        };
        let [cur, prev, enh] = &mut d.parms;
        // SAFETY: three blocks that are larger than mbe_parms and aligned for it (f64); the function fills them.
        unsafe { (this.init)(cur.as_mut_ptr().cast(), prev.as_mut_ptr().cast(), enh.as_mut_ptr().cast()) };
        Some(d)
    }
}

/// One decoder: the state of one voice call.
pub struct MbeDecoder {
    lib: Arc<Mbelib>,
    kind: Kind,
    call: Call,
    float: bool,
    /// The current, the previous and the enhanced parameter block.
    parms: [Vec<f64>; 3],
    out_i: Vec<i16>,
    out_f: Vec<f32>,
    /// `mbe_process_result` of mbelib-neo (5 ints), with room to spare.
    result: Vec<i32>,
    err: Vec<c_char>,
    fr: Vec<c_char>,
    data: Vec<c_char>,
}

/// Puts the first `n` bits of `coded` (MSB first) into `to`, one bit for each element.
fn unpack(coded: &[u8], n: usize, to: &mut [c_char]) {
    for (i, t) in to.iter_mut().take(n).enumerate() {
        *t = ((coded[i / 8] >> (7 - (i % 8))) & 1) as c_char;
    }
}

impl SpeechDecoder for MbeDecoder {
    fn sample_rate(&self) -> u32 {
        8000
    }

    fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
        let (rows, cols) = self.kind.frame();
        let bits = if self.kind == Kind::Ysf { 49 } else { rows * cols };
        // the Yaesu kind takes exactly 7 bytes (as the plug-in of the build helper)
        if coded.len() < bits.div_ceil(8) || (self.kind == Kind::Ysf && coded.len() != 7) {
            return Vec::new();
        }
        self.data.fill(0);
        self.result.fill(0);
        if self.kind == Kind::Ysf {
            unpack(coded, bits, &mut self.data);
        } else {
            unpack(coded, bits, &mut self.fr);
        }
        let out: *mut c_void = if self.float { self.out_f.as_mut_ptr().cast() } else { self.out_i.as_mut_ptr().cast() };
        let [cur, prev, enh] = &mut self.parms;
        let (cur, prev, enh): (*mut c_void, *mut c_void, *mut c_void) = (cur.as_mut_ptr().cast(), prev.as_mut_ptr().cast(), enh.as_mut_ptr().cast());
        let (mut e1, mut e2) = (0i32, 0i32);
        let (result, err, fr, data) = (self.result.as_mut_ptr().cast(), self.err.as_mut_ptr(), self.fr.as_mut_ptr(), self.data.as_mut_ptr());
        // SAFETY: each pointer is to a live buffer of this decoder that is larger than the library needs (see the
        // module text), the parameter blocks were filled by mbe_initMbeParms, and the function type is the one of
        // this library (`Mbelib::call`). `&mut self`: one thread at a time.
        let rc = unsafe {
            match self.call {
                Call::NeoFrame(f) => f(out, result, fr, data, cur, prev, enh),
                Call::NeoData(f) => f(out, result, data, cur, prev, enh),
                Call::ClassicFrame(f) => {
                    f(out, &mut e1, &mut e2, err, fr, data, cur, prev, enh, UV_QUALITY);
                    0
                }
                Call::ClassicData(f) => {
                    f(out, &mut e1, &mut e2, err, data, cur, prev, enh, UV_QUALITY);
                    0
                }
            }
        };
        if rc < 0 {
            return Vec::new();
        }
        if self.float {
            // a NaN gives silence (the cast of a NaN is 0)
            self.out_f[..FRAME_SAMPLES].iter().map(|v| (v * FLOAT_GAIN).clamp(-32767.0, 32767.0) as i16).collect()
        } else {
            self.out_i[..FRAME_SAMPLES].to_vec()
        }
    }
}

// SAFETY: the buffers belong to this decoder only, it is used through &mut self (one thread at a time), and
// mbelib keeps the state of a call in the parameter blocks, not in the thread.
unsafe impl Send for MbeDecoder {}

impl MbeDecoder {
    /// The name of the library of this decoder.
    pub fn library(&self) -> &'static str {
        self.lib.name()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_ids_of_mbelib() {
        assert_eq!(Kind::of("ambe2"), Some(Kind::Ambe2));
        assert_eq!(Kind::of("imbe").map(Kind::frame), Some((8, 23)));
        assert_eq!(Kind::of("tetra"), None);
        assert!(lib_names().iter().all(|n| n.contains("mbe")));
    }

    #[test]
    fn bits_are_unpacked_msb_first() {
        let mut to = [9 as c_char; 12];
        unpack(&[0b1010_0000, 0b1100_0000], 10, &mut to);
        assert_eq!(to, [1, 0, 1, 0, 0, 0, 0, 0, 1, 1, 9, 9]);
    }

    #[test]
    fn a_file_that_is_not_a_library_is_refused() {
        let dir = std::env::temp_dir().join(format!("rustyairsdr-mbelib-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join(lib_names()[0]);
        std::fs::write(&p, b"not a library").unwrap();
        assert!(Mbelib::load(&p).is_err());
        // the registry reports the file with the reason, for the ids of mbelib only
        let c = crate::Codecs::with_dirs(vec![dir.clone()]);
        assert!(matches!(c.state("ambe2").unwrap().status, crate::Status::LoadError(_)));
        assert_eq!(c.state("tetra").unwrap().status, crate::Status::Missing);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
