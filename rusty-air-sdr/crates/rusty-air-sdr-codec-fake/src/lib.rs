// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A FAKE speech codec plug-in for the tests of `rusty-air-sdr-codecs` and of the
//! voice modes. It contains no codec. It has the C interface of the real
//! plug-ins (`core/include/dect2/codec/speech_codec.h`):
//! `rusty_air_sdr_speech_open / close / sample_rate / decode / abi`.
//!
//! Each frame gives 160 samples at 8 kHz of a 1 kHz tone. The peak of the
//! tone is 100 times the number of coded bytes in the frame, so a test can
//! see which frame size the mode passed (12 bytes: peak 1200).
//!
//! A frame that starts with `RUSTYAIRSDR-FAKE:` makes the plug-in misbehave, for
//! the tests of the codec helper process: `segv` (a write to address 0),
//! `abort`, `hang` (never returns), `huge` (says it wrote 2^31 - 1 samples)
//! `print` (writes text on the standard output) and `eat` (fills 2 GiB of
//! memory, more than the memory limit of the helper on Linux).
//!
//! `unsafe` is necessary here only because a C function gets raw pointers.

use std::ffi::c_void;

struct State {
    phase: u32,
}

/// A new decoder state.
#[unsafe(no_mangle)]
pub extern "C" fn rusty_air_sdr_speech_open() -> *mut c_void {
    Box::into_raw(Box::new(State { phase: 0 })).cast()
}

/// Frees a state from `rusty_air_sdr_speech_open`.
///
/// # Safety
/// `state` is null or a pointer from `rusty_air_sdr_speech_open`, closed once.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rusty_air_sdr_speech_close(state: *mut c_void) {
    if !state.is_null() {
        // SAFETY: the pointer came from Box::into_raw in rusty_air_sdr_speech_open.
        drop(unsafe { Box::from_raw(state.cast::<State>()) });
    }
}

/// The PCM rate.
#[unsafe(no_mangle)]
pub extern "C" fn rusty_air_sdr_speech_sample_rate() -> i32 {
    8000
}

/// The interface version.
#[unsafe(no_mangle)]
pub extern "C" fn rusty_air_sdr_speech_abi() -> i32 {
    if cfg!(feature = "wrong-abi") { 99 } else { 1 }
}

/// One frame in, 160 samples out; -1 for an empty frame or a small buffer.
///
/// # Safety
/// `state` is from `rusty_air_sdr_speech_open`; `pcm` has room for `max_samples`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rusty_air_sdr_speech_decode(
    state: *mut c_void,
    coded: *const u8,
    nbytes: usize,
    pcm: *mut i16,
    max_samples: usize,
) -> i32 {
    if state.is_null() || coded.is_null() || pcm.is_null() || nbytes == 0 || max_samples < 160 {
        return -1;
    }
    // SAFETY: the caller gives a live state and a buffer of max_samples (>= 160).
    let (s, out) = unsafe {
        (
            &mut *state.cast::<State>(),
            std::slice::from_raw_parts_mut(pcm, 160),
        )
    };
    // SAFETY: the caller gives `nbytes` readable bytes.
    let frame = unsafe { std::slice::from_raw_parts(coded, nbytes) };
    match frame.strip_prefix(b"RUSTYAIRSDR-FAKE:") {
        Some(b"segv") => {
            // SAFETY: none. This is the fault under test: a write to address 0.
            unsafe { std::ptr::null_mut::<u32>().write_volatile(1) };
        }
        Some(b"abort") => std::process::abort(),
        Some(b"hang") => loop {
            std::thread::sleep(std::time::Duration::from_secs(1));
        },
        Some(b"huge") => return i32::MAX,
        Some(b"eat") => {
            let mut all: Vec<Vec<u8>> = Vec::new();
            for _ in 0..64 {
                all.push(vec![1u8; 32 << 20]); // vec! writes each byte: the pages are really used
            }
            std::hint::black_box(&all);
        }
        Some(b"print") => println!("fake codec: a line on the standard output"),
        _ => {}
    }
    let peak = 100.0 * nbytes.min(300) as f32;
    for o in out.iter_mut() {
        let x = (2.0 * std::f32::consts::PI * s.phase as f32 / 8.0).sin();
        *o = (peak * x) as i16;
        s.phase = (s.phase + 1) % 8;
    }
    160
}
