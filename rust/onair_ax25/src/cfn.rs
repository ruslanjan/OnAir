// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! C library functions: `pow` (the C++ reference calls the same one, so results are identical) and `snprintf("%.Nf")` for the digits of numbers in text.
use core::ffi::{c_char, c_int};
mod c {
    use core::ffi::{c_char, c_int};
    // The Microsoft C library has snprintf only as an inline function of its header. This library has it as a
    // symbol (the libc crate links it in the same way): without it a test program of a crate that has no other
    // user of the C library does not link on Windows (LNK2019).
    #[cfg_attr(target_env = "msvc", link(name = "legacy_stdio_definitions"))]
    extern "C" {
        pub fn pow(x: f64, y: f64) -> f64;
        pub fn snprintf(s: *mut c_char, n: usize, fmt: *const c_char, ...) -> c_int;
    }
}
/// `pow(x, y)` of the C library.
pub fn pow(x: f64, y: f64) -> f64 {
    // SAFETY: a pure C library function of two doubles.
    unsafe { c::pow(x, y) }
}
/// Writes `v` as C `%.{prec}f` (prec 0 to 4) into `out` (64 bytes, like the reference's buffer); returns the length (at most 63).
pub fn format_f(prec: u8, v: f64, out: &mut [u8; 64]) -> usize {
    const FMT: [&[u8]; 5] = [b"%.0f\0", b"%.1f\0", b"%.2f\0", b"%.3f\0", b"%.4f\0"];
    let f = FMT[usize::from(prec.min(4))];
    // SAFETY: `out` is 64 writable bytes, `f` is NUL terminated with one double conversion, one double is passed.
    let n: c_int = unsafe { c::snprintf(out.as_mut_ptr() as *mut c_char, out.len(), f.as_ptr() as *const c_char, v) };
    if n < 0 {
        0
    } else {
        (n as usize).min(out.len() - 1)
    }
}
