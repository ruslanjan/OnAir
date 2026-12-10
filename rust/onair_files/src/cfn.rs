// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! C library functions with results the reference (C++) gets from the same calls.
use core::ffi::{c_char, c_int};
mod c {
    use core::ffi::{c_char, c_int};
    // The Microsoft C library has snprintf only as an inline function of its header. This library has it as a
    // symbol (the libc crate links it in the same way): without it a test program of a crate that has no other
    // user of the C library does not link on Windows (LNK2019).
    #[cfg_attr(target_env = "msvc", link(name = "legacy_stdio_definitions"))]
    extern "C" {
        pub fn pow(x: f64, y: f64) -> f64;
        pub fn floor(x: f64) -> f64;
        pub fn snprintf(s: *mut c_char, n: usize, fmt: *const c_char, ...) -> c_int;
    }
}
/// `pow(x, y)`.
pub fn pow(x: f64, y: f64) -> f64 {
    // SAFETY: a pure C library function of two doubles.
    unsafe { c::pow(x, y) }
}
/// `floor(x)`.
pub fn floor(x: f64) -> f64 {
    // SAFETY: a pure C library function of one double.
    unsafe { c::floor(x) }
}
fn fmt(f: &[u8], v: f64, out: &mut [u8; 64]) -> usize {
    // SAFETY: `out` is 64 writable bytes, `f` is NUL terminated with exactly one double conversion, one double is passed.
    let n: c_int = unsafe { c::snprintf(out.as_mut_ptr() as *mut c_char, out.len(), f.as_ptr() as *const c_char, v) };
    if n < 0 {
        0
    } else {
        (n as usize).min(out.len() - 1)
    }
}
/// `%.9g` or `%.10g` of `v` (other precisions print as 10).
pub fn format_g(prec: u8, v: f64, out: &mut [u8; 64]) -> usize {
    fmt(if prec == 9 { b"%.9g\0" } else { b"%.10g\0" }, v, out)
}
/// `%.1f` (precision 1) or `%.0f` of `v`.
pub fn format_f(prec: u8, v: f64, out: &mut [u8; 64]) -> usize {
    fmt(if prec == 0 { b"%.0f\0" } else { b"%.1f\0" }, v, out)
}
