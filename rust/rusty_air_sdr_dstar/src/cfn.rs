// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! C library number parsers over byte slices (copied to a NUL terminated buffer, like `std::string::c_str()`; text after an embedded NUL is ignored by C).
use core::ffi::{c_char, c_int, c_long, c_ulong};
mod c {
    use core::ffi::{c_char, c_int, c_long, c_ulong};
    extern "C" {
        pub fn atof(s: *const c_char) -> f64;
        pub fn atoi(s: *const c_char) -> c_int;
        pub fn strtoul(s: *const c_char, end: *mut *mut c_char, base: c_int) -> c_ulong;
        pub fn lround(x: f64) -> c_long;
    }
}
/// Copies `s` (longer text is cut at 1023 bytes) into a NUL terminated buffer.
fn z(s: &[u8], buf: &mut [u8; 1024]) {
    let n = s.len().min(buf.len() - 1);
    buf[..n].copy_from_slice(&s[..n]);
    buf[n] = 0;
}
/// `atof(s)`.
pub fn atof(s: &[u8]) -> f64 {
    let mut b = [0u8; 1024];
    z(s, &mut b);
    // SAFETY: `b` is NUL terminated.
    unsafe { c::atof(b.as_ptr() as *const c_char) }
}
/// `atoi(s)`.
pub fn atoi(s: &[u8]) -> i32 {
    let mut b = [0u8; 1024];
    z(s, &mut b);
    // SAFETY: `b` is NUL terminated.
    unsafe { c::atoi(b.as_ptr() as *const c_char) }
}
/// `strtoul(s, nullptr, 16)`.
pub fn strtoul16(s: &[u8]) -> u64 {
    let mut b = [0u8; 1024];
    z(s, &mut b);
    // SAFETY: `b` is NUL terminated; a null end pointer is allowed.
    unsafe { c::strtoul(b.as_ptr() as *const c_char, core::ptr::null_mut(), 16 as c_int) as c_ulong as u64 }
}
/// `lround(x)` (a C `long`, widened).
pub fn lround(x: f64) -> i64 {
    // SAFETY: a pure C library function of one double.
    let r: c_long = unsafe { c::lround(x) };
    r as i64
}
