// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The C math library (floor, fmod, sqrt, trig, exp, pow...). The C++ implementation calls the same functions, so the results are identical; they
//! are linked by every C++ program anyway and by `std` in the test builds.
mod c {
    extern "C" {
        pub fn floor(x: f64) -> f64;
        pub fn fmod(x: f64, y: f64) -> f64;
        pub fn fabs(x: f64) -> f64;
        pub fn sqrt(x: f64) -> f64;
        pub fn hypot(x: f64, y: f64) -> f64;
        pub fn sin(x: f64) -> f64;
        pub fn cos(x: f64) -> f64;
        pub fn tan(x: f64) -> f64;
        pub fn asin(x: f64) -> f64;
        pub fn atan2(y: f64, x: f64) -> f64;
        pub fn exp(x: f64) -> f64;
        pub fn pow(x: f64, y: f64) -> f64;
    }
}
macro_rules! wrap1 {
    ($($n:ident),*) => { $(
        // SAFETY: a pure C library function of one double.
        pub fn $n(x: f64) -> f64 { unsafe { c::$n(x) } }
    )* };
}
macro_rules! wrap2 {
    ($($n:ident),*) => { $(
        // SAFETY: a pure C library function of two doubles.
        pub fn $n(x: f64, y: f64) -> f64 { unsafe { c::$n(x, y) } }
    )* };
}
wrap1!(floor, fabs, sqrt, sin, cos, tan, asin, exp);
wrap2!(fmod, hypot, atan2, pow);
