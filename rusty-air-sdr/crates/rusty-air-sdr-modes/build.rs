// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `rusty_air_sdr_ax25` calls the C `snprintf`. Since Visual Studio 2015 the MSVC C
//! runtime has `snprintf` only as an inline header function; the linkable
//! symbol is in `legacy_stdio_definitions.lib`. Link it on windows-msvc.

fn main() {
    let os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    let env = std::env::var("CARGO_CFG_TARGET_ENV").unwrap_or_default();
    if os == "windows" && env == "msvc" {
        println!("cargo:rustc-link-lib=legacy_stdio_definitions");
    }
    println!("cargo:rerun-if-changed=build.rs");
}
