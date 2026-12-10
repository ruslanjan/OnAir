// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Puts the logo into the Windows program file as its icon (the icon that
//! Explorer and the task bar show). On other systems this does nothing.

fn main() {
    println!("cargo:rerun-if-changed=../../assets/logo.ico");
    #[cfg(windows)]
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        let mut res = winresource::WindowsResource::new();
        res.set_icon("../../assets/logo.ico");
        // a missing resource compiler must not stop the build: the program then has the default icon
        if let Err(e) = res.compile() {
            println!("cargo:warning=the program icon was not added: {e}");
        }
    }
}
