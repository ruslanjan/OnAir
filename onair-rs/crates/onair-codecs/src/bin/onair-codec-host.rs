// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The codec helper as a program of its own (`onair_codecs::host`). OnAir
//! and the CLI are their own helper; this one is for programs that use the
//! `onair-codecs` crate and do not call `serve_if_requested` (the tests).

fn main() {
    onair_codecs::host::serve_if_requested();
    eprintln!(
        "usage: onair-codec-host {} <plug-in file>\n\
         OnAir starts this program to run one speech codec plug-in in a process of its own.",
        onair_codecs::host::HOST_ARG
    );
    std::process::exit(2);
}
