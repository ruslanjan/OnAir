// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

//! `rustyairsdr`: the desktop program of the graphical app (see `lib.rs`).

fn main() -> std::process::ExitCode {
    // started again as the helper of a speech codec plug-in: serve it and exit (rusty_air_sdr_codecs::host)
    rusty_air_sdr_codecs::host::serve_if_requested();
    rusty_air_sdr_app::run()
}
