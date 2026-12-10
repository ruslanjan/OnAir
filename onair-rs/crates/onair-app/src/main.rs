// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

//! `rustyairsdr`: the desktop program of the graphical app (see `lib.rs`).

fn main() -> std::process::ExitCode {
    onair_app::run()
}
