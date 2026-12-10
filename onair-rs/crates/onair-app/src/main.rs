// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

//! `onair`: the graphical app of the OnAir Rust port (egui / eframe).

mod app;
mod applog;
mod colormap;
mod dock;
#[cfg(windows)]
mod cpu_windows;
mod engine_slot;
mod format;
mod panels;
mod prefs;
mod receivers;
mod settings;
mod shot;
mod tour;
mod widgets;
mod workspaces;

use app::Options;
use receivers::Receivers;
use std::process::ExitCode;

/// Parse the command line. `--screenshot <path.png>`,
/// `--screenshot-frames <n>`, `--tab`, `--device` and `--sweep` are for
/// testing and are not in the help text.
fn parse_args(args: impl IntoIterator<Item = String>) -> Result<Options, String> {
    let mut o = Options {
        screenshot_frames: 30,
        ..Options::default()
    };
    let mut it = args.into_iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--screenshot" => {
                o.screenshot = Some(it.next().ok_or("--screenshot needs a path")?.into())
            }
            "--screenshot-frames" => {
                o.screenshot_frames = it
                    .next()
                    .and_then(|v| v.parse().ok())
                    .ok_or("--screenshot-frames needs a number")?;
            }
            "--start" => o.autostart = true,
            // for screenshots of the pages: --tab scan/sweep
            "--tab" => o.tab = Some(it.next().ok_or("--tab needs a name")?),
            // another radio: --device bandsim:signals=401:-30
            "--device" => o.device = Some(it.next().ok_or("--device needs a driver")?),
            // start the sweep of these bands (MHz) once the receiver runs
            "--sweep" => o.sweep = Some(it.next().ok_or("--sweep needs bands")?),
            // open a part for a screenshot: --show radio, tuner or panel:<panel id>
            "--show" => o.show = Some(it.next().ok_or("--show needs a name")?),
            "-h" | "--help" => {
                return Err("usage: onair [--start]\n  --start  start receiving at once".to_owned());
            }
            other => return Err(format!("unknown argument: {other} (try --help)")),
        }
    }
    Ok(o)
}

fn main() -> ExitCode {
    // started again as the helper of a speech codec plug-in: serve it and exit (onair_codecs::host)
    onair_codecs::host::serve_if_requested();
    applog::init();
    let opts = match parse_args(std::env::args().skip(1)) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::from(2);
        }
    };
    let shot = opts.screenshot.is_some();
    // The plugins (docs/PLUGINS.md): before the first use of the mode list, so that it has their modes.
    // Not for a screenshot, which must look the same on each machine.
    if !shot {
        onair_plugin::install_system();
    }
    let native = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("RustyAirSDR")
            .with_inner_size([1400.0, 840.0])
            .with_min_inner_size([800.0, 500.0]),
        persist_window: !shot,
        ..Default::default()
    };
    let result = eframe::run_native(
        "rustyairsdr",
        native,
        Box::new(move |cc| Ok(Box::new(Receivers::new(cc, opts)))),
    );
    if let Err(e) = result {
        eprintln!("rustyairsdr: {e}");
        return ExitCode::FAILURE;
    }
    if shot::FAILED.load(std::sync::atomic::Ordering::Relaxed) {
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(a: &[&str]) -> Vec<String> {
        a.iter().map(|s| (*s).to_owned()).collect()
    }

    #[test]
    fn cli() {
        let o = parse_args(args(&[])).unwrap();
        assert!(o.screenshot.is_none() && !o.autostart);
        let o = parse_args(args(&[
            "--screenshot",
            "/tmp/a.png",
            "--screenshot-frames",
            "5",
            "--start",
        ]))
        .unwrap();
        assert_eq!(
            o.screenshot.as_deref(),
            Some(std::path::Path::new("/tmp/a.png"))
        );
        assert_eq!(o.screenshot_frames, 5);
        assert!(o.autostart);
        assert!(parse_args(args(&["--screenshot"])).is_err());
        assert!(parse_args(args(&["--bogus"])).is_err());
    }
}
