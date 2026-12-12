// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

//! The graphical app of RustyAirSDR (egui / eframe): the library of
//! the `rustyairsdr` program. The desktop program (`main.rs`) calls [`run`];
//! the Android library (`crates/rusty-air-sdr-android`) calls [`android_main`].

#[cfg(target_os = "android")]
mod android;
#[cfg(any(target_os = "android", test))]
mod android_current;
mod app;
mod applog;
mod colormap;
mod dock;
#[cfg(windows)]
mod cpu_windows;
mod engine_slot;
pub mod codec_import;
mod filedlg;
mod logo;
#[cfg(test)]
mod hw_guard;
#[cfg(test)]
mod test_dirs;
mod notice;
pub mod picker;
mod format;
mod panels;
mod prefs;
mod receivers;
mod settings;
mod settings_load;
mod shot;
mod tour;
mod update_check;
mod weblink;
mod widgets;
mod workspaces;

use app::Options;
use receivers::Receivers;
use std::process::ExitCode;

/// Parse the command line. `--screenshot <path.png>`,
/// `--screenshot-frames <n>`, `--size`, `--zoom`, `--tab`, `--device` and `--sweep` are for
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
            // the size of the window of a screenshot: --size 390x800 (a phone)
            "--size" => {
                let v = it.next().ok_or("--size needs WIDTHxHEIGHT")?;
                o.size = v.split_once('x').and_then(|(w, h)| Some((w.parse().ok()?, h.parse().ok()?))).ok_or("--size needs WIDTHxHEIGHT")?.into();
            }
            // the zoom of the spectrum: --zoom 32
            "--zoom" => o.zoom = Some(it.next().and_then(|v| v.parse().ok()).ok_or("--zoom needs a number")?),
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
                return Err("usage: rustyairsdr [--start]\n  --start  start receiving at once".to_owned());
            }
            other => return Err(format!("unknown argument: {other} (try --help)")),
        }
    }
    Ok(o)
}

/// The options of the window. `persist_window`: keep the place and the
/// size of the window between runs. `size`: the size of a new window.
fn native_options(persist_window: bool, size: Option<(f32, f32)>) -> eframe::NativeOptions {
    let (w, h) = size.unwrap_or((1400.0, 840.0));
    let mut viewport = egui::ViewportBuilder::default()
        .with_title("RustyAirSDR")
        .with_inner_size([w, h])
        // a narrow window uses the phone layout (`app::mobile`)
        .with_min_inner_size([340.0, 480.0]);
    if let Some(icon) = logo::window_icon() {
        viewport = viewport.with_icon(icon);
    }
    eframe::NativeOptions {
        viewport,
        persist_window,
        ..Default::default()
    }
}

/// Runs the window until it closes.
fn run_window(native: eframe::NativeOptions, opts: Options) -> ExitCode {
    let result = eframe::run_native(
        "rustyairsdr",
        native,
        Box::new(move |cc| Ok(Box::new(Receivers::new(cc, opts)))),
    );
    if let Err(e) = result {
        log::error!("rustyairsdr: {e}");
        eprintln!("rustyairsdr: {e}");
        return ExitCode::FAILURE;
    }
    if shot::FAILED.load(std::sync::atomic::Ordering::Relaxed) {
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

/// The desktop program: reads the command line and runs the window.
pub fn run() -> ExitCode {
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
        rusty_air_sdr_plugin::install_system();
    }
    run_window(native_options(!shot, opts.size), opts)
}

#[cfg(target_os = "android")]
pub use android::{AndroidApp, android_main};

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
        assert_eq!(parse_args(args(&["--size", "390x800"])).unwrap().size, Some((390.0, 800.0)));
        assert!(parse_args(args(&["--size", "390"])).is_err());
        assert_eq!(parse_args(args(&["--zoom", "32"])).unwrap().zoom, Some(32.0));
        assert!(parse_args(args(&["--zoom"])).is_err());
        assert!(parse_args(args(&["--screenshot"])).is_err());
        assert!(parse_args(args(&["--bogus"])).is_err());
    }
}
