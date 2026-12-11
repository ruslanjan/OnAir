// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `rustyairsdr-cli`: decode an IQ recording or a built-in test signal without a UI.
//! Decodes go to stdout (JSON lines with `--json`, text otherwise); a status
//! line goes to stderr at the end.

use clap::Parser;
use rusty_air_sdr_core::{Decode, ImageOut, ModeInfo, SourceKind, TableOut, TextOut};
use rusty_air_sdr_engine::{Command, Engine, EngineConfig};
use rusty_air_sdr_modes::registry;
use std::collections::HashMap;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;
use std::time::{Duration, UNIX_EPOCH};

mod wav;

#[derive(Parser, Debug)]
#[command(
    name = "rustyairsdr-cli",
    version,
    about = "Decode an IQ recording or a test signal without a window",
    after_help = rusty_air_sdr_core::ATTRIBUTION
)]
struct Args {
    /// Receive mode: a mode id (see --list-modes), for example fm, ais, adsb.
    #[arg(long, required_unless_present_any = ["list_modes", "list_rtl", "list_codecs", "list_plugins"])]
    mode: Option<String>,
    /// A setting of the mode's receiver, as key=value (may be repeated).
    #[arg(long = "param", value_name = "KEY=VALUE")]
    params: Vec<String>,
    /// Write each picture the receiver makes as <DIR>/<key>.png (the latest
    /// picture of each key).
    #[arg(long, value_name = "DIR")]
    save_images: Option<PathBuf>,
    /// IQ recording (.cu8, .cs8, .ci16, .cf32).
    #[arg(long, conflicts_with_all = ["test_signal", "rtl_tcp", "rtl_usb", "device"], required_unless_present_any = ["test_signal", "list_modes", "list_rtl", "list_codecs", "list_plugins", "rtl_tcp", "rtl_usb", "device"])]
    file: Option<String>,
    /// rtl_tcp server, as host:port (for example 127.0.0.1:1234). Needs --duration.
    #[arg(long, conflicts_with_all = ["test_signal", "rtl_usb"])]
    rtl_tcp: Option<String>,
    /// RTL-SDR on USB, by number (0 = the first; see --list-rtl), opened
    /// directly without rtl_tcp. Needs --duration.
    #[arg(long, value_name = "INDEX", conflicts_with = "test_signal")]
    rtl_usb: Option<u32>,
    /// Another radio, through rusty-air-sdr-sdr: DRIVER or DRIVER:ARGS (for example
    /// hackrf:serial=925f). Needs --duration.
    #[arg(long, value_name = "DRIVER[:ARGS]", conflicts_with_all = ["test_signal", "rtl_tcp", "rtl_usb"])]
    device: Option<String>,
    /// The station position, as LAT,LON in degrees (receivers that need it).
    #[arg(long, value_name = "LAT,LON", allow_negative_numbers = true)]
    station: Option<String>,
    /// List the RTL-SDR dongles on USB and exit.
    #[arg(long)]
    list_rtl: bool,
    /// Radio gain in dB (rtl_tcp, RTL-SDR on USB); automatic gain when not given.
    #[arg(long)]
    gain: Option<f32>,
    /// Sample rate of the file, in samples per second.
    #[arg(long, requires = "file")]
    rate: Option<f64>,
    /// Centre frequency in Hz: the radio tunes to it (rtl_tcp, RTL-SDR on USB); for a file it is shown only.
    /// Default for a radio: the mode's usual frequency.
    #[arg(long)]
    center: Option<f64>,
    /// Offset of the wanted channel from the centre, in Hz.
    #[arg(long, default_value_t = 0.0, allow_negative_numbers = true)]
    offset: f64,
    /// Play the file again and again (use with --duration).
    #[arg(long = "loop", requires = "file")]
    looped: bool,
    /// Use the built-in test signal of the mode.
    #[arg(long)]
    test_signal: bool,
    /// Stop after this many seconds of signal (needed for a test signal or a looped file).
    #[arg(long)]
    duration: Option<f64>,
    /// Print decodes, running text and tables as JSON lines.
    #[arg(long)]
    json: bool,
    /// List the modes and exit.
    #[arg(long)]
    list_modes: bool,
    /// An extra folder with the voice codec plug-ins (rusty-air-sdr-codec-<id>.dll / .so / .dylib) that you built
    /// (docs/CODECS.md). The usual codecs folders are searched too.
    #[arg(long, value_name = "DIR")]
    codecs: Option<PathBuf>,
    /// List the voice codec plug-ins (status and folders) and exit.
    #[arg(long)]
    list_codecs: bool,
    /// List the plugins (folders, modes, codecs, signatures) and exit (docs/PLUGINS.md).
    #[arg(long)]
    list_plugins: bool,
    /// Write the receiver's sound to this WAV file (16-bit mono).
    #[arg(long, value_name = "FILE")]
    save_audio: Option<PathBuf>,
}

/// How long a radio may fail to deliver anything before the CLI gives up.
const NO_RADIO_TIMEOUT: Duration = Duration::from_secs(5);

fn main() -> ExitCode {
    // started again as the helper of a speech codec plug-in: serve it and exit (rusty_air_sdr_codecs::host)
    rusty_air_sdr_codecs::host::serve_if_requested();
    env_logger::init();
    let args = Args::parse();
    // the user's speech codec plug-ins, for the digital voice modes (none ship with RustyAirSDR)
    let codecs = rusty_air_sdr_codecs::install_system(args.codecs.clone());
    // the plugins (docs/PLUGINS.md): before the first use of the mode list, so that it has their modes
    let plugins = rusty_air_sdr_plugin::install_system();
    if args.list_plugins {
        print!("{}", rusty_air_sdr_plugin::report(&plugins));
        return ExitCode::SUCCESS;
    }
    if args.list_codecs {
        print!("{}", rusty_air_sdr_codecs::report(&codecs));
        return ExitCode::SUCCESS;
    }
    if args.list_modes {
        for d in registry::all() {
            let i = &d.info;
            println!(
                "{:<12} {:<26} {:<20} {:>9} S/s {:>11.3} MHz{}{}",
                i.id,
                i.group,
                i.name,
                i.sample_rate,
                i.default_frequency / 1e6,
                if i.audio { "  audio" } else { "" },
                if d.generator.is_some() {
                    "  test-signal"
                } else {
                    ""
                }
            );
        }
        let missing = registry::missing_groups();
        if !missing.is_empty() {
            eprintln!(
                "rustyairsdr-cli: a small build, {} modes. Mode groups not in this build: {}",
                registry::all().len(),
                missing.join(", ")
            );
        }
        return ExitCode::SUCCESS;
    }
    if args.list_rtl {
        let v = rusty_air_sdr_source::list_rtl_devices();
        if v.is_empty() {
            eprintln!("rustyairsdr-cli: no RTL-SDR found on USB");
        }
        for (i, name) in v {
            println!("{i}  {name}");
        }
        return ExitCode::SUCCESS;
    }
    let Some(key) = args.mode.as_deref() else {
        eprintln!("rustyairsdr-cli: --mode is required");
        return ExitCode::from(2);
    };
    let Some(def) = registry::lookup(key) else {
        eprintln!("rustyairsdr-cli: unknown mode \"{key}\" (see --list-modes)");
        if !registry::missing_groups().is_empty() {
            eprintln!("rustyairsdr-cli: this is a small build; the full build has more modes");
        }
        return ExitCode::from(2);
    };
    let info: &ModeInfo = &def.info;
    let mode = info.id;
    let mut params = Vec::new();
    for p in &args.params {
        let Some((k, v)) = p.split_once('=') else {
            eprintln!("rustyairsdr-cli: --param must be key=value, not \"{p}\"");
            return ExitCode::from(2);
        };
        params.push((k.trim().to_owned(), v.trim().to_owned()));
    }
    if let Some(dir) = &args.save_images
        && let Err(e) = std::fs::create_dir_all(dir)
    {
        eprintln!("rustyairsdr-cli: cannot make {}: {e}", dir.display());
        return ExitCode::from(2);
    }
    if let Some(d) = args.duration
        && !(d.is_finite() && d > 0.0)
    {
        eprintln!("rustyairsdr-cli: --duration must be a positive number of seconds");
        return ExitCode::from(2);
    }
    let station = match args.station.as_deref().map(parse_station) {
        None => None,
        Some(Some(s)) => Some(s),
        Some(None) => {
            eprintln!("rustyairsdr-cli: --station must be LAT,LON in degrees, for example 54.69,25.28");
            return ExitCode::from(2);
        }
    };
    let source = match (&args.file, &args.rtl_tcp, args.rtl_usb) {
        (None, None, None) if args.device.is_some() => {
            let d = args.device.as_deref().unwrap_or_default();
            let (driver, dargs) = d.split_once(':').unwrap_or((d, ""));
            SourceKind::Device {
                driver: driver.trim().to_owned(),
                args: dargs.trim().to_owned(),
            }
        }
        (Some(path), _, _) => SourceKind::File {
            path: path.clone(),
            rate: args.rate,
            center: args.center,
            looped: args.looped,
        },
        (None, Some(hp), _) => {
            let Some((host, port)) = parse_host_port(hp) else {
                eprintln!("rustyairsdr-cli: --rtl-tcp must be host:port, for example 127.0.0.1:1234");
                return ExitCode::from(2);
            };
            SourceKind::RtlTcp { host, port }
        }
        (None, None, Some(index)) => SourceKind::RtlUsb { index },
        (None, None, None) => SourceKind::TestSignal(mode),
    };
    let radio = args.rtl_tcp.is_some() || args.rtl_usb.is_some() || args.device.is_some();
    if args.duration.is_none() && (args.test_signal || args.looped || radio) {
        eprintln!("rustyairsdr-cli: a test signal, a looped file or a radio needs --duration");
        return ExitCode::from(2);
    }

    let cfg = EngineConfig {
        source,
        mode,
        offset: args.offset,
        audio: false,
        unpaced: !radio,
        ..EngineConfig::default()
    };
    let engine = Engine::spawn(cfg, true);
    if let Some(p) = &args.save_audio {
        match wav::WavTap::create(p) {
            Ok(t) => {
                engine.add_tap(Box::new(t));
            }
            Err(e) => {
                eprintln!("rustyairsdr-cli: cannot write {}: {e}", p.display());
                return ExitCode::from(2);
            }
        }
    }
    if let Some(st) = station {
        engine.send(Command::SetStation(st));
    }
    for (key, value) in params {
        engine.send(Command::SetParam { key, value });
    }
    if radio {
        engine.send(Command::SetCenter(
            args.center.unwrap_or(info.default_frequency),
        ));
        engine.send(Command::SetGain(args.gain));
    }
    let stdout = std::io::stdout();
    let mut out = std::io::BufWriter::new(stdout.lock());
    let mut count: u64 = 0;
    let mut write_ok = true;
    let mut images = ImageSaver::new(args.save_images.clone());
    let started = std::time::Instant::now();
    loop {
        let idle = engine.is_idle();
        let done = args.duration.is_some_and(|d| engine.stream_seconds() >= d);
        // A radio that never delivered and keeps failing to open: give up
        // (the engine would retry for ever).
        let gave_up = radio
            && started.elapsed() > NO_RADIO_TIMEOUT
            && engine.stream_seconds() == 0.0
            && engine.snapshot().error.is_some();
        write_ok &= emit(engine.take_decodes(10_000), args.json, &mut count, &mut out);
        write_ok &= emit_text(engine.take_text(10_000), args.json, &mut out);
        images.save(&engine.snapshot().images);
        if idle || done || gave_up || !write_ok {
            break;
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    if write_ok {
        emit(
            engine.take_decodes(usize::MAX),
            args.json,
            &mut count,
            &mut out,
        );
        emit_text(engine.take_text(usize::MAX), args.json, &mut out);
        emit_tables(&engine.snapshot().tables, args.json, &mut out);
    }
    images.save(&engine.snapshot().images);
    let _ = out.flush();
    drop(out);

    let s = engine.snapshot();
    let seconds = engine.stream_seconds();
    drop(engine);
    let mut status = format!(
        "rustyairsdr-cli: {} | {} | {:.0} S/s | offset {:.0} Hz | {:.2} s of signal | {} decodes | {} dropped",
        s.source, info.name, s.sample_rate, s.offset, seconds, count, s.dropped
    );
    if !s.status.text.is_empty() {
        status += &format!(" | {}", s.status.text);
    }
    if s.finished {
        status += " | end of file";
    }
    if images.written > 0 {
        status += &format!(" | {} images saved", images.written);
    }
    if let Some(e) = images.error.as_ref().or(s.error.as_ref()) {
        status += &format!(" | error: {e}");
    }
    eprintln!("{status}");
    // A source that never delivered (a missing file, a bad format) is a failure.
    if s.error.is_some() && seconds == 0.0 {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}

/// Print decodes; false when stdout is closed (a pipe to `head`): stop quietly then.
fn emit(ds: Vec<Decode>, json: bool, count: &mut u64, out: &mut dyn Write) -> bool {
    for d in ds {
        *count += 1;
        let line = if json { json_line(&d) } else { text_line(&d) };
        if writeln!(out, "{line}").is_err() {
            return false;
        }
    }
    true
}

fn json_line(d: &Decode) -> String {
    let time = d
        .time
        .duration_since(UNIX_EPOCH)
        .map(|t| t.as_secs_f64())
        .unwrap_or(0.0);
    let fields: serde_json::Map<String, serde_json::Value> = d
        .fields
        .iter()
        .map(|(k, v)| (k.clone(), serde_json::Value::String(v.clone())))
        .collect();
    let mut v = serde_json::json!({
        "type": "decode",
        "mode": registry::name(d.mode),
        "id": d.mode.0,
        "time": time,
        "summary": d.summary,
        "fields": fields,
    });
    if let Some((lat, lon)) = d.position {
        v["lat"] = lat.into();
        v["lon"] = lon.into();
    }
    v.to_string()
}

fn text_line(d: &Decode) -> String {
    let mut s = format!("[{}] {}", registry::name(d.mode), d.summary);
    for (k, v) in &d.fields {
        s += &format!("  {k}={v}");
    }
    if let Some((lat, lon)) = d.position {
        s += &format!("  pos={lat:.5},{lon:.5}");
    }
    s
}

/// Print running text; false when stdout is closed.
fn emit_text(ts: Vec<TextOut>, json: bool, out: &mut dyn Write) -> bool {
    for t in ts {
        let line = if json {
            serde_json::json!({"type": "text", "channel": t.channel, "text": t.text}).to_string()
        } else {
            format!("[{}] {}", t.channel, t.text.trim_end_matches(['\r', '\n']))
        };
        if writeln!(out, "{line}").is_err() {
            return false;
        }
    }
    true
}

/// Print the latest version of each table.
fn emit_tables(tables: &[Arc<TableOut>], json: bool, out: &mut dyn Write) -> bool {
    for t in tables {
        let ok = if json {
            let v = serde_json::json!({
                "type": "table",
                "key": t.key,
                "title": t.title,
                "columns": t.columns,
                "rows": t.rows,
            });
            writeln!(out, "{v}").is_ok()
        } else {
            writeln!(out, "== {} ({} rows)", t.title, t.rows.len()).is_ok()
                && writeln!(out, "{}", t.columns.join(" | ")).is_ok()
                && t.rows
                    .iter()
                    .all(|r| writeln!(out, "{}", r.join(" | ")).is_ok())
        };
        if !ok {
            return false;
        }
    }
    true
}

/// Writes each new image of the snapshot as `<dir>/<key>.png`.
struct ImageSaver {
    dir: Option<PathBuf>,
    /// The image last written for each key.
    last: HashMap<String, Arc<ImageOut>>,
    written: u64,
    error: Option<String>,
}

impl ImageSaver {
    fn new(dir: Option<PathBuf>) -> ImageSaver {
        ImageSaver {
            dir,
            last: HashMap::new(),
            written: 0,
            error: None,
        }
    }

    fn save(&mut self, images: &[Arc<ImageOut>]) {
        let Some(dir) = &self.dir else { return };
        for img in images {
            if self.last.get(&img.key).is_some_and(|o| Arc::ptr_eq(o, img)) {
                continue;
            }
            self.last.insert(img.key.clone(), img.clone());
            let path = dir.join(format!("{}.png", file_stem(&img.key)));
            match write_png(&path, img) {
                Ok(()) => self.written += 1,
                Err(e) => self.error = Some(format!("{}: {e}", path.display())),
            }
        }
    }
}

/// A file name from an image key: letters, digits, '-' and '_' only.
fn file_stem(key: &str) -> String {
    let s: String = key
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .take(100)
        .collect();
    if s.is_empty() { "image".into() } else { s }
}

fn write_png(path: &Path, img: &ImageOut) -> Result<(), String> {
    if !img.is_valid() {
        return Err("bad image size".into());
    }
    let f = std::fs::File::create(path).map_err(|e| e.to_string())?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(f), img.width, img.height);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    let mut w = enc.write_header().map_err(|e| e.to_string())?;
    w.write_image_data(&img.rgba).map_err(|e| e.to_string())?;
    w.finish().map_err(|e| e.to_string())
}

/// Split "host:port" (the host may be an IPv6 address in brackets).
fn parse_host_port(s: &str) -> Option<(String, u16)> {
    let (h, p) = s.rsplit_once(':')?;
    let h = h.trim_start_matches('[').trim_end_matches(']');
    if h.is_empty() {
        return None;
    }
    Some((h.to_string(), p.parse().ok()?))
}

/// "LAT,LON" in degrees, in range.
fn parse_station(t: &str) -> Option<rusty_air_sdr_core::Station> {
    let (a, b) = t.split_once(',')?;
    let (lat, lon) = (a.trim().parse().ok()?, b.trim().parse().ok()?);
    let s = rusty_air_sdr_core::Station::default().at(lat, lon);
    s.position.is_some().then_some(s)
}

#[cfg(test)]
mod tests;
