// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `onair-cli`: decode an IQ recording or a built-in test signal without a UI.
//! Decodes go to stdout (JSON lines with `--json`, text otherwise); a status
//! line goes to stderr at the end.

use clap::{Parser, ValueEnum};
use onair_core::{Decode, ModeId, SourceKind};
use onair_engine::{Command, Engine, EngineConfig};
use std::io::Write;
use std::process::ExitCode;
use std::time::{Duration, UNIX_EPOCH};

#[derive(Copy, Clone, Debug, PartialEq, Eq, ValueEnum)]
enum Mode {
    Fm,
    Nfm,
    Am,
    Usb,
    Lsb,
    Ais,
    Adsb,
    Pocsag,
    Acars,
    Aprs,
}

impl Mode {
    fn id(self) -> ModeId {
        match self {
            Mode::Fm => ModeId::FmBroadcast,
            Mode::Nfm => ModeId::Nfm,
            Mode::Am => ModeId::Am,
            Mode::Usb => ModeId::Usb,
            Mode::Lsb => ModeId::Lsb,
            Mode::Ais => ModeId::Ais,
            Mode::Adsb => ModeId::Adsb,
            Mode::Pocsag => ModeId::Pocsag,
            Mode::Acars => ModeId::Acars,
            Mode::Aprs => ModeId::Aprs,
        }
    }
}

#[derive(Parser, Debug)]
#[command(
    name = "onair-cli",
    version,
    about = "Decode an IQ recording or a test signal without a window",
    after_help = onair_core::ATTRIBUTION
)]
struct Args {
    /// Receive mode.
    #[arg(long, value_enum, required_unless_present_any = ["list_modes", "list_rtl"])]
    mode: Option<Mode>,
    /// IQ recording (.cu8, .cs8, .ci16, .cf32).
    #[arg(long, conflicts_with_all = ["test_signal", "rtl_tcp", "rtl_usb"], required_unless_present_any = ["test_signal", "list_modes", "list_rtl", "rtl_tcp", "rtl_usb"])]
    file: Option<String>,
    /// rtl_tcp server, as host:port (for example 127.0.0.1:1234). Needs --duration.
    #[arg(long, conflicts_with_all = ["test_signal", "rtl_usb"])]
    rtl_tcp: Option<String>,
    /// RTL-SDR on USB, by number (0 = the first; see --list-rtl), opened
    /// directly without rtl_tcp. Needs --duration.
    #[arg(long, value_name = "INDEX", conflicts_with = "test_signal")]
    rtl_usb: Option<u32>,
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
    /// Print decodes as JSON lines.
    #[arg(long)]
    json: bool,
    /// List the modes and exit.
    #[arg(long)]
    list_modes: bool,
}

/// How long a radio may fail to deliver anything before the CLI gives up.
const NO_RADIO_TIMEOUT: Duration = Duration::from_secs(5);

fn main() -> ExitCode {
    env_logger::init();
    let args = Args::parse();
    if args.list_modes {
        for m in Mode::value_variants() {
            let id = m.id();
            let name = m
                .to_possible_value()
                .map(|v| v.get_name().to_string())
                .unwrap_or_default();
            println!(
                "{name:<8} {:<14} {:>10.3} MHz  {:>9} S/s{}",
                id.name(),
                id.default_frequency() / 1e6,
                id.sample_rate(),
                if id.has_audio() { "  audio" } else { "" }
            );
        }
        return ExitCode::SUCCESS;
    }
    if args.list_rtl {
        let v = onair_source::list_rtl_devices();
        if v.is_empty() {
            eprintln!("onair-cli: no RTL-SDR found on USB");
        }
        for (i, name) in v {
            println!("{i}  {name}");
        }
        return ExitCode::SUCCESS;
    }
    let Some(mode) = args.mode.map(Mode::id) else {
        eprintln!("onair-cli: --mode is required");
        return ExitCode::from(2);
    };
    if let Some(d) = args.duration
        && !(d.is_finite() && d > 0.0)
    {
        eprintln!("onair-cli: --duration must be a positive number of seconds");
        return ExitCode::from(2);
    }
    let source = match (&args.file, &args.rtl_tcp, args.rtl_usb) {
        (Some(path), _, _) => SourceKind::File {
            path: path.clone(),
            rate: args.rate,
            center: args.center,
            looped: args.looped,
        },
        (None, Some(hp), _) => {
            let Some((host, port)) = parse_host_port(hp) else {
                eprintln!("onair-cli: --rtl-tcp must be host:port, for example 127.0.0.1:1234");
                return ExitCode::from(2);
            };
            SourceKind::RtlTcp { host, port }
        }
        (None, None, Some(index)) => SourceKind::RtlUsb { index },
        (None, None, None) => SourceKind::TestSignal(mode),
    };
    let radio = args.rtl_tcp.is_some() || args.rtl_usb.is_some();
    if args.duration.is_none() && (args.test_signal || args.looped || radio) {
        eprintln!("onair-cli: a test signal, a looped file or a radio needs --duration");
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
    if radio {
        engine.send(Command::SetCenter(
            args.center.unwrap_or(mode.default_frequency()),
        ));
        engine.send(Command::SetGain(args.gain));
    }
    let stdout = std::io::stdout();
    let mut out = std::io::BufWriter::new(stdout.lock());
    let mut count: u64 = 0;
    let mut write_ok = true;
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
    }
    let _ = out.flush();
    drop(out);

    let s = engine.snapshot();
    let seconds = engine.stream_seconds();
    drop(engine);
    let mut status = format!(
        "onair-cli: {} | {} | {:.0} S/s | offset {:.0} Hz | {:.2} s of signal | {} decodes | {} dropped",
        s.source,
        mode.name(),
        s.sample_rate,
        s.offset,
        seconds,
        count,
        s.dropped
    );
    if !s.status.text.is_empty() {
        status += &format!(" | {}", s.status.text);
    }
    if s.finished {
        status += " | end of file";
    }
    if let Some(e) = &s.error {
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
        "mode": d.mode.name(),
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
    let mut s = format!("[{}] {}", d.mode.name(), d.summary);
    for (k, v) in &d.fields {
        s += &format!("  {k}={v}");
    }
    if let Some((lat, lon)) = d.position {
        s += &format!("  pos={lat:.5},{lon:.5}");
    }
    s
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

#[cfg(test)]
mod tests {
    use super::parse_host_port;

    #[test]
    fn host_port() {
        assert_eq!(
            parse_host_port("127.0.0.1:1234"),
            Some(("127.0.0.1".into(), 1234))
        );
        assert_eq!(parse_host_port("[::1]:1234"), Some(("::1".into(), 1234)));
        assert_eq!(parse_host_port("host"), None);
        assert_eq!(parse_host_port(":1234"), None);
        assert_eq!(parse_host_port("h:99999"), None);
    }
}
