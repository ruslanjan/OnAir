// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! rustyairsdr-server: RustyAirSDR without a window (C++ `server/main.cpp`). The radio is
//! attached to this computer; a web browser (the page this program serves) or
//! any program that speaks the remote-control API controls it. There is no
//! cloud and no relay. Access from other computers needs `--lan` and a token.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

use clap::Parser;
use rusty_air_sdr_core::{ModeId, SourceKind};
use rusty_air_sdr_engine::{Engine, EngineConfig};
use rusty_air_sdr_remote::api::Extra;
use rusty_air_sdr_remote::bridge::{Bridge, Control, DeviceEntry, default_devices, mode_by_key};
use rusty_air_sdr_remote::policy;
use rusty_air_sdr_remote::services::{NetServices, NetSettings, ServiceOptions};
use serde_json::{Map, Value};
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

#[derive(Parser, Debug)]
#[command(
    name = "rustyairsdr-server",
    version,
    about = "RustyAirSDR without a window: a receiver that a web browser or a program controls over the network.",
    after_help = "Every service is off until you turn it on. Listeners use 127.0.0.1 unless you give --lan (with a token).\n\nBased on OnAir by Kristijonas Adomaitis - https://on-air.dev"
)]
struct Args {
    /// A JSON settings file (see the README). Command-line options win over it.
    #[arg(long)]
    config: Option<PathBuf>,
    /// Write the settings (file plus options) to this file and stop.
    #[arg(long)]
    write_config: Option<PathBuf>,
    /// Turn on the remote-control API and its web page.
    #[arg(long)]
    api: bool,
    /// Port of the API (default 8785).
    #[arg(long)]
    port: Option<u16>,
    /// Let other computers connect to the API (needs --token).
    #[arg(long)]
    lan: bool,
    /// The access token (16 characters or more).
    #[arg(long)]
    token: Option<String>,
    /// Make a new token, show it and use it.
    #[arg(long)]
    new_token: bool,
    /// Programs on this computer must give the token too.
    #[arg(long)]
    token_local: bool,
    /// Serve the files of this folder under /app/ (for example web/rusty-air-sdr-app).
    #[arg(long)]
    app_root: Option<PathBuf>,
    /// The source: "test", a number from --list-devices, a driver key with
    /// arguments ("hackrf:serial=..."), "rtl_tcp:HOST:PORT", or an IQ file.
    #[arg(long)]
    device: Option<String>,
    /// Show the sources and stop.
    #[arg(long)]
    list_devices: bool,
    /// The mode (an id, a name or a number from /api/v1/modes).
    #[arg(long)]
    mode: Option<String>,
    /// The frequency in MHz.
    #[arg(long)]
    freq: Option<f64>,
    /// Start the receiver at once.
    #[arg(long)]
    autostart: bool,
    /// Serve MCP (JSON-RPC) on standard input and output. Log text goes to standard error.
    #[arg(long)]
    mcp_stdio: bool,
    /// Serve MCP on its own HTTP port (default 8786).
    #[arg(long, num_args = 0..=1, default_missing_value = "8786")]
    mcp_http: Option<u16>,
    /// The token of the MCP port.
    #[arg(long)]
    mcp_token: Option<String>,
    /// Let other computers connect to the MCP port (needs --mcp-token).
    #[arg(long)]
    mcp_lan: bool,
    /// Also serve /mcp on the API port.
    #[arg(long)]
    mcp_on_api: bool,
    /// Turn on the rtl_tcp share server (default port 1234).
    #[arg(long, num_args = 0..=1, default_missing_value = "1234")]
    share_rtltcp: Option<u16>,
    /// Let other computers connect to the share server.
    #[arg(long)]
    share_lan: bool,
    /// Share clients may set the frequency and the gain.
    #[arg(long)]
    share_control: bool,
}

/// The settings file: the network settings and the receiver at start.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
#[serde(default)]
struct ServerFile {
    net: NetSettings,
    device: Option<String>,
    mode: Option<String>,
    freq_mhz: Option<f64>,
    autostart: bool,
    app_root: Option<PathBuf>,
}

/// The server's own endpoints under /api/v1/x/.
struct ServerExtra {
    bridge: Arc<Bridge>,
    autostart: AtomicBool,
}

impl Extra for ServerExtra {
    fn handle(&self, method: &str, path: &str, body: &Map<String, Value>) -> Option<(u16, String)> {
        match (method, path) {
            ("GET", "/api/v1/x/server") => Some((
                200,
                format!(
                    "{{\"name\":\"RustyAirSDR headless server\",\"version\":\"{}\",\"demod\":\"auto\",\"autostart\":{}}}",
                    env!("CARGO_PKG_VERSION"),
                    self.autostart.load(Ordering::Relaxed)
                ),
            )),
            ("POST", "/api/v1/x/demod") => match body.get("demod").and_then(Value::as_str) {
                Some("auto") => Some((200, "{\"ok\":true}".into())),
                Some(_) => Some((
                    400,
                    "this server plays the audio of the mode; only demod auto is available".into(),
                )),
                None => Some((400, "demod must be auto, usb, lsb, nfm or am".into())),
            },
            ("POST", "/api/v1/x/autostart") => match body.get("on").and_then(Value::as_bool) {
                Some(b) => {
                    self.autostart.store(b, Ordering::Relaxed);
                    Some((200, "{\"ok\":true}".into()))
                }
                None => Some((400, "give on: true or false".into())),
            },
            ("POST", "/api/v1/x/param") => {
                let key = body.get("key").and_then(Value::as_str);
                let value = match body.get("value") {
                    Some(Value::String(s)) => Some(s.clone()),
                    Some(Value::Number(n)) => Some(n.to_string()),
                    Some(Value::Bool(b)) => Some(b.to_string()),
                    _ => None,
                };
                match (key, value) {
                    (Some(k), Some(v)) if !k.is_empty() && k.len() <= 64 && v.len() <= 256 => {
                        match self.bridge.control(Control::Param {
                            key: k.to_owned(),
                            value: v,
                        }) {
                            Ok(()) => Some((200, "{\"ok\":true}".into())),
                            Err(e) => Some((503, e)),
                        }
                    }
                    _ => Some((400, "give key and value".into())),
                }
            }
            _ => None,
        }
    }
}

/// The source of a --device text.
fn parse_device(
    text: &str,
    list: &[DeviceEntry],
    mode: ModeId,
) -> Result<(SourceKind, Option<usize>), String> {
    let t = text.trim();
    if t.is_empty() || t == "test" {
        return Ok((SourceKind::TestSignal(mode), Some(0)));
    }
    if let Ok(i) = t.parse::<usize>() {
        return list
            .get(i)
            .map(|d| (d.source.clone(), Some(i)))
            .ok_or_else(|| format!("no device {i} (see --list-devices)"));
    }
    if let Some(hp) = t.strip_prefix("rtl_tcp:") {
        let (h, p) = hp
            .rsplit_once(':')
            .ok_or("rtl_tcp needs HOST:PORT, for example rtl_tcp:127.0.0.1:1234")?;
        let port = p
            .parse::<u16>()
            .map_err(|_| "bad rtl_tcp port".to_owned())?;
        return Ok((
            SourceKind::RtlTcp {
                host: h.to_owned(),
                port,
            },
            None,
        ));
    }
    if std::path::Path::new(t).is_file() {
        return Ok((
            SourceKind::File {
                path: t.to_owned(),
                rate: None,
                center: None,
                looped: true,
            },
            None,
        ));
    }
    let (driver, args) = t.split_once(':').unwrap_or((t, ""));
    Ok((
        SourceKind::Device {
            driver: driver.trim().to_owned(),
            args: args.trim().to_owned(),
        },
        None,
    ))
}

fn main() -> ExitCode {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info"))
        .target(env_logger::Target::Stderr)
        .init();
    let a = Args::parse();
    let mut f = ServerFile::default();
    if let Some(p) = &a.config {
        match std::fs::read_to_string(p) {
            Ok(t) => match serde_json::from_str::<ServerFile>(&t) {
                Ok(mut v) => {
                    // Normalise the listener roles.
                    match NetSettings::from_json(&serde_json::to_string(&v.net).unwrap_or_default())
                    {
                        Ok(n) => v.net = n,
                        Err(e) => {
                            eprintln!("rustyairsdr-server: {}: {e}", p.display());
                            return ExitCode::from(2);
                        }
                    }
                    f = v;
                }
                Err(e) => {
                    eprintln!("rustyairsdr-server: {}: {e}", p.display());
                    return ExitCode::from(2);
                }
            },
            Err(e) => {
                eprintln!("rustyairsdr-server: cannot read {}: {e}", p.display());
                return ExitCode::from(2);
            }
        }
    }
    // Command-line options over the file.
    let n = &mut f.net;
    if a.api || a.port.is_some() || a.lan || a.token.is_some() || a.new_token {
        n.api.on = true;
    }
    if let Some(p) = a.port {
        n.api.port = p;
    }
    n.api.lan |= a.lan;
    n.api.require_token_local |= a.token_local;
    if let Some(t) = &a.token {
        n.api.token = t.clone();
    }
    if a.new_token {
        n.api.token = policy::new_token();
        eprintln!("rustyairsdr-server: token {}", n.api.token);
    }
    if n.api.on && n.api.lan && !policy::token_usable(&n.api.token) {
        eprintln!("rustyairsdr-server: --lan needs --token of 16 characters or more (or --new-token)");
        return ExitCode::from(2);
    }
    n.mcp_on_api |= a.mcp_on_api;
    if let Some(p) = a.mcp_http {
        n.mcp.on = true;
        n.mcp.port = p;
    }
    n.mcp.lan |= a.mcp_lan;
    if let Some(t) = &a.mcp_token {
        n.mcp.token = t.clone();
    }
    if n.mcp.on && n.mcp.lan && !policy::token_usable(&n.mcp.token) {
        eprintln!("rustyairsdr-server: --mcp-lan needs --mcp-token of 16 characters or more");
        return ExitCode::from(2);
    }
    if let Some(p) = a.share_rtltcp {
        n.share.on = true;
        n.share.port = p;
    }
    n.share.lan |= a.share_lan;
    n.share.allow_control |= a.share_control;
    if a.device.is_some() {
        f.device = a.device.clone();
    }
    if a.mode.is_some() {
        f.mode = a.mode.clone();
    }
    if a.freq.is_some() {
        f.freq_mhz = a.freq;
    }
    f.autostart |= a.autostart;
    if a.app_root.is_some() {
        f.app_root = a.app_root.clone();
    }
    if let Some(p) = &a.write_config {
        let text = serde_json::to_string_pretty(&f).unwrap_or_default();
        if let Err(e) = std::fs::write(p, text + "\n") {
            eprintln!("rustyairsdr-server: cannot write {}: {e}", p.display());
            return ExitCode::from(1);
        }
        return ExitCode::SUCCESS;
    }

    let mode = match f.mode.as_deref() {
        None => ModeId("fm"),
        Some(k) => match mode_by_key(k) {
            Some(d) => d.info.id,
            None => {
                eprintln!("rustyairsdr-server: unknown mode \"{k}\"");
                return ExitCode::from(2);
            }
        },
    };
    let devices = default_devices(mode);
    if a.list_devices {
        for (i, d) in devices.iter().enumerate() {
            println!("{i}  {}  ({})", d.name, d.kind);
        }
        return ExitCode::SUCCESS;
    }
    let (source, dev_index) =
        match parse_device(f.device.as_deref().unwrap_or("test"), &devices, mode) {
            Ok(v) => v,
            Err(e) => {
                eprintln!("rustyairsdr-server: {e}");
                return ExitCode::from(2);
            }
        };
    if !f.net.any_on() && !a.mcp_stdio {
        eprintln!(
            "rustyairsdr-server: every service is off; give --api, --mcp-http, --mcp-stdio, --share-rtltcp or a --config file"
        );
        return ExitCode::from(2);
    }

    let bridge = Arc::new(Bridge::new(devices));
    bridge.set_devices(bridge.devices(), dev_index);
    let extra = Arc::new(ServerExtra {
        bridge: bridge.clone(),
        autostart: AtomicBool::new(f.autostart),
    });
    let mut services = NetServices::new(
        bridge.clone(),
        ServiceOptions {
            app_root: f.app_root.clone(),
            extra: Some(extra),
            ..ServiceOptions::default()
        },
    );
    for (k, e) in services.apply(&f.net) {
        eprintln!("rustyairsdr-server: {k}: {e}");
    }
    let p = services.api_status().port;
    if p > 0 {
        log::info!(
            "API and web page on http://{}:{p}/",
            if f.net.api.lan {
                "0.0.0.0"
            } else {
                "127.0.0.1"
            }
        );
    }

    let engine = Engine::spawn(
        EngineConfig {
            source,
            mode,
            audio: false,
            ..EngineConfig::default()
        },
        f.autostart,
    );
    engine.add_tap(Box::new(services.share_tap()));
    engine.add_tap(Box::new(services.audio_tap()));
    if let Some(mhz) = f.freq_mhz
        && let Err(e) = bridge.set_frequency(mhz * 1e6)
    {
        eprintln!("rustyairsdr-server: --freq: {e}");
    }
    if f.autostart {
        let _ = bridge.control(Control::Start(None));
    }

    let quit = Arc::new(AtomicBool::new(false));
    if a.mcp_stdio {
        let (m, q) = (services.mcp.clone(), quit.clone());
        let _ = std::thread::Builder::new()
            .name("rusty-air-sdr-mcp-stdio".into())
            .spawn(move || {
                let stdin = std::io::stdin();
                let _ = rusty_air_sdr_remote::mcp::run_stdio(&m, stdin.lock(), std::io::stdout());
                q.store(true, Ordering::Release);
            });
    }
    while !quit.load(Ordering::Acquire) {
        bridge.pump_engine(&engine);
        std::thread::sleep(Duration::from_millis(25));
    }
    drop(services);
    engine.join();
    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn device_texts() {
        let list = vec![DeviceEntry {
            name: "Test signal".into(),
            kind: "test".into(),
            source: SourceKind::TestSignal(ModeId("fm")),
        }];
        let m = ModeId("fm");
        assert_eq!(parse_device("test", &list, m).unwrap().1, Some(0));
        assert!(parse_device("3", &list, m).is_err());
        match parse_device("rtl_tcp:127.0.0.1:1234", &list, m).unwrap().0 {
            SourceKind::RtlTcp { host, port } => assert!(host == "127.0.0.1" && port == 1234),
            k => panic!("{k:?}"),
        }
        assert!(parse_device("rtl_tcp:x", &list, m).is_err());
        match parse_device("hackrf:serial=12", &list, m).unwrap().0 {
            SourceKind::Device { driver, args } => {
                assert!(driver == "hackrf" && args == "serial=12")
            }
            k => panic!("{k:?}"),
        }
    }

    #[test]
    fn extra_endpoints() {
        let b = Arc::new(Bridge::default());
        let x = ServerExtra {
            bridge: b.clone(),
            autostart: AtomicBool::new(false),
        };
        let mut body = Map::new();
        assert_eq!(x.handle("POST", "/api/v1/x/demod", &body).unwrap().0, 400);
        body.insert("demod".into(), Value::String("auto".into()));
        assert_eq!(x.handle("POST", "/api/v1/x/demod", &body).unwrap().0, 200);
        let mut on = Map::new();
        on.insert("on".into(), Value::Bool(true));
        assert_eq!(x.handle("POST", "/api/v1/x/autostart", &on).unwrap().0, 200);
        assert!(
            x.handle("GET", "/api/v1/x/server", &Map::new())
                .unwrap()
                .1
                .contains("\"autostart\":true")
        );
        let mut p = Map::new();
        p.insert("key".into(), Value::String("squelch".into()));
        p.insert("value".into(), Value::from(3));
        assert_eq!(x.handle("POST", "/api/v1/x/param", &p).unwrap().0, 200);
        assert_eq!(
            b.take_controls(8),
            vec![Control::Param {
                key: "squelch".into(),
                value: "3".into()
            }]
        );
        assert!(x.handle("GET", "/api/v1/x/nothing", &Map::new()).is_none());
    }
}
