// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The data feeds (C++ `core/src/net/feeds.cpp`): decodes out to other
//! programs in their usual formats.
//!
//! | Feed | Transport | Default |
//! |---|---|---|
//! | SBS-1 (ADS-B) | TCP server | 30003 |
//! | Beast (ADS-B, needs the frame bytes) | TCP server | 30005 |
//! | KISS (APRS / AX.25) | TCP server | 8001 |
//! | AIVDM (AIS) | UDP | 127.0.0.1:10110 |
//! | acarsdec JSON (ACARS) | UDP | 127.0.0.1:5550 |
//! | NMEA RMC + GGA (GNSS fixes) | UDP | 127.0.0.1:10111 |
//! | BLE JSON lines | UDP | 127.0.0.1:5620 |
//! | LoRa JSON lines | UDP | 127.0.0.1:5621 |
//! | APRS-IS IGate (uploads to the Internet) | TCP client | rotate.aprs2.net:14580 |
//!
//! All feeds are off by default. The TCP servers bind to 127.0.0.1 unless
//! `lan` is set. A slow client loses data (bounded queues), it never slows
//! the engine.

use crate::bridge::DecodeSink;
use crate::feeds_fmt as fmt;
use crate::net::{Handler, TcpServer};
use crate::policy::Event;
use crossbeam_channel::{Receiver, Sender, bounded};
use onair_core::Decode;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// The feeds, in status order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeedId {
    Sbs,
    Beast,
    Kiss,
    Ais,
    Acars,
    Gnss,
    Ble,
    Lora,
    AprsIs,
}

pub const FEEDS: [FeedId; 9] = [
    FeedId::Sbs,
    FeedId::Beast,
    FeedId::Kiss,
    FeedId::Ais,
    FeedId::Acars,
    FeedId::Gnss,
    FeedId::Ble,
    FeedId::Lora,
    FeedId::AprsIs,
];

impl FeedId {
    pub fn name(self) -> &'static str {
        match self {
            FeedId::Sbs => "SBS-1 (ADS-B)",
            FeedId::Beast => "Beast (ADS-B)",
            FeedId::Kiss => "KISS (APRS)",
            FeedId::Ais => "AIVDM (AIS)",
            FeedId::Acars => "ACARS JSON",
            FeedId::Gnss => "GNSS NMEA",
            FeedId::Ble => "BLE JSON",
            FeedId::Lora => "LoRa JSON",
            FeedId::AprsIs => "APRS-IS IGate",
        }
    }
}

/// The feed settings.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct FeedConfig {
    pub sbs: bool,
    pub beast: bool,
    pub kiss: bool,
    pub ais: bool,
    pub acars: bool,
    pub gnss: bool,
    pub ble: bool,
    pub lora: bool,
    pub aprs_is: bool,
    /// The TCP servers listen on every address (else 127.0.0.1 only).
    pub lan: bool,
    pub sbs_port: u16,
    pub beast_port: u16,
    pub kiss_port: u16,
    /// UDP targets, "host:port".
    pub ais_to: String,
    pub acars_to: String,
    pub gnss_to: String,
    pub ble_to: String,
    pub lora_to: String,
    pub aprs_server: String,
    pub aprs_call: String,
    pub aprs_pass: String,
    /// The station name in the ACARS JSON.
    pub station: String,
}

impl Default for FeedConfig {
    fn default() -> Self {
        FeedConfig {
            sbs: false,
            beast: false,
            kiss: false,
            ais: false,
            acars: false,
            gnss: false,
            ble: false,
            lora: false,
            aprs_is: false,
            lan: false,
            sbs_port: 30003,
            beast_port: 30005,
            kiss_port: 8001,
            ais_to: "127.0.0.1:10110".into(),
            acars_to: "127.0.0.1:5550".into(),
            gnss_to: "127.0.0.1:10111".into(),
            ble_to: "127.0.0.1:5620".into(),
            lora_to: "127.0.0.1:5621".into(),
            aprs_server: "rotate.aprs2.net:14580".into(),
            aprs_call: String::new(),
            aprs_pass: String::new(),
            station: "onair".into(),
        }
    }
}

/// The state of one feed.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FeedStatus {
    pub active: bool,
    /// "off", "listening on 30003", "sending to ...", "needs a callsign", an error.
    pub state: String,
    pub clients: usize,
    pub sent: u64,
    pub dropped: u64,
}

// ---------------------------------------------------------------- TCP fan-out

/// Most blocks waiting for one TCP client; more are dropped.
const CLIENT_QUEUE: usize = 1024;

#[derive(Default)]
struct Fanout {
    clients: Mutex<Vec<Sender<Arc<Vec<u8>>>>>,
    sent: AtomicU64,
    dropped: AtomicU64,
}

impl Fanout {
    fn send(&self, data: Vec<u8>) {
        let data = Arc::new(data);
        let mut cs = self.clients.lock().unwrap_or_else(|e| e.into_inner());
        cs.retain(|c| match c.try_send(data.clone()) {
            Ok(()) => true,
            Err(crossbeam_channel::TrySendError::Full(_)) => {
                self.dropped.fetch_add(1, Ordering::Relaxed);
                true
            }
            Err(_) => false,
        });
    }

    fn handler(self: &Arc<Self>) -> Handler {
        let f = self.clone();
        Arc::new(move |s, _peer, quit| {
            let (tx, rx) = bounded(CLIENT_QUEUE);
            f.clients.lock().unwrap_or_else(|e| e.into_inner()).push(tx);
            serve_fanout(&f, s, rx, quit);
        })
    }
}

/// Send what comes to one client until it goes or the server stops. What the
/// client sends is read and thrown away (a closed socket ends it).
pub(crate) fn serve_fanout_stream(
    mut s: TcpStream,
    rx: Receiver<Arc<Vec<u8>>>,
    quit: &AtomicBool,
    sent: &AtomicU64,
) {
    let _ = s.set_write_timeout(Some(Duration::from_secs(3)));
    let mut sink = [0u8; 512];
    while !quit.load(Ordering::Relaxed) {
        match rx.recv_timeout(Duration::from_millis(50)) {
            Ok(d) => {
                if s.write_all(&d).is_err() {
                    return;
                }
                sent.fetch_add(1, Ordering::Relaxed);
                continue;
            }
            Err(crossbeam_channel::RecvTimeoutError::Disconnected) => return,
            Err(_) => {}
        }
        // a client that closed: read gives 0
        if s.set_nonblocking(true).is_ok() {
            let r = s.read(&mut sink);
            let _ = s.set_nonblocking(false);
            match r {
                Ok(0) => return,
                Err(e) if e.kind() != std::io::ErrorKind::WouldBlock => return,
                _ => {}
            }
        }
    }
}

fn serve_fanout(f: &Fanout, s: TcpStream, rx: Receiver<Arc<Vec<u8>>>, quit: &AtomicBool) {
    serve_fanout_stream(s, rx, quit, &f.sent);
}

// ---------------------------------------------------------------- the feeds

/// Most messages waiting for the feed thread; more are dropped.
pub const FEED_QUEUE: usize = 4096;

struct Udp {
    sock: UdpSocket,
    to: SocketAddr,
    sent: AtomicU64,
    err: Mutex<String>,
}

impl Udp {
    fn open(to: &str) -> Result<Udp, String> {
        let addr = to
            .to_socket_addrs()
            .map_err(|e| format!("bad address {to}: {e}"))?
            .find(SocketAddr::is_ipv4)
            .ok_or_else(|| format!("bad address {to}"))?;
        let local = if addr.ip().is_loopback() {
            "127.0.0.1:0"
        } else {
            "0.0.0.0:0"
        };
        let sock = UdpSocket::bind(local).map_err(|e| e.to_string())?;
        let _ = sock.set_broadcast(true);
        Ok(Udp {
            sock,
            to: addr,
            sent: AtomicU64::new(0),
            err: Mutex::new(String::new()),
        })
    }

    fn send(&self, d: &[u8]) {
        match self.sock.send_to(d, self.to) {
            Ok(_) => {
                self.sent.fetch_add(1, Ordering::Relaxed);
            }
            Err(e) => *self.err.lock().unwrap_or_else(|e| e.into_inner()) = e.to_string(),
        }
    }
}

enum Out {
    Off,
    Tcp(TcpServer, Arc<Fanout>),
    Udp(Udp),
    Client(AprsIs),
    Failed(String),
}

struct Running {
    cfg: FeedConfig,
    outs: Vec<(FeedId, Out)>,
}

/// The feeds. Add it to a bridge as a [`DecodeSink`].
pub struct Feeds {
    tx: Mutex<Option<Sender<Arc<Event>>>>,
    run: Arc<Mutex<Option<Running>>>,
    worker: Mutex<Option<JoinHandle<()>>>,
    dropped: AtomicU64,
}

impl Default for Feeds {
    fn default() -> Self {
        Feeds {
            tx: Mutex::new(None),
            run: Arc::new(Mutex::new(None)),
            worker: Mutex::new(None),
            dropped: AtomicU64::new(0),
        }
    }
}

impl DecodeSink for Feeds {
    fn event(&self, e: &Arc<Event>, _d: &Decode) {
        let tx = self.tx.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(t) = tx.as_ref()
            && t.try_send(e.clone()).is_err()
        {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }
}

fn want(cfg: &FeedConfig, id: FeedId) -> bool {
    match id {
        FeedId::Sbs => cfg.sbs,
        FeedId::Beast => cfg.beast,
        FeedId::Kiss => cfg.kiss,
        FeedId::Ais => cfg.ais,
        FeedId::Acars => cfg.acars,
        FeedId::Gnss => cfg.gnss,
        FeedId::Ble => cfg.ble,
        FeedId::Lora => cfg.lora,
        FeedId::AprsIs => cfg.aprs_is,
    }
}

impl Feeds {
    pub fn new() -> Feeds {
        Feeds::default()
    }

    /// Apply the settings: open what is on, close what is off.
    pub fn configure(&self, cfg: &FeedConfig) {
        self.stop();
        let any = FEEDS.iter().any(|f| want(cfg, *f));
        if !any {
            return;
        }
        let mut outs = Vec::new();
        for id in FEEDS {
            let out = if !want(cfg, id) {
                Out::Off
            } else {
                match id {
                    FeedId::Sbs | FeedId::Beast | FeedId::Kiss => {
                        let port = match id {
                            FeedId::Sbs => cfg.sbs_port,
                            FeedId::Beast => cfg.beast_port,
                            _ => cfg.kiss_port,
                        };
                        let f = Arc::new(Fanout::default());
                        match TcpServer::start("feed", cfg.lan, port, 16, None, f.handler()) {
                            Ok(s) => Out::Tcp(s, f),
                            Err(e) => Out::Failed(e.to_string()),
                        }
                    }
                    FeedId::AprsIs => {
                        if cfg.aprs_call.trim().is_empty() {
                            Out::Failed("needs a callsign".into())
                        } else {
                            Out::Client(AprsIs::start(cfg))
                        }
                    }
                    _ => {
                        let to = match id {
                            FeedId::Ais => &cfg.ais_to,
                            FeedId::Acars => &cfg.acars_to,
                            FeedId::Gnss => &cfg.gnss_to,
                            FeedId::Ble => &cfg.ble_to,
                            _ => &cfg.lora_to,
                        };
                        match Udp::open(to) {
                            Ok(u) => Out::Udp(u),
                            Err(e) => Out::Failed(e),
                        }
                    }
                }
            };
            outs.push((id, out));
        }
        *self.run.lock().unwrap_or_else(|e| e.into_inner()) = Some(Running {
            cfg: cfg.clone(),
            outs,
        });
        let (tx, rx) = bounded::<Arc<Event>>(FEED_QUEUE);
        let run = self.run.clone();
        let w = std::thread::Builder::new()
            .name("onair-feeds".into())
            .spawn(move || {
                for e in rx.iter() {
                    let g = run.lock().unwrap_or_else(|e| e.into_inner());
                    if let Some(r) = g.as_ref() {
                        deliver(r, &e);
                    }
                }
            });
        *self.worker.lock().unwrap_or_else(|e| e.into_inner()) = w.ok();
        *self.tx.lock().unwrap_or_else(|e| e.into_inner()) = Some(tx);
    }

    /// Close every feed.
    pub fn stop(&self) {
        self.tx.lock().unwrap_or_else(|e| e.into_inner()).take();
        if let Some(w) = self.worker.lock().unwrap_or_else(|e| e.into_inner()).take() {
            let _ = w.join();
        }
        self.run.lock().unwrap_or_else(|e| e.into_inner()).take();
    }

    /// The state of a feed.
    pub fn status(&self, id: FeedId) -> FeedStatus {
        let g = self.run.lock().unwrap_or_else(|e| e.into_inner());
        let Some(r) = g.as_ref() else {
            return FeedStatus {
                state: "off".into(),
                ..FeedStatus::default()
            };
        };
        let Some((_, out)) = r.outs.iter().find(|(i, _)| *i == id) else {
            return FeedStatus::default();
        };
        match out {
            Out::Off => FeedStatus {
                state: "off".into(),
                ..FeedStatus::default()
            },
            Out::Failed(e) => FeedStatus {
                state: e.clone(),
                ..FeedStatus::default()
            },
            Out::Tcp(s, f) => FeedStatus {
                active: true,
                state: format!("listening on {}", s.port()),
                clients: s.clients(),
                sent: f.sent.load(Ordering::Relaxed),
                dropped: f.dropped.load(Ordering::Relaxed),
            },
            Out::Udp(u) => {
                let e = u.err.lock().unwrap_or_else(|e| e.into_inner()).clone();
                FeedStatus {
                    active: true,
                    state: if e.is_empty() {
                        format!("sending to {}", u.to)
                    } else {
                        e
                    },
                    sent: u.sent.load(Ordering::Relaxed),
                    ..FeedStatus::default()
                }
            }
            Out::Client(a) => FeedStatus {
                active: true,
                state: a.state(),
                sent: a.sent.load(Ordering::Relaxed),
                dropped: a.dropped.load(Ordering::Relaxed),
                clients: 0,
            },
        }
    }

    /// The port a TCP feed listens on.
    pub fn port(&self, id: FeedId) -> Option<u16> {
        let g = self.run.lock().unwrap_or_else(|e| e.into_inner());
        g.as_ref()?.outs.iter().find_map(|(i, o)| match o {
            Out::Tcp(s, _) if *i == id => Some(s.port()),
            _ => None,
        })
    }

    /// Messages lost because the feed thread was slow.
    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}

impl Drop for Feeds {
    fn drop(&mut self) {
        self.stop();
    }
}

fn out_of(r: &Running, id: FeedId) -> Option<&Out> {
    r.outs.iter().find(|(i, _)| *i == id).map(|(_, o)| o)
}

fn tcp(r: &Running, id: FeedId, data: Vec<u8>) {
    if let Some(Out::Tcp(_, f)) = out_of(r, id) {
        f.send(data);
    }
}

fn udp(r: &Running, id: FeedId, data: &[u8]) {
    if let Some(Out::Udp(u)) = out_of(r, id) {
        u.send(data);
    }
}

/// The Mode S message of an ADS-B decode.
pub fn mode_s_of(e: &Event) -> Option<fmt::ModeS> {
    let num = |k: &str| e.field(k).and_then(|v| v.trim().parse::<f64>().ok());
    let mut icao_txt = e.field("icao")?.trim();
    let non_icao = icao_txt.starts_with('~');
    icao_txt = icao_txt.trim_start_matches('~');
    Some(fmt::ModeS {
        df: num("df")? as i32,
        tc: num("tc").map_or(-1, |v| v as i32),
        icao: u32::from_str_radix(icao_txt, 16).ok()?,
        non_icao,
        callsign: e.field("callsign").map(str::to_owned),
        altitude_ft: num("altitude_ft").map(|v| v as i64),
        speed_kt: num("speed_kt"),
        track_deg: num("track_deg"),
        vrate_fpm: num("vrate_fpm").map(|v| v as i64),
        squawk: e.field("squawk").and_then(|v| v.trim().parse().ok()),
        position: e.position.or_else(|| Some((num("lat")?, num("lon")?))),
        ground: e.field("ground").is_some_and(|v| v == "true"),
        alert: false,
        spi: false,
    })
}

/// The raw bytes a decode carries (`hex`, `raw_hex`, `frame_hex`).
pub fn raw_bytes(e: &Event, keys: &[&str]) -> Option<Vec<u8>> {
    keys.iter()
        .filter_map(|k| e.field(k))
        .find_map(fmt::from_hex)
}

/// The TNC2 parts of an APRS decode: (from, to, path, info, is UI with PID F0).
pub fn aprs_of(e: &Event) -> Option<(String, String, String, String, bool)> {
    let from = e.field("from")?.to_owned();
    let to = e.field("to")?.to_owned();
    let path = e.field("path").unwrap_or("").to_owned();
    let (_, info) = e.summary.split_once(':')?;
    let ui = e.field("frame") == Some("UI") && e.field("pid").is_none();
    Some((from, to, path, info.to_owned(), ui))
}

/// The ACARS message of a decode.
pub fn acars_of(e: &Event) -> Option<fmt::Acars> {
    let label = e.field("label")?.to_owned();
    let ch = |k: &str| e.field(k).and_then(|v| v.chars().next());
    Some(fmt::Acars {
        wall_time: e.time,
        freq_hz: e.freq_hz,
        level_db: e
            .field("level_db")
            .and_then(|v| v.parse().ok())
            .unwrap_or(0.0),
        errors: e
            .field("repaired_bits")
            .and_then(|v| v.parse().ok())
            .unwrap_or(0),
        mode: ch("mode"),
        label,
        block_id: ch("block_id"),
        ack: ch("ack"),
        reg: e
            .field("reg")
            .unwrap_or("")
            .trim_start_matches('.')
            .to_owned(),
        downlink: e.field("direction") == Some("downlink"),
        flight: e.field("flight").unwrap_or("").to_owned(),
        msg_num: e.field("msg_num").unwrap_or("").to_owned(),
        text: e.field("text").unwrap_or("").to_owned(),
        final_block: e.field("final") == Some("true"),
    })
}

/// The GNSS fix of a decode with `lat`, `lon` (and `height_m`, `sats`, `hdop`, `pdop`).
pub fn gnss_of(e: &Event) -> Option<fmt::GnssFix> {
    let num = |k: &str| e.field(k).and_then(|v| v.trim().parse::<f64>().ok());
    let (lat, lon) = e.position.or_else(|| Some((num("lat")?, num("lon")?)))?;
    let (y, mo, d, h, mi, s, ms) = fmt::utc_parts((e.time * 1000.0) as i64);
    Some(fmt::GnssFix {
        valid: true,
        lat,
        lon,
        height_m: num("height_m").unwrap_or(0.0),
        n_sats: num("sats").map_or(0, |v| v as i32),
        hdop: num("hdop").map_or(0.0, |v| v as f32),
        pdop: num("pdop").map_or(0.0, |v| v as f32),
        time: Some((
            y as i32,
            mo,
            d,
            h,
            mi,
            f64::from(s) + f64::from(ms) / 1000.0,
        )),
        ..fmt::GnssFix::default()
    })
}

const LORA_MODES: &[&str] = &[
    "meshtastic",
    "meshcore",
    "lora_aprs",
    "meshcom",
    "lorawan",
    "lora_raw",
    "lorasat",
];

fn deliver(r: &Running, e: &Event) {
    let id = e.mode_id.as_str();
    if id == "adsb" || id.starts_with("adsb") || id == "modes" {
        if let Some(m) = mode_s_of(e) {
            let l = fmt::sbs_line(&m, (e.time * 1000.0) as i64);
            if !l.is_empty() {
                tcp(r, FeedId::Sbs, l.into_bytes());
            }
        }
        if let Some(b) =
            raw_bytes(e, &["hex", "raw_hex", "frame_hex"]).filter(|b| b.len() == 7 || b.len() == 14)
        {
            let ts12 = ((e.time.rem_euclid(86400.0)) * 12e6) as u64 & 0xFFFF_FFFF_FFFF;
            let sig = e
                .field("level_dbfs")
                .and_then(|v| v.parse::<f32>().ok())
                .map_or(0x80, fmt::beast_signal);
            tcp(r, FeedId::Beast, fmt::beast_frame(&b, ts12, sig));
        }
    }
    if let Some((from, to, path, info, ui)) = aprs_of(e) {
        if let Some(f) = fmt::ax25_ui(&from, &to, &path, info.as_bytes()).filter(|_| ui) {
            tcp(r, FeedId::Kiss, fmt::kiss_frame(&f));
        }
        if let Some(Out::Client(a)) = out_of(r, FeedId::AprsIs) {
            let l = fmt::aprs_is_line(&from, &to, &path, &info, &r.cfg.aprs_call, ui);
            if !l.is_empty() {
                a.send(l);
            }
        }
    }
    for (k, v) in &e.fields {
        if k == "nmea" && v.starts_with('!') {
            udp(r, FeedId::Ais, format!("{v}\r\n").as_bytes());
        }
    }
    if id == "acars"
        && let Some(m) = acars_of(e)
    {
        udp(
            r,
            FeedId::Acars,
            fmt::acars_json(&m, &r.cfg.station).as_bytes(),
        );
    }
    if id == "gnss"
        && let Some(f) = gnss_of(e)
    {
        let s = fmt::gnss_rmc(&f) + &fmt::gnss_gga(&f);
        udp(r, FeedId::Gnss, s.as_bytes());
    }
    if (id.contains("ble") || id == "bluetooth_le")
        && let Some(mac) = e.field("address").or(e.field("mac"))
    {
        let rssi = e
            .field("rssi_dbfs")
            .or(e.field("rssi"))
            .and_then(|v| v.parse().ok())
            .unwrap_or(0.0);
        let j = fmt::ble_json(mac, e.field("name").unwrap_or(""), rssi);
        udp(r, FeedId::Ble, j.as_bytes());
    }
    if LORA_MODES.contains(&id) {
        let hex = ["hex", "payload_hex", "raw_hex"]
            .iter()
            .find_map(|k| e.field(k))
            .unwrap_or("");
        let num = |k: &str| e.field(k).and_then(|v| v.parse::<f64>().ok());
        let extra = e
            .field("from")
            .map(|f| format!("\"from\":{}", crate::policy::json_string(f)))
            .unwrap_or_default();
        let j = fmt::lora_json(
            id,
            hex,
            num("snr_db").unwrap_or(0.0) as f32,
            e.freq_hz,
            num("sf").unwrap_or(0.0) as i32,
            &extra,
        );
        udp(r, FeedId::Lora, j.as_bytes());
    }
}

// ---------------------------------------------------------------- APRS-IS

/// The APRS-IS IGate client: it connects only while the feed is on, logs in
/// with the user's call sign and passcode, and sends the gated lines.
struct AprsIs {
    tx: Sender<String>,
    quit: Arc<AtomicBool>,
    state: Arc<Mutex<String>>,
    sent: Arc<AtomicU64>,
    dropped: Arc<AtomicU64>,
    th: Option<JoinHandle<()>>,
}

impl AprsIs {
    fn start(cfg: &FeedConfig) -> AprsIs {
        let (tx, rx) = bounded::<String>(512);
        let quit = Arc::new(AtomicBool::new(false));
        let state = Arc::new(Mutex::new("connecting".to_owned()));
        let sent = Arc::new(AtomicU64::new(0));
        let (q, st, se) = (quit.clone(), state.clone(), sent.clone());
        let server = cfg.aprs_server.clone();
        let login = fmt::aprs_is_login(&cfg.aprs_call, &cfg.aprs_pass);
        let th = std::thread::Builder::new()
            .name("onair-aprsis".into())
            .spawn(move || aprs_loop(&server, &login, &rx, &q, &st, &se))
            .ok();
        AprsIs {
            tx,
            quit,
            state,
            sent,
            dropped: Arc::new(AtomicU64::new(0)),
            th,
        }
    }

    fn send(&self, l: String) {
        if self.tx.try_send(l).is_err() {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn state(&self) -> String {
        self.state.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }
}

impl Drop for AprsIs {
    fn drop(&mut self) {
        self.quit.store(true, Ordering::Release);
        if let Some(t) = self.th.take() {
            let _ = t.join();
        }
    }
}

fn aprs_loop(
    server: &str,
    login: &str,
    rx: &Receiver<String>,
    quit: &AtomicBool,
    state: &Mutex<String>,
    sent: &AtomicU64,
) {
    let set = |s: String| *state.lock().unwrap_or_else(|e| e.into_inner()) = s;
    let mut retry = Instant::now();
    while !quit.load(Ordering::Relaxed) {
        if Instant::now() < retry {
            std::thread::sleep(Duration::from_millis(100));
            continue;
        }
        let addr = server.to_socket_addrs().ok().and_then(|mut a| a.next());
        let conn = addr.and_then(|a| TcpStream::connect_timeout(&a, Duration::from_secs(10)).ok());
        let Some(mut s) = conn else {
            set(format!("cannot connect to {server}; retry in 30 s"));
            retry = Instant::now() + Duration::from_secs(30);
            continue;
        };
        let _ = s.set_write_timeout(Some(Duration::from_secs(5)));
        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
        if s.write_all(login.as_bytes()).is_err() {
            retry = Instant::now() + Duration::from_secs(30);
            continue;
        }
        set(format!("connected to {server}"));
        let mut b = [0u8; 1024];
        loop {
            if quit.load(Ordering::Relaxed) {
                return;
            }
            match s.read(&mut b) {
                Ok(0) => break,
                Ok(_) => {}
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                    ) => {}
                Err(_) => break,
            }
            while let Ok(l) = rx.try_recv() {
                if s.write_all(l.as_bytes()).is_err() {
                    break;
                }
                sent.fetch_add(1, Ordering::Relaxed);
            }
        }
        set(format!("lost {server}; retry in 30 s"));
        retry = Instant::now() + Duration::from_secs(30);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use onair_core::ModeId;

    fn ev(d: Decode) -> Arc<Event> {
        Arc::new(Event::from_decode(&d, 1090e6))
    }

    fn recv_n(s: &mut TcpStream, n: usize) -> Vec<u8> {
        let mut o = vec![0u8; n];
        s.read_exact(&mut o).unwrap();
        o
    }

    fn udp_listen() -> (UdpSocket, String) {
        let u = UdpSocket::bind("127.0.0.1:0").unwrap();
        u.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        let a = u.local_addr().unwrap().to_string();
        (u, a)
    }

    fn wait(f: impl Fn() -> bool) -> bool {
        let t = Instant::now();
        while t.elapsed() < Duration::from_secs(3) {
            if f() {
                return true;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        false
    }

    #[test]
    fn loopback_feeds() {
        let (ais_rx, ais_to) = udp_listen();
        let (acars_rx, acars_to) = udp_listen();
        let (gnss_rx, gnss_to) = udp_listen();
        let (lora_rx, lora_to) = udp_listen();
        let cfg = FeedConfig {
            sbs: true,
            beast: true,
            kiss: true,
            ais: true,
            acars: true,
            gnss: true,
            lora: true,
            aprs_is: true, // no call sign: stays idle
            sbs_port: 0,
            beast_port: 0,
            kiss_port: 0,
            ais_to,
            acars_to,
            gnss_to,
            lora_to,
            ..FeedConfig::default()
        };
        let f = Feeds::new();
        f.configure(&cfg);
        assert_eq!(f.status(FeedId::AprsIs).state, "needs a callsign");
        assert!(!f.status(FeedId::Ble).active);
        let conn = |id| {
            let s = TcpStream::connect(("127.0.0.1", f.port(id).unwrap())).unwrap();
            s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
            s
        };
        let (mut sbs, mut beast, mut kiss) =
            (conn(FeedId::Sbs), conn(FeedId::Beast), conn(FeedId::Kiss));
        assert!(wait(
            || f.status(FeedId::Sbs).clients == 1 && f.status(FeedId::Kiss).clients == 1
        ));
        std::thread::sleep(Duration::from_millis(50));

        let adsb = Decode::new(ModeId("adsb"), "KLM1023")
            .field("icao", "4840D6")
            .field("df", 17)
            .field("tc", 4)
            .field("callsign", "KLM1023")
            .field("hex", "8D4840D6202CC371C32CE0576098");
        f.event(&ev(adsb.clone()), &adsb);
        let mut line = Vec::new();
        while !line.ends_with(b"\r\n") {
            line.extend(recv_n(&mut sbs, 1));
        }
        let line = String::from_utf8(line).unwrap();
        assert!(
            line.starts_with("MSG,1,1,1,4840D6,") && line.contains(",KLM1023,"),
            "{line}"
        );
        // The time stamp can hold an escaped 0x1A: read and undo the escapes.
        let mut be = recv_n(&mut beast, 2);
        assert_eq!((be[0], be[1]), (0x1A, b'3'));
        be.clear();
        while be.len() < 6 + 1 + 14 {
            let b = recv_n(&mut beast, 1)[0];
            if b == 0x1A {
                assert_eq!(recv_n(&mut beast, 1)[0], 0x1A);
            }
            be.push(b);
        }
        assert_eq!(be[6], 0x80);
        assert_eq!(be[7], 0x8D);

        let aprs = Decode::new(ModeId("aprs"), "N0CALL>APRS:>hi")
            .field("from", "N0CALL")
            .field("to", "APRS")
            .field("path", "")
            .field("frame", "UI");
        f.event(&ev(aprs.clone()), &aprs);
        let k = recv_n(&mut kiss, 22);
        assert_eq!((k[0], k[1], k[21]), (0xC0, 0, 0xC0));
        assert_eq!(&k[2..9], &[0x82, 0xA0, 0xA4, 0xA6, 0x40, 0x40, 0xE0]);

        let s = "!AIVDM,1,1,,B,177KQJ5000G?tO`K>RA1wUbN0TKH,0*5C";
        let ais = Decode::new(ModeId("ais"), "x").field("nmea", s);
        f.event(&ev(ais.clone()), &ais);
        let mut b = [0u8; 2048];
        let n = ais_rx.recv(&mut b).unwrap();
        assert_eq!(&b[..n], format!("{s}\r\n").as_bytes());

        let ac = Decode::new(ModeId("acars"), "x")
            .field("label", "H1")
            .field("reg", "N1");
        f.event(&ev(ac.clone()), &ac);
        let n = acars_rx.recv(&mut b).unwrap();
        assert!(String::from_utf8_lossy(&b[..n]).contains("\"label\":\"H1\""));

        let g = Decode::new(ModeId("gnss"), "fix")
            .at(1.0, 2.0)
            .field("sats", 4);
        f.event(&ev(g.clone()), &g);
        let n = gnss_rx.recv(&mut b).unwrap();
        let t = String::from_utf8_lossy(&b[..n]);
        assert!(t.starts_with("$GPRMC,") && t.contains("$GPGGA,"), "{t}");

        let l = Decode::new(ModeId("meshtastic"), "x")
            .field("hex", "AB CD")
            .field("from", "!1");
        f.event(&ev(l.clone()), &l);
        let n = lora_rx.recv(&mut b).unwrap();
        let v: serde_json::Value = serde_json::from_slice(&b[..n]).unwrap();
        assert_eq!(
            (v["type"].as_str(), v["hex"].as_str()),
            (Some("meshtastic"), Some("AB CD"))
        );

        // a client that goes away is dropped from the count
        drop(sbs);
        assert!(wait(|| f.status(FeedId::Sbs).clients == 0));
        assert!(f.status(FeedId::Sbs).sent >= 1);
        f.configure(&FeedConfig::default());
        assert_eq!(f.status(FeedId::Sbs).state, "off");
        assert!(f.port(FeedId::Sbs).is_none());
    }

    #[test]
    fn parts_of_decodes() {
        let d = Decode::new(ModeId("adsb"), "x")
            .field("icao", "~40621D")
            .field("df", 17)
            .field("tc", 11)
            .field("altitude_ft", 38000)
            .at(52.2572, 3.91937);
        let m = mode_s_of(&Event::from_decode(&d, 0.0)).unwrap();
        assert!(m.non_icao && m.icao == 0x40621D && m.altitude_ft == Some(38000));
        assert_eq!(m.position, Some((52.2572, 3.91937)));
        assert!(mode_s_of(&Event::from_decode(&Decode::new(ModeId("adsb"), "x"), 0.0)).is_none());
        let a = Decode::new(ModeId("aprs"), "N0CALL>APRS,WIDE1-1:!x:y")
            .field("from", "N0CALL")
            .field("to", "APRS")
            .field("path", "WIDE1-1")
            .field("frame", "UI");
        let (_, _, p, info, ui) = aprs_of(&Event::from_decode(&a, 0.0)).unwrap();
        assert_eq!((p.as_str(), info.as_str(), ui), ("WIDE1-1", "!x:y", true));
    }
}
