// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The remote-control API server: HTTP/1.1 and WebSocket on one port
//! (C++ `core/src/net/remote_api.cpp`, routes in `docs/REMOTE-API.md`).
//!
//! One accept thread; each connection has its own thread (at most 16, at most
//! 8 WebSockets), so a slow client never holds up another. Loopback only
//! unless `lan`; the LAN needs a token of 16 characters or more. No CORS
//! headers; a foreign `Origin` or a non-loopback `Host` on a loopback
//! connection is refused (DNS rebinding).

use crate::bridge::{Bridge, Control};
use crate::net::{self, ReadErr, Request, TcpServer, error_response, response};
use crate::policy::{self, Auth, Ep, RateLimiter};
use serde_json::{Map, Value};
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub const MAX_CONNS: usize = 16;
pub const MAX_WS: usize = 8;
/// The default port of the API.
pub const DEFAULT_PORT: u16 = 8765;
/// The default port of the MCP-only listener.
pub const DEFAULT_MCP_PORT: u16 = 8766;

/// The settings of an API listener.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct ApiConfig {
    pub on: bool,
    /// 0: any free port (tests); `ApiServer::port` tells which.
    pub port: u16,
    /// Listen on every address (else 127.0.0.1 only); needs a token.
    pub lan: bool,
    pub token: String,
    /// A program on this computer needs the token too.
    pub require_token_local: bool,
    /// Requests per second from one address (0: no limit) and the burst.
    pub rate_per_sec: f64,
    pub rate_burst: f64,
    /// This port carries only `/mcp`.
    pub mcp_only: bool,
}

impl Default for ApiConfig {
    fn default() -> Self {
        ApiConfig {
            on: false,
            port: DEFAULT_PORT,
            lan: false,
            token: String::new(),
            require_token_local: false,
            rate_per_sec: 20.0,
            rate_burst: 40.0,
            mcp_only: false,
        }
    }
}

/// What the program adds under `/api/v1/x/`: return None for "no such
/// endpoint", else the status and the JSON (or the error text for >= 400).
pub trait Extra: Send + Sync {
    fn handle(&self, method: &str, path: &str, body: &Map<String, Value>) -> Option<(u16, String)>;
}

/// The `/mcp` endpoint: (status, body) for a method and a body; status 202
/// with an empty body for a notification.
pub trait McpHandler: Send + Sync {
    fn handle_http(&self, method: &str, body: &str) -> (u16, String);
}

/// What an API server serves besides the bridge.
#[derive(Clone, Default)]
pub struct ApiOptions {
    pub mcp: Option<Arc<dyn McpHandler>>,
    pub extra: Option<Arc<dyn Extra>>,
    /// The page at `/` (None: 404).
    pub page: Option<String>,
    /// A folder of static files served under `/app/` (the browser app).
    pub app_root: Option<PathBuf>,
}

/// The state of a listener.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ApiStatus {
    pub listening: bool,
    pub port: u16,
    pub last_error: String,
    pub clients: usize,
    pub ws_clients: usize,
    pub requests: u64,
    pub rejected: u64,
}

struct Shared {
    bridge: Arc<Bridge>,
    opt: ApiOptions,
    live: Mutex<ApiConfig>,
    limiter: Mutex<RateLimiter>,
    requests: AtomicU64,
    rejected: AtomicU64,
    ws: AtomicUsize,
}

/// An API listener. Off until [`ApiServer::configure`] turns it on.
pub struct ApiServer {
    sh: Arc<Shared>,
    cfg: ApiConfig,
    srv: Option<TcpServer>,
    last_error: String,
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

fn now_s() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

impl ApiServer {
    pub fn new(bridge: Arc<Bridge>, opt: ApiOptions) -> ApiServer {
        ApiServer {
            sh: Arc::new(Shared {
                bridge,
                opt,
                live: Mutex::new(ApiConfig::default()),
                limiter: Mutex::new(RateLimiter::new(20.0, 40.0)),
                requests: AtomicU64::new(0),
                rejected: AtomicU64::new(0),
                ws: AtomicUsize::new(0),
            }),
            cfg: ApiConfig::default(),
            srv: None,
            last_error: String::new(),
        }
    }

    /// Apply the settings. A change of the token alone takes effect at once;
    /// any other change restarts the listener. Err with the reason when it
    /// cannot listen.
    pub fn configure(&mut self, c: ApiConfig) -> Result<(), String> {
        self.last_error.clear();
        if c.on && c.lan && c.token.len() < policy::MIN_TOKEN_LEN {
            self.last_error = "LAN access needs a token of at least 16 characters".into();
            self.srv = None;
            self.cfg = c;
            return Err(self.last_error.clone());
        }
        let cur_port = self.srv.as_ref().map(|s| s.port());
        let same = c.on == self.cfg.on
            && c.lan == self.cfg.lan
            && c.mcp_only == self.cfg.mcp_only
            && (c.port == self.cfg.port || Some(c.port) == cur_port)
            && self.srv.is_some() == c.on;
        *lock(&self.sh.limiter) = RateLimiter::new(c.rate_per_sec, c.rate_burst.max(1.0));
        *lock(&self.sh.live) = c.clone();
        let keep_port = self.cfg.port;
        self.cfg = c.clone();
        if same {
            self.cfg.port = keep_port;
            return Ok(());
        }
        self.srv = None;
        if !c.on {
            return Ok(());
        }
        let sh = self.sh.clone();
        let handler: net::Handler = Arc::new(move |s, peer, quit| serve(&sh, s, peer, quit));
        match TcpServer::start(
            "api",
            c.lan,
            c.port,
            MAX_CONNS,
            Some(b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n"),
            handler,
        ) {
            Ok(s) => {
                self.srv = Some(s);
                Ok(())
            }
            Err(e) => {
                self.last_error = e.to_string();
                Err(self.last_error.clone())
            }
        }
    }

    pub fn config(&self) -> &ApiConfig {
        &self.cfg
    }

    /// The port it listens on (None when off).
    pub fn port(&self) -> Option<u16> {
        self.srv.as_ref().map(|s| s.port())
    }

    pub fn status(&self) -> ApiStatus {
        let ws = self.sh.ws.load(Ordering::Relaxed);
        let all = self.srv.as_ref().map_or(0, |s| s.clients());
        ApiStatus {
            listening: self.srv.is_some(),
            port: self.port().unwrap_or(0),
            last_error: self.last_error.clone(),
            clients: all.saturating_sub(ws),
            ws_clients: ws,
            requests: self.sh.requests.load(Ordering::Relaxed),
            rejected: self.sh.rejected.load(Ordering::Relaxed),
        }
    }
}

// ------------------------------------------------------------------ one connection

struct Conn<'a> {
    sh: &'a Shared,
    s: TcpStream,
}

impl Conn<'_> {
    fn send(&mut self, bytes: &[u8]) -> bool {
        self.s.write_all(bytes).is_ok()
    }
    fn ok(&mut self, code: u16, body: &str) {
        let r = response(code, body.as_bytes(), "application/json", "");
        self.send(&r);
    }
    fn err(&mut self, code: u16, msg: &str, extra: &str) {
        self.sh.rejected.fetch_add(1, Ordering::Relaxed);
        let r = error_response(code, msg, extra);
        self.send(&r);
    }
}

fn serve(sh: &Shared, s: TcpStream, peer: SocketAddr, quit: &AtomicBool) {
    let _ = s.set_write_timeout(Some(Duration::from_secs(3)));
    let mut c = Conn { sh, s };
    let cfg = lock(&sh.live).clone();
    let rq = match net::read_request(&mut c.s, quit) {
        Ok(mut r) => {
            r.loopback = net::is_loopback(&peer);
            r.peer = peer.ip().to_string();
            Some(r)
        }
        Err(ReadErr::Answer(code, m)) => {
            c.err(code, &m, "");
            None
        }
        Err(ReadErr::Dead) => None,
    };
    if let Some(rq) = rq {
        let rate_ok = cfg.rate_per_sec <= 0.0 || lock(&sh.limiter).allow(&rq.peer, now_s());
        if !rate_ok {
            c.err(429, "too many requests", "Retry-After: 1\r\n");
        } else if authorise(&mut c, &rq, &cfg) {
            sh.requests.fetch_add(1, Ordering::Relaxed);
            if rq.method == "GET" && rq.path == "/api/v1/ws" && !rq.hdr("upgrade").is_empty() {
                serve_ws(&mut c, &rq, quit);
            } else {
                route(&mut c, &rq, &cfg);
            }
        }
    }
    if !quit.load(Ordering::Relaxed) {
        net::linger_close(c.s);
    }
}

fn host_only(h: &str) -> &str {
    let n = onair_net::url::host_only_len(h.as_bytes());
    &h[..n.min(h.len())]
}

/// Host, Origin and token. False: answered.
fn authorise(c: &mut Conn<'_>, rq: &Request, cfg: &ApiConfig) -> bool {
    let host = rq.hdr("host");
    if host.is_empty() {
        c.err(400, "Host header required", "");
        return false;
    }
    let org = rq.hdr("origin");
    if !org.is_empty() {
        let ok = org
            .find("://")
            .is_some_and(|p| org[p + 3..].eq_ignore_ascii_case(host));
        if !ok {
            c.err(403, "cross-origin requests are refused", "");
            return false;
        }
    }
    if rq.loopback
        && !onair_net::url::loopback_name(host_only(host).to_ascii_lowercase().as_bytes())
    {
        c.err(403, "Host must be a loopback name", "");
        return false;
    }
    let tok = policy::extract_token(rq.hdr("authorization"), &rq.query);
    if policy::authorise(rq.loopback, cfg.require_token_local, &cfg.token, &tok) == Auth::Allow {
        return true;
    }
    std::thread::sleep(Duration::from_millis(300)); // guessing is slow
    c.err(401, "token required", "WWW-Authenticate: Bearer\r\n");
    false
}

fn need_json(rq: &Request) -> bool {
    rq.hdr("content-type")
        .to_ascii_lowercase()
        .starts_with("application/json")
}

/// A flat JSON object (no nested objects or arrays); None when not one.
pub fn flat_json(body: &[u8]) -> Option<Map<String, Value>> {
    if body.iter().all(u8::is_ascii_whitespace) {
        return Some(Map::new());
    }
    match serde_json::from_slice::<Value>(body).ok()? {
        Value::Object(m) if m.values().all(|v| !v.is_object() && !v.is_array()) => Some(m),
        _ => None,
    }
}

const PAGE_CSP: &str = "Content-Security-Policy: default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self' ws: wss:; img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'\r\nReferrer-Policy: no-referrer\r\n";
const APP_CSP: &str = "Content-Security-Policy: default-src 'self'; connect-src 'self'; img-src 'self' data: blob:; media-src 'self' blob:; style-src 'self' 'unsafe-inline'; script-src 'self'; worker-src 'self' blob:; object-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'self'\r\n";

fn route(c: &mut Conn<'_>, rq: &Request, cfg: &ApiConfig) {
    let p = rq.path.as_str();
    let sh = c.sh;
    if p == "/mcp" || p == "/mcp/" {
        if !matches!(rq.method.as_str(), "POST" | "GET" | "DELETE") {
            c.err(405, "method not allowed", "Allow: POST, GET, DELETE\r\n");
            return;
        }
        if rq.method == "POST" && !need_json(rq) {
            c.err(415, "Content-Type: application/json required", "");
            return;
        }
        let Some(m) = sh.opt.mcp.clone() else {
            c.err(404, "no MCP server in this program", "");
            return;
        };
        let (code, out) = m.handle_http(&rq.method, &String::from_utf8_lossy(&rq.body));
        match code {
            405 => c.err(
                405,
                if out.is_empty() { "use POST" } else { &out },
                "Allow: POST\r\n",
            ),
            c4 if c4 >= 400 && out.is_empty() => c.err(c4, "failed", ""),
            _ => c.ok(code, &out),
        }
        return;
    }
    if cfg.mcp_only {
        c.err(404, "this port carries only /mcp", "");
        return;
    }
    if rq.method != "GET" && rq.method != "POST" {
        c.err(405, "method not allowed", "Allow: GET, POST\r\n");
        return;
    }
    if p == "/app" || p.starts_with("/app/") {
        serve_app(c, rq);
        return;
    }
    let pr = policy::parse_route(&rq.method, p);
    if pr.status == 405 {
        c.err(405, &pr.msg, &format!("Allow: {}\r\n", pr.allow));
        return;
    }
    if pr.status != 200 && pr.status != 404 {
        c.err(pr.status, &pr.msg, "");
        return;
    }
    if pr.status == 404 && pr.msg != "no such endpoint" {
        c.err(404, &pr.msg, "");
        return;
    }
    let b = &sh.bridge;
    let get = rq.method == "GET";
    match pr.ep {
        Ep::Page => match &sh.opt.page {
            Some(page) => {
                let r = response(200, page.as_bytes(), "text/html; charset=utf-8", PAGE_CSP);
                c.send(&r);
            }
            None => c.err(404, "no web page in this program", ""),
        },
        Ep::Index => {
            let list: Vec<String> = policy::endpoint_list()
                .iter()
                .map(|e| policy::json_string(e))
                .collect();
            c.ok(
                200,
                &format!(
                    "{{\"name\":\"OnAir remote API\",\"version\":1,\"endpoints\":[{}]}}",
                    list.join(",")
                ),
            );
        }
        Ep::Status => c.ok(200, &b.status_json()),
        Ep::Devices => c.ok(200, &b.devices_json()),
        Ep::Modes => c.ok(200, &crate::bridge::modes_json()),
        Ep::Telemetry => {
            let mut seq = 0;
            c.ok(200, &b.telemetry_json(&mut seq));
        }
        Ep::Spectrum => {
            let bins = rq
                .query_param("bins")
                .and_then(|v| v.trim().parse::<i64>().ok())
                .map_or(1024, |v| v.clamp(16, 4096) as usize);
            let mut seq = 0;
            c.ok(200, &b.spectrum_json(bins, &mut seq));
        }
        Ep::Audio => c.ok(200, &b.audio_json()),
        Ep::Metrics => {
            let t = policy::metrics_text(&b.metrics());
            let r = response(
                200,
                t.as_bytes(),
                "text/plain; version=0.0.4; charset=utf-8",
                "",
            );
            c.send(&r);
        }
        Ep::Events => {
            let since = rq.query_param("since").unwrap_or_default();
            let max = rq.query_param("max").unwrap_or_default();
            let mut cur = u64::MAX;
            if !since.is_empty() {
                if since.len() > 18 || !since.bytes().all(|x| x.is_ascii_digit()) {
                    c.err(400, "since must be a number", "");
                    return;
                }
                cur = since.parse().unwrap_or(u64::MAX);
            }
            let max = if max.is_empty() {
                100
            } else {
                max.trim().parse::<i64>().unwrap_or(1).clamp(1, 500) as usize
            };
            let mut lines = Vec::new();
            let gap = b.events_since(&mut cur, max, &mut lines);
            c.ok(
                200,
                &format!(
                    "{{\"gap\":{gap},\"next\":{cur},\"events\":[{}]}}",
                    lines.join(",")
                ),
            );
        }
        Ep::Ws => c.err(426, "WebSocket upgrade required", "Upgrade: websocket\r\n"),
        Ep::Memories | Ep::Sessions | Ep::Scheduler | Ep::Recording | Ep::Rotator => {
            c.err(501, "not available in this program", "")
        }
        Ep::TxStatus => c.err(501, "no transmitter in this program", ""),
        Ep::Extra => extra(c, rq),
        Ep::None => c.err(404, "no such endpoint", ""),
        _ if get => c.err(405, "use POST", "Allow: POST\r\n"),
        ep => post(c, rq, ep),
    }
}

fn extra(c: &mut Conn<'_>, rq: &Request) {
    let mut body = Map::new();
    if rq.method == "POST" {
        if !need_json(rq) {
            c.err(415, "Content-Type: application/json required", "");
            return;
        }
        match flat_json(&rq.body) {
            Some(m) => body = m,
            None => {
                c.err(400, "body must be a flat JSON object", "");
                return;
            }
        }
    }
    let r =
        c.sh.opt
            .extra
            .as_ref()
            .and_then(|x| x.handle(&rq.method, &rq.path, &body));
    match r {
        None => c.err(404, "no such endpoint", ""),
        Some((code, t)) if code >= 400 => c.err(code, &t, ""),
        Some((code, t)) => c.ok(code, &t),
    }
}

fn post(c: &mut Conn<'_>, rq: &Request, ep: Ep) {
    if !need_json(rq) {
        c.err(415, "Content-Type: application/json required", "");
        return;
    }
    let Some(j) = flat_json(&rq.body) else {
        c.err(400, "body must be a flat JSON object", "");
        return;
    };
    let num = |k: &str| j.get(k).and_then(Value::as_f64).filter(|v| v.is_finite());
    let b = c.sh.bridge.clone();
    let r: Result<(), String> = match ep {
        Ep::Start => match j.get("device") {
            None => b.control(Control::Start(None)),
            Some(_) => match num("device") {
                Some(v) if (0.0..=1000.0).contains(&v) && v == v.floor() => {
                    if (v as usize) < b.devices().len() {
                        b.control(Control::Start(Some(v as usize)))
                    } else {
                        Err("no such device (see /api/v1/devices)".into())
                    }
                }
                _ => Err("device must be a whole number >= 0".into()),
            },
        },
        Ep::Stop => b.control(Control::Stop),
        Ep::Mode => {
            if let Some(id) = j.get("id").and_then(Value::as_str) {
                b.set_mode(id).map(|_| ())
            } else {
                match num("family") {
                    Some(v) if v >= 0.0 && v == v.floor() && v <= 100_000.0 => {
                        b.set_mode(&format!("{}", v as u64)).map(|_| ())
                    }
                    _ => Err("family must be a whole number (see /api/v1/modes)".into()),
                }
            }
        }
        Ep::Frequency => match num("hz").or_else(|| num("mhz").map(|m| m * 1e6)) {
            Some(hz) => b.set_frequency(hz),
            None => Err("give hz or mhz".into()),
        },
        Ep::Gain => match num("db") {
            Some(v) if (-100.0..=200.0).contains(&v) => b.control(Control::Gain(Some(v as f32))),
            _ => Err("db must be a number".into()),
        },
        Ep::AutoGain | Ep::Mute => match j.get("on").and_then(Value::as_bool) {
            None => Err("give \"on\": true or false".into()),
            Some(on) if ep == Ep::Mute => b.control(Control::Mute(on)),
            Some(true) => b.control(Control::Gain(None)),
            Some(false) => {
                let g = b.metrics().gain_db as f32;
                b.control(Control::Gain(Some(g)))
            }
        },
        Ep::Volume => match num("level") {
            Some(v) if (0.0..=1.0).contains(&v) => b.control(Control::Volume(v as f32)),
            _ => Err("level must be a number from 0 to 1".into()),
        },
        Ep::SampleRate => Err("the sample rate follows the mode in this program".into()),
        Ep::Bandwidth | Ep::CaptureBandwidth | Ep::Squelch => {
            Err("not supported by this receiver: use its settings (POST /api/v1/x/param)".into())
        }
        Ep::RecordStart | Ep::RecordStop => {
            Err("recording is not available in this program".into())
        }
        Ep::RotatorGoto | Ep::RotatorStop | Ep::RotatorPark => {
            Err("no rotator in this program".into())
        }
        Ep::TxStart | Ep::TxStop => {
            c.err(501, "no transmitter in this program", "");
            return;
        }
        _ => Err("no such endpoint".into()),
    };
    match r {
        Ok(()) => c.ok(200, "{\"ok\":true}"),
        Err(e) => c.err(400, if e.is_empty() { "failed" } else { &e }, ""),
    }
}

// ------------------------------------------------------------------ static files

/// The content type of a file name.
pub fn content_type(p: &Path) -> &'static str {
    match p.extension().and_then(|e| e.to_str()).unwrap_or("") {
        "html" | "htm" => "text/html; charset=utf-8",
        "js" | "mjs" => "text/javascript; charset=utf-8",
        "css" => "text/css; charset=utf-8",
        "json" => "application/json",
        "svg" => "image/svg+xml",
        "png" => "image/png",
        "ico" => "image/x-icon",
        "woff2" => "font/woff2",
        "wasm" => "application/wasm",
        "txt" | "md" => "text/plain; charset=utf-8",
        _ => "application/octet-stream",
    }
}

/// The file under `root` for a URL path, or None when the path leaves the
/// folder, names a hidden file or does not exist.
pub fn static_path(root: &Path, sub: &str) -> Option<PathBuf> {
    let mut p = root.to_path_buf();
    for seg in sub.split('/').filter(|s| !s.is_empty()) {
        if seg.starts_with('.')
            || seg.contains('\\')
            || seg.contains(':')
            || seg.bytes().any(|b| b < 0x20 || b == b'%')
        {
            return None;
        }
        p.push(seg);
    }
    let canon = p.canonicalize().ok()?;
    let root = root.canonicalize().ok()?;
    (canon.starts_with(&root) && canon.is_file()).then_some(canon)
}

fn serve_app(c: &mut Conn<'_>, rq: &Request) {
    if rq.path == "/app" {
        let r = response(302, b"", "text/plain", "Location: /app/\r\n");
        c.send(&r);
        return;
    }
    if rq.method != "GET" {
        c.err(405, "GET only", "Allow: GET\r\n");
        return;
    }
    let mut sub = rq.path[4..].to_owned();
    if sub.is_empty() || sub == "/" {
        sub = "/index.html".into();
    }
    if sub.starts_with("/v1/") {
        c.err(
            501,
            "the browser app's API (/app/v1/) is not available in this program",
            "",
        );
        return;
    }
    let Some(root) = c.sh.opt.app_root.clone() else {
        c.err(404, "the browser app's files are not set (--app-root)", "");
        return;
    };
    let Some(p) = static_path(&root, &sub) else {
        c.err(404, "not found", "");
        return;
    };
    match std::fs::metadata(&p) {
        Ok(m) if m.len() <= 8 << 20 => {}
        _ => {
            c.err(404, "not found", "");
            return;
        }
    }
    match std::fs::read(&p) {
        Ok(data) => {
            let r = response(200, &data, content_type(&p), APP_CSP);
            c.send(&r);
        }
        Err(_) => c.err(404, "not found", ""),
    }
}

// ------------------------------------------------------------------ WebSocket

fn ws_frame(op: u8, payload: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; onair_net::ws::frame_len(payload.len())];
    let n = onair_net::ws::frame(op, payload, &mut out);
    out.truncate(n.min(out.len()));
    out
}

struct WsGuard<'a>(&'a AtomicUsize);
impl Drop for WsGuard<'_> {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::AcqRel);
    }
}

struct AudioGuard<'a>(&'a Bridge, Option<u64>);
impl Drop for AudioGuard<'_> {
    fn drop(&mut self) {
        if let Some(id) = self.1 {
            self.0.audio.close(id);
        }
    }
}

/// Telemetry (and the spectrum, messages and audio when asked for) pushed as
/// frames; the client sends flat JSON such as `{"spectrum":true,"bins":512}`.
fn serve_ws(c: &mut Conn<'_>, rq: &Request, quit: &AtomicBool) {
    let key = rq.hdr("sec-websocket-key").to_owned();
    if !rq.hdr("upgrade").eq_ignore_ascii_case("websocket")
        || !rq
            .hdr("connection")
            .to_ascii_lowercase()
            .contains("upgrade")
        || rq.hdr("sec-websocket-version") != "13"
        || key.len() != 24
    {
        c.err(
            400,
            "not a WebSocket handshake (needs Upgrade, Connection, Sec-WebSocket-Version: 13 and a key)",
            "",
        );
        return;
    }
    let sh = c.sh;
    if sh.ws.fetch_add(1, Ordering::AcqRel) >= MAX_WS {
        sh.ws.fetch_sub(1, Ordering::AcqRel);
        sh.rejected.fetch_add(1, Ordering::Relaxed);
        let r = response(
            503,
            b"{\"error\":\"too many WebSocket clients\"}",
            "application/json",
            "",
        );
        c.send(&r);
        return;
    }
    let _g = WsGuard(&sh.ws);
    let mut acc = [0u8; 28];
    onair_net::hash::ws_accept_key(key.as_bytes(), &mut acc);
    let hs = format!(
        "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {}\r\n\r\n",
        String::from_utf8_lossy(&acc)
    );
    if !c.send(hs.as_bytes()) {
        return;
    }
    let b = sh.bridge.clone();
    let mut audio = AudioGuard(&b, None);
    let (mut want_tel, mut want_spec, mut bin_spec, mut want_ev) = (true, false, false, false);
    let (mut bins, mut fps, mut slow) = (512usize, 5u64, 1u64);
    let (mut tel_seq, mut spec_seq, mut ev_cur) = (u64::MAX, u64::MAX, u64::MAX);
    let long_ago = Instant::now() - Duration::from_secs(1);
    let (mut last_tel, mut last_spec) = (long_ago, long_ago);
    let mut inbuf: Vec<u8> = Vec::new();
    let mut payload = vec![0u8; onair_net::ws::MAX_CLIENT_FRAME];
    let mut rb = [0u8; 1024];
    let close_with = |s: &mut TcpStream, code: u16| {
        let _ = s.write_all(&ws_frame(8, &code.to_be_bytes()));
    };
    while !quit.load(Ordering::Relaxed) {
        let wait = if audio.1.is_some() { 15 } else { 50 };
        let _ = c.s.set_read_timeout(Some(Duration::from_millis(wait)));
        match c.s.read(&mut rb) {
            Ok(0) => return,
            Ok(n) => {
                inbuf.extend_from_slice(&rb[..n]);
                if inbuf.len() > 2 * (onair_net::ws::MAX_CLIENT_FRAME + 16) {
                    close_with(&mut c.s, 1009);
                    return;
                }
            }
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) => {}
            Err(_) => return,
        }
        while inbuf.len() >= 2 {
            match onair_net::ws::parse_client(&inbuf, &mut payload) {
                onair_net::ws::Client::Need => break,
                onair_net::ws::Client::Close(code) => {
                    close_with(&mut c.s, code);
                    return;
                }
                onair_net::ws::Client::Frame { used, op, len, .. } => {
                    inbuf.drain(..used);
                    let pl = &payload[..len];
                    match op {
                        8 => {
                            close_with(&mut c.s, 1000);
                            return;
                        }
                        9 => {
                            if !c.send(&ws_frame(10, &pl[..pl.len().min(125)])) {
                                return;
                            }
                            continue;
                        }
                        10 => continue,
                        _ => {}
                    }
                    let parsed = if pl.trim_ascii().is_empty() {
                        None
                    } else {
                        flat_json(pl)
                    };
                    let Some(j) = parsed else {
                        let e = "{\"type\":\"error\",\"error\":\"send a flat JSON object like {\\\"spectrum\\\":true}\"}";
                        if !c.send(&ws_frame(1, e.as_bytes())) {
                            return;
                        }
                        continue;
                    };
                    let flag = |k: &str| j.get(k).and_then(Value::as_bool);
                    let n = |k: &str| j.get(k).and_then(Value::as_f64).filter(|v| v.is_finite());
                    if let Some(v) = flag("telemetry") {
                        want_tel = v;
                    }
                    if let Some(v) = flag("spectrum") {
                        want_spec = v;
                    }
                    if let Some(v) = n("bins") {
                        bins = v.clamp(16.0, 2048.0) as usize;
                    }
                    if let Some(v) = n("fps") {
                        fps = v.clamp(1.0, 30.0) as u64;
                    }
                    if let Some(v) = j.get("fmt").and_then(Value::as_str) {
                        bin_spec = v == "u8";
                    }
                    if let Some(v) = flag("events") {
                        want_ev = v;
                        ev_cur = u64::MAX;
                        b.events_since(&mut ev_cur, 0, &mut Vec::new());
                    }
                    if let Some(on) = flag("audio") {
                        if let Some(id) = audio.1.take() {
                            b.audio.close(id);
                        }
                        if on {
                            let rate =
                                n("arate").map_or(16000, |v| v.clamp(8000.0, 48000.0) as u32);
                            audio.1 = b.audio.open(rate);
                            if audio.1.is_none() {
                                let e =
                                    "{\"type\":\"error\",\"error\":\"too many audio listeners\"}";
                                if !c.send(&ws_frame(1, e.as_bytes())) {
                                    return;
                                }
                            }
                        }
                    }
                    slow = 1;
                    tel_seq = u64::MAX;
                    spec_seq = u64::MAX;
                    last_tel = long_ago;
                    last_spec = long_ago;
                    let sub = format!(
                        "{{\"type\":\"subscribed\",\"telemetry\":{want_tel},\"spectrum\":{want_spec},\"bins\":{bins},\"fps\":{fps},\"events\":{want_ev},\"audio\":{}}}",
                        audio.1.is_some()
                    );
                    if !c.send(&ws_frame(1, sub.as_bytes())) {
                        return;
                    }
                }
            }
        }
        let now = Instant::now();
        if want_tel && now - last_tel >= Duration::from_millis(100) {
            let mut sq = 0;
            let j = b.telemetry_json(&mut sq);
            if sq != tel_seq {
                tel_seq = sq;
                last_tel = now;
                let f = format!("{{\"type\":\"telemetry\",\"data\":{j}}}");
                if !c.send(&ws_frame(1, f.as_bytes())) {
                    return;
                }
            }
        }
        let interval_ms = (1000 / fps * slow).min(2000);
        if want_spec && now - last_spec >= Duration::from_millis(interval_ms) {
            let mut sq = 0;
            let frame = match bin_spec.then(|| b.spectrum_binary(bins, &mut sq)).flatten() {
                Some(bytes) => ws_frame(2, &bytes),
                None => {
                    let j = b.spectrum_json(bins, &mut sq);
                    ws_frame(
                        1,
                        format!("{{\"type\":\"spectrum\",\"data\":{j}}}").as_bytes(),
                    )
                }
            };
            if sq != spec_seq {
                spec_seq = sq;
                last_spec = now;
                let t1 = Instant::now();
                if !c.send(&frame) {
                    return;
                }
                // a send that took a big part of the interval: the link is
                // slow, so frames come less often until it keeps up again
                let us = t1.elapsed().as_micros() as u64;
                let interval = 1_000_000 / fps * slow;
                if us > interval / 2 && slow < 16 {
                    slow *= 2;
                } else if us < interval / 16 && slow > 1 {
                    slow -= 1;
                }
            }
        }
        if want_ev {
            let mut lines = Vec::new();
            if b.events_since(&mut ev_cur, 20, &mut lines)
                && !c.send(&ws_frame(1, b"{\"type\":\"gap\"}"))
            {
                return;
            }
            for l in lines {
                let f = format!("{{\"type\":\"event\",\"data\":{l}}}");
                if !c.send(&ws_frame(1, f.as_bytes())) {
                    return;
                }
            }
        }
        if let Some(id) = audio.1 {
            match b.audio.read(id) {
                None => audio.1 = None,
                Some(pcm) if !pcm.is_empty() => {
                    let mut p = Vec::with_capacity(pcm.len() + 1);
                    p.push(2u8); // [0x02] then 16-bit little-endian mono samples
                    p.extend_from_slice(&pcm);
                    if !c.send(&ws_frame(2, &p)) {
                        return;
                    }
                }
                Some(_) => {}
            }
        }
    }
}

#[cfg(test)]
mod tests;
