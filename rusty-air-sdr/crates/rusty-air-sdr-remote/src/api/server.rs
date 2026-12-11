// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

impl Conn<'_> {
    pub(super) fn send(&mut self, bytes: &[u8]) -> bool {
        self.s.write_all(bytes).is_ok()
    }
    pub(super) fn ok(&mut self, code: u16, body: &str) {
        let r = response(code, body.as_bytes(), "application/json", "");
        self.send(&r);
    }
    pub(super) fn err(&mut self, code: u16, msg: &str, extra: &str) {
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
    let n = rusty_air_sdr_net::url::host_only_len(h.as_bytes());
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
        && !rusty_air_sdr_net::url::loopback_name(host_only(host).to_ascii_lowercase().as_bytes())
    {
        c.err(403, "Host must be a loopback name", "");
        return false;
    }
    if policy::query_has_token(&rq.query) {
        c.err(
            400,
            "a token in the address is refused (addresses are kept in histories and logs): \
             send the header Authorization: Bearer <token>",
            "",
        );
        return false;
    }
    // The pages are static files with no data of the receiver, and a browser cannot send a header when it
    // opens a page: they need no token. The page then sends the token with every request of the API.
    let p = rq.path.as_str();
    let page = rq.method == "GET"
        && (p == "/" || p == "/app" || (p.starts_with("/app/") && !p.starts_with("/app/v1/")));
    if page && !cfg.mcp_only {
        return true;
    }
    // only the WebSocket may give the token in its subprotocol list
    let ws = if p == "/api/v1/ws" {
        rq.hdr("sec-websocket-protocol")
    } else {
        ""
    };
    let tok = policy::extract_token(rq.hdr("authorization"), ws);
    if policy::authorise(rq.loopback, cfg.require_token_local, &cfg.token, &tok) == Auth::Allow {
        return true;
    }
    std::thread::sleep(Duration::from_millis(300)); // guessing is slow
    c.err(401, "token required", "WWW-Authenticate: Bearer\r\n");
    false
}

pub(super) fn need_json(rq: &Request) -> bool {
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
                    "{{\"name\":\"RustyAirSDR remote API\",\"version\":1,\"endpoints\":[{}]}}",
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
