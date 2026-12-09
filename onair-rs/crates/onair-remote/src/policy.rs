// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The pure rules of the remote-control API (C++ `core/src/net/api_policy.cpp`):
//! the token, the rate limit, the routes and the refusal list, the message
//! lines and their ring, the Prometheus text and the rigctl commands.

use std::collections::{HashMap, VecDeque};

pub const API_VERSION: u32 = 1;
pub const MAX_HEADER_BYTES: usize = 8192;
pub const MAX_BODY_BYTES: usize = 4096;
pub const MAX_PATH_BYTES: usize = 512;
pub const MIN_TOKEN_LEN: usize = 16;
/// Longest message line sent in one UDP datagram.
pub const MAX_UDP_LINE: usize = 1400;
pub const MAX_RIGCTL_LINE: usize = 256;

// ------------------------------------------------------------------ token

/// A token is usable when it has 16 to 256 printable characters and no space.
pub fn token_usable(t: &str) -> bool {
    (MIN_TOKEN_LEN..=256).contains(&t.len()) && t.bytes().all(|c| c > 32 && c < 127)
}

/// Constant-time comparison (always 256 steps). Texts over 256 bytes are never equal.
pub fn token_equal(a: &str, b: &str) -> bool {
    let (a, b) = (a.as_bytes(), b.as_bytes());
    let mut diff = u32::from(a.len() != b.len());
    for i in 0..256 {
        let x = a.get(i).copied().unwrap_or(0);
        let y = b.get(i).copied().unwrap_or(0);
        diff |= u32::from(x ^ y);
    }
    if a.len() > 256 || b.len() > 256 {
        diff |= 1;
    }
    diff == 0
}

/// The token of a request: `Authorization: Bearer <t>`, else `?token=<t>`.
pub fn extract_token(auth: &str, query: &str) -> String {
    if auth.len() > 7 && auth.is_char_boundary(7) && auth[..7].eq_ignore_ascii_case("bearer ") {
        return auth[7..]
            .trim_start_matches(' ')
            .trim_end_matches([' ', '\r', '\t'])
            .to_owned();
    }
    for kv in query.split('&') {
        if let Some(v) = kv.strip_prefix("token=") {
            return v.to_owned();
        }
    }
    String::new()
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Auth {
    Allow,
    NeedToken,
    NoTokenConfigured,
}

/// May this request go on? A loopback peer needs the token only when
/// `require_local` is set; every other peer always needs it.
pub fn authorise(loopback: bool, require_local: bool, expected: &str, provided: &str) -> Auth {
    if loopback && !require_local {
        return Auth::Allow;
    }
    if !token_usable(expected) {
        return Auth::NoTokenConfigured;
    }
    if token_equal(provided, expected) {
        Auth::Allow
    } else {
        Auth::NeedToken
    }
}

/// A new random token: 24 hexadecimal characters from the system's random
/// state (std's `RandomState` is seeded from the operating system).
pub fn new_token() -> String {
    use std::hash::{BuildHasher, Hasher};
    let mut s = String::with_capacity(24);
    while s.len() < 24 {
        let mut h = std::collections::hash_map::RandomState::new().build_hasher();
        h.write_u128(
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_nanos())
                .unwrap_or(0),
        );
        s.push_str(&format!("{:016x}", h.finish()));
    }
    s.truncate(24);
    s
}

// ------------------------------------------------------------------ rate limit

/// A token bucket per key (address), with a bounded number of keys.
#[derive(Debug, Clone)]
pub struct RateLimiter {
    rate: f64,
    burst: f64,
    max_keys: usize,
    b: HashMap<String, (f64, f64)>, // tokens, time
}

impl RateLimiter {
    pub fn new(rate: f64, burst: f64) -> RateLimiter {
        RateLimiter::with_keys(rate, burst, 4096)
    }

    pub fn with_keys(rate: f64, burst: f64, max_keys: usize) -> RateLimiter {
        RateLimiter {
            rate: rate.max(0.0),
            burst: burst.max(1.0),
            max_keys: max_keys.max(1),
            b: HashMap::new(),
        }
    }

    /// True when one more request from `key` at time `now` (seconds) is allowed.
    pub fn allow(&mut self, key: &str, now: f64) -> bool {
        if !self.b.contains_key(key) {
            if self.b.len() >= self.max_keys {
                // forget the key that has been quiet the longest
                if let Some(old) = self
                    .b
                    .iter()
                    .min_by(|x, y| x.1.1.total_cmp(&y.1.1))
                    .map(|(k, _)| k.clone())
                {
                    self.b.remove(&old);
                }
            }
            self.b.insert(key.to_owned(), (self.burst, now));
        }
        let (rate, burst) = (self.rate, self.burst);
        let Some(e) = self.b.get_mut(key) else {
            return false;
        };
        let dt = (now - e.1).max(0.0);
        e.0 = (e.0 + dt * rate).min(burst);
        e.1 = now;
        if e.0 >= 1.0 {
            e.0 -= 1.0;
            true
        } else {
            false
        }
    }

    /// Seconds until `key` may send again (0 when it may now).
    pub fn retry_after(&self, key: &str, now: f64) -> f64 {
        match self.b.get(key) {
            Some(&(tok, t)) if self.rate > 0.0 => {
                let tok = (tok + (now - t).max(0.0) * self.rate).min(self.burst);
                if tok >= 1.0 {
                    0.0
                } else {
                    (1.0 - tok) / self.rate
                }
            }
            _ => 0.0,
        }
    }

    pub fn keys(&self) -> usize {
        self.b.len()
    }
}

// ------------------------------------------------------------------ routes

/// The endpoints of the API.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ep {
    None,
    Page,
    Index,
    Extra,
    Status,
    Devices,
    Modes,
    Telemetry,
    Spectrum,
    Rotator,
    Ws,
    Events,
    Memories,
    Sessions,
    Scheduler,
    Audio,
    Recording,
    Metrics,
    Start,
    Stop,
    Mode,
    Frequency,
    SampleRate,
    Gain,
    AutoGain,
    Bandwidth,
    CaptureBandwidth,
    Squelch,
    Volume,
    Mute,
    RecordStart,
    RecordStop,
    RotatorGoto,
    RotatorStop,
    RotatorPark,
    TxStatus,
    TxStart,
    TxStop,
}

const ROWS: &[(&str, Ep, bool)] = &[
    ("/api/v1/status", Ep::Status, false),
    ("/api/v1/devices", Ep::Devices, false),
    ("/api/v1/modes", Ep::Modes, false),
    ("/api/v1/telemetry", Ep::Telemetry, false),
    ("/api/v1/spectrum", Ep::Spectrum, false),
    ("/api/v1/rotator", Ep::Rotator, false),
    ("/api/v1/ws", Ep::Ws, false),
    ("/api/v1/events", Ep::Events, false),
    ("/api/v1/memories", Ep::Memories, false),
    ("/api/v1/sessions", Ep::Sessions, false),
    ("/api/v1/scheduler", Ep::Scheduler, false),
    ("/api/v1/audio", Ep::Audio, false),
    ("/api/v1/recording", Ep::Recording, false),
    ("/api/v1/metrics", Ep::Metrics, false),
    ("/api/v1/start", Ep::Start, true),
    ("/api/v1/stop", Ep::Stop, true),
    ("/api/v1/mode", Ep::Mode, true),
    ("/api/v1/frequency", Ep::Frequency, true),
    ("/api/v1/samplerate", Ep::SampleRate, true),
    ("/api/v1/gain", Ep::Gain, true),
    ("/api/v1/autogain", Ep::AutoGain, true),
    ("/api/v1/bandwidth", Ep::Bandwidth, true),
    ("/api/v1/capture_bandwidth", Ep::CaptureBandwidth, true),
    ("/api/v1/squelch", Ep::Squelch, true),
    ("/api/v1/volume", Ep::Volume, true),
    ("/api/v1/mute", Ep::Mute, true),
    ("/api/v1/recording/start", Ep::RecordStart, true),
    ("/api/v1/recording/stop", Ep::RecordStop, true),
    ("/api/v1/rotator/goto", Ep::RotatorGoto, true),
    ("/api/v1/rotator/stop", Ep::RotatorStop, true),
    ("/api/v1/tx", Ep::TxStatus, false),
    ("/api/v1/tx/start", Ep::TxStart, true),
    ("/api/v1/tx/stop", Ep::TxStop, true),
    ("/api/v1/rotator/park", Ep::RotatorPark, true),
];

/// A parsed route: the endpoint and the HTTP status the path and the method
/// give (200, or an error with `msg`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Route {
    pub ep: Ep,
    pub status: u16,
    pub msg: String,
    /// The methods the endpoint takes ("GET", "POST", "GET, POST").
    pub allow: &'static str,
    pub post: bool,
}

/// True when a path names a key, a credential, a setting or the like: the API
/// has none of these, and refuses such a path with 403.
pub fn path_refused(path: &str) -> bool {
    const EXACT: &[&str] = &[
        "key",
        "keys",
        "credential",
        "credentials",
        "secret",
        "secrets",
        "password",
        "passwords",
        "passwd",
        "token",
        "tokens",
        "security",
        "encrypt",
        "decrypt",
        "cipher",
        "auth",
        "login",
        "admin",
        "config",
        "settings",
    ];
    const CONTAINS: &[&str] = &[
        "credential",
        "password",
        "secret",
        "decrypt",
        "encrypt",
        "security",
        "key",
    ];
    path.split('/').any(|seg| {
        let seg = seg.to_ascii_lowercase();
        CONTAINS.iter().any(|c| seg.contains(c))
            || seg.split(['-', '_', '.']).any(|p| EXACT.contains(&p))
    })
}

/// The route of a request (malformed paths, the refusal list, unknown API
/// versions and wrong methods give an error status).
pub fn parse_route(method: &str, path: &str) -> Route {
    let mut r = Route {
        ep: Ep::None,
        status: 404,
        msg: String::new(),
        allow: "",
        post: false,
    };
    let fail = |mut r: Route, st: u16, m: &str| {
        r.status = st;
        r.msg = m.to_owned();
        r
    };
    if !path.starts_with('/') {
        return fail(r, 400, "bad path");
    }
    if path.len() > MAX_PATH_BYTES {
        return fail(r, 400, "path too long");
    }
    if path
        .bytes()
        .any(|c| c < 33 || c == 127 || c == b'\\' || c == b'%' || c >= 128)
    {
        return fail(r, 400, "bad character in the path");
    }
    if path.contains("//") || path.contains("/./") || path.contains("/..") {
        return fail(r, 400, "bad path");
    }
    if path == "/" || path == "/index.html" {
        r.ep = Ep::Page;
        r.allow = "GET";
        if method == "GET" {
            r.status = 200;
            return r;
        }
        return fail(r, 404, "no such endpoint");
    }
    if path_refused(path) {
        return fail(r, 403, "this program's API has nothing of that kind");
    }
    if let Some(rest) = path.strip_prefix("/api/v")
        && !rest.is_empty()
    {
        let ver = rest.split('/').next().unwrap_or("");
        if ver != "1" {
            return fail(
                r,
                404,
                "unsupported API version (this server speaks v1: /api/v1/)",
            );
        }
    }
    let verb = |mut r: Route, post: bool| {
        r.post = post;
        r.allow = if post { "POST" } else { "GET" };
        if method != r.allow {
            r.status = 405;
            r.msg = if post { "use POST" } else { "use GET" }.to_owned();
        } else {
            r.status = 200;
        }
        r
    };
    if path == "/api/v1" || path == "/api/v1/" {
        r.ep = Ep::Index;
        return verb(r, false);
    }
    if path.len() > 10 && path.starts_with("/api/v1/x/") {
        r.ep = Ep::Extra;
        r.allow = "GET, POST";
        r.post = method == "POST";
        if method == "GET" || method == "POST" {
            r.status = 200;
            return r;
        }
        return fail(r, 405, "use GET or POST");
    }
    if let Some(&(_, ep, post)) = ROWS.iter().find(|row| row.0 == path) {
        r.ep = ep;
        return verb(r, post);
    }
    fail(r, 404, "no such endpoint")
}

/// "GET /api/v1/status", ... for the index answer.
pub fn endpoint_list() -> Vec<String> {
    ROWS.iter()
        .map(|(p, _, post)| format!("{} {p}", if *post { "POST" } else { "GET" }))
        .collect()
}

// ------------------------------------------------------------------ JSON text

/// A JSON string literal (with the quotes).
pub fn json_string(s: &str) -> String {
    let mut o = String::with_capacity(s.len() + 2);
    o.push('"');
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            '\r' => o.push_str("\\r"),
            '\t' => o.push_str("\\t"),
            c if (c as u32) < 0x20 => o.push_str(&format!("\\u{:04x}", c as u32)),
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

/// A JSON number: whole numbers without a point, `null` when not finite.
pub fn json_num(v: f64) -> String {
    if !v.is_finite() {
        "null".into()
    } else if v.abs() < 1e15 && v == v.floor() {
        format!("{v:.0}")
    } else {
        // shortest text that reads back the same
        format!("{v}")
    }
}

// ------------------------------------------------------------------ message lines

/// One decoded message as the API, the UDP output and the feeds see it.
#[derive(Debug, Clone, PartialEq)]
pub struct Event {
    /// Automation type, "<mode id>.decode".
    pub kind: String,
    /// Seconds since 1970.
    pub time: f64,
    /// The mode's name ("AIS").
    pub mode: String,
    pub mode_id: String,
    pub freq_hz: f64,
    pub summary: String,
    pub fields: Vec<(String, String)>,
    pub position: Option<(f64, f64)>,
}

impl Event {
    /// The event of a decode heard on `freq_hz`.
    pub fn from_decode(d: &onair_core::Decode, freq_hz: f64) -> Event {
        let time = d
            .time
            .duration_since(std::time::UNIX_EPOCH)
            .map(|t| t.as_secs_f64())
            .unwrap_or(0.0);
        Event {
            kind: format!("{}.decode", d.mode.0),
            time,
            mode: onair_modes::registry::name(d.mode).to_owned(),
            mode_id: d.mode.0.to_owned(),
            freq_hz,
            summary: d.summary.clone(),
            fields: d.fields.clone(),
            position: d.position,
        }
    }

    /// The value of a field.
    pub fn field(&self, k: &str) -> Option<&str> {
        self.fields
            .iter()
            .find(|(a, _)| a == k)
            .map(|(_, v)| v.as_str())
    }

    /// The identity of the sender (the first of the usual fields that is set).
    pub fn ident(&self) -> String {
        const KEYS: &[&str] = &[
            "source",
            "icao",
            "hex",
            "mmsi",
            "callsign",
            "call",
            "id",
            "serial",
            "address",
            "src",
            "from",
            "mac",
            "name",
            "flight",
            "ric",
            "tail",
            "reg",
            "registration",
            "station",
        ];
        KEYS.iter()
            .filter_map(|k| self.field(k))
            .find(|v| !v.is_empty())
            .unwrap_or("")
            .to_owned()
    }
}

/// The JSON line of a message (`docs/REMOTE-API.md`). A line longer than
/// `max_bytes` (when not 0) is sent without fields and with `"truncated":true`.
pub fn event_line(e: &Event, seq: u64, max_bytes: usize) -> String {
    let mut head = format!("{{\"v\":{API_VERSION}");
    if seq != 0 {
        head += &format!(",\"seq\":{seq}");
    }
    head += &format!(
        ",\"type\":{},\"time\":{},\"mode\":{},\"freqHz\":{}",
        json_string(&e.kind),
        json_time(e.time),
        json_string(&e.mode),
        json_num(e.freq_hz)
    );
    let mut fields = String::from(",\"fields\":{");
    fields += &format!("\"summary\":{}", json_string(&e.summary));
    for (k, v) in &e.fields {
        fields += &format!(",{}:{}", json_string(k), json_string(v));
    }
    if let Some((lat, lon)) = e.position {
        fields += &format!(",\"lat\":{},\"lon\":{}", json_num(lat), json_num(lon));
    }
    fields.push('}');
    let full = format!("{head}{fields}}}");
    if max_bytes == 0 || full.len() <= max_bytes {
        return full;
    }
    let cut = format!("{head},\"truncated\":true}}");
    if cut.len() <= max_bytes {
        cut
    } else {
        "{\"v\":1,\"truncated\":true}".into()
    }
}

/// Seconds with milliseconds.
pub fn json_time(t: f64) -> String {
    if t.is_finite() {
        format!("{t:.3}")
    } else {
        "null".into()
    }
}

/// The last messages, numbered from 0 (a ring: old ones fall out).
#[derive(Debug)]
pub struct EventRing {
    cap: usize,
    first: u64,
    q: VecDeque<String>,
}

impl EventRing {
    pub fn new(cap: usize) -> EventRing {
        EventRing {
            cap: cap.max(1),
            first: 0,
            q: VecDeque::new(),
        }
    }

    /// Add a line; returns its number.
    pub fn push(&mut self, line: String) -> u64 {
        self.q.push_back(line);
        let n = self.first + self.q.len() as u64 - 1;
        while self.q.len() > self.cap {
            self.q.pop_front();
            self.first += 1;
        }
        n
    }

    /// The number the next line gets.
    pub fn next(&self) -> u64 {
        self.first + self.q.len() as u64
    }

    /// The lines from `cursor` on (at most `max`); moves the cursor. A cursor
    /// of `u64::MAX` means "from now". Returns true when lines were lost (the
    /// cursor was older than the ring).
    pub fn since(&self, cursor: &mut u64, max: usize, out: &mut Vec<String>) -> bool {
        let end = self.next();
        if *cursor == u64::MAX {
            *cursor = end;
            return false;
        }
        let mut gap = false;
        if *cursor < self.first {
            gap = true;
            *cursor = self.first;
        }
        if *cursor > end {
            *cursor = end;
        }
        while *cursor < end && out.len() < max {
            out.push(self.q[(*cursor - self.first) as usize].clone());
            *cursor += 1;
        }
        gap
    }
}

// ------------------------------------------------------------------ metrics

/// The figures of `GET /api/v1/metrics`.
#[derive(Debug, Clone, Default)]
pub struct Metrics {
    pub mode: String,
    pub device: String,
    pub running: bool,
    pub frequency_hz: f64,
    pub sample_rate_hz: f64,
    pub gain_db: f64,
    pub dropped: u64,
    pub events: u64,
    pub seconds: f64,
}

fn label_escape(v: &str) -> String {
    let mut o = String::new();
    for c in v.chars() {
        match c {
            '\\' => o.push_str("\\\\"),
            '"' => o.push_str("\\\""),
            '\n' => o.push_str("\\n"),
            c if (c as u32) >= 0x20 => o.push(c),
            _ => {}
        }
    }
    o
}

fn prom_num(v: f64) -> String {
    if v.is_finite() {
        format!("{v}")
    } else {
        "NaN".into()
    }
}

/// Prometheus / OpenMetrics text.
pub fn metrics_text(m: &Metrics) -> String {
    let mut o = format!(
        "# HELP onair_info The active mode and radio (always 1).\n# TYPE onair_info gauge\nonair_info{{mode=\"{}\",device=\"{}\"}} 1\n",
        label_escape(&m.mode),
        label_escape(&m.device)
    );
    let mut metric = |name: &str, ty: &str, help: &str, value: String| {
        o += &format!("# HELP {name} {help}\n# TYPE {name} {ty}\n{name} {value}\n");
    };
    metric(
        "onair_receiver_running",
        "gauge",
        "1 while the receiver is running.",
        if m.running { "1" } else { "0" }.into(),
    );
    metric(
        "onair_frequency_hertz",
        "gauge",
        "Tuned frequency.",
        prom_num(m.frequency_hz),
    );
    metric(
        "onair_sample_rate_hertz",
        "gauge",
        "Sample rate of the radio.",
        prom_num(m.sample_rate_hz),
    );
    metric(
        "onair_gain_decibels",
        "gauge",
        "Total gain setting.",
        prom_num(m.gain_db),
    );
    metric(
        "onair_dropped_total",
        "counter",
        "Blocks or decodes dropped because a consumer was slow.",
        m.dropped.to_string(),
    );
    metric(
        "onair_signal_seconds_total",
        "counter",
        "Seconds of signal read from the source.",
        prom_num(m.seconds),
    );
    metric(
        "onair_events_total",
        "counter",
        "Decoded messages since the program started.",
        m.events.to_string(),
    );
    o
}

// ------------------------------------------------------------------ rigctl

/// What the rigctl server can do with the radio.
pub trait RigctlRadio {
    fn freq(&self) -> Option<f64>;
    fn set_freq(&mut self, hz: f64) -> bool;
    /// The mode name and the passband in Hz.
    fn mode(&self) -> Option<(String, i64)>;
    fn set_mode(&mut self, mode: &str, passband: i64) -> bool;
    fn strength_db(&self) -> Option<f64>;
}

/// The state of one rigctl connection.
#[derive(Debug, Default, Clone)]
pub struct RigctlSession {
    /// The token that `\auth` needs (empty: no token).
    pub token: String,
    /// A change needs `\auth` first.
    pub required: bool,
    pub authed: bool,
    pub bad_auth: u32,
}

fn rprt(c: i32) -> String {
    format!("RPRT {c}\n")
}

fn looks_like_http_header(line: &str) -> bool {
    match line.find(':') {
        Some(c) if c > 0 && c <= 40 => line[..c]
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'-'),
        _ => false,
    }
}

/// Answer one rigctl line (the Hamlib rigctld subset of `docs/REMOTE-API.md`).
/// `quit` is set when the connection must close. Transmit (`T 1`) is always
/// refused with `RPRT -11`: this program has no transmitter here.
pub fn rigctl_handle(
    line_in: &str,
    radio: &mut dyn RigctlRadio,
    quit: &mut bool,
    sess: &mut RigctlSession,
) -> String {
    *quit = false;
    if line_in.len() > MAX_RIGCTL_LINE {
        return rprt(-8);
    }
    let line = line_in.trim_end_matches(['\r', '\n']);
    // a web page that posts to this port: hang up at the request line
    if line.contains(" HTTP/") || looks_like_http_header(line) {
        *quit = true;
        return String::new();
    }
    if line
        .bytes()
        .any(|c| c < 9 || (c > 13 && c < 32) || c == 127)
    {
        return rprt(-8);
    }
    let w: Vec<&str> = line.split([' ', '\t']).filter(|s| !s.is_empty()).collect();
    let Some(first) = w.first() else {
        return rprt(-1);
    };
    let cmd = first.trim_start_matches(['+', ';', '|']);
    let Some(c0) = cmd.chars().next() else {
        return rprt(-1);
    };
    if cmd == "\\auth" {
        if w.len() != 2 || sess.token.is_empty() || !token_equal(w[1], &sess.token) {
            sess.bad_auth += 1;
            if sess.bad_auth >= 3 {
                *quit = true;
                return String::new();
            }
            return rprt(-1);
        }
        sess.authed = true;
        return rprt(0);
    }
    let one = cmd.len() == 1;
    if one
        && sess.required
        && !sess.authed
        && (matches!(c0, 'F' | 'M' | 'V')
            || (matches!(c0, 'S' | 'T') && !(w.len() >= 2 && w[1] == "0")))
    {
        return rprt(-1);
    }
    let num = |s: &str| {
        s.parse::<f64>()
            .ok()
            .filter(|v| v.is_finite() && s.len() <= 32)
    };
    if one {
        match c0 {
            'q' | 'Q' => {
                *quit = true;
                return String::new();
            }
            'f' if w.len() == 1 => {
                return radio
                    .freq()
                    .map_or_else(|| rprt(-11), |hz| format!("{hz:.0}\n"));
            }
            'f' => return rprt(-1),
            'F' => {
                return match (w.len(), w.get(1).and_then(|s| num(s))) {
                    (2, Some(hz)) if hz > 0.0 && hz <= 1e12 => {
                        rprt(if radio.set_freq(hz) { 0 } else { -1 })
                    }
                    _ => rprt(-1),
                };
            }
            'm' if w.len() == 1 => {
                return radio
                    .mode()
                    .map_or_else(|| rprt(-11), |(m, pb)| format!("{m}\n{pb}\n"));
            }
            'm' => return rprt(-1),
            'M' => {
                let pb = w.get(2).and_then(|s| num(s));
                let Some(pb) = pb.filter(|p| w.len() == 3 && (0.0..=1e7).contains(p)) else {
                    return rprt(-1);
                };
                let m = w[1].to_ascii_uppercase();
                const KNOWN: &[&str] = &[
                    "AM", "FM", "WFM", "USB", "LSB", "CW", "CWR", "RTTY", "PKTUSB", "PKTLSB",
                    "PKTFM", "FMN", "AMN", "SAM", "NFM",
                ];
                if !KNOWN.contains(&m.as_str()) {
                    return rprt(-1);
                }
                return rprt(if radio.set_mode(&m, pb as i64) {
                    0
                } else {
                    -11
                });
            }
            't' => return if w.len() == 1 { "0\n".into() } else { rprt(-1) },
            'T' => {
                if w.len() != 2 {
                    return rprt(-1);
                }
                let a = w[1].to_ascii_uppercase();
                return match a.as_str() {
                    "0" | "OFF" => rprt(0),
                    "1" | "ON" | "2" | "3" => rprt(-11),
                    _ => rprt(-1),
                };
            }
            's' => {
                return if w.len() == 1 {
                    "0\nVFOA\n".into()
                } else {
                    rprt(-1)
                };
            }
            'S' => {
                return match (w.len(), w.get(1)) {
                    (3, Some(&"0")) => rprt(0),
                    (3, _) => rprt(-11),
                    _ => rprt(-1),
                };
            }
            'v' => {
                return if w.len() == 1 {
                    "VFOA\n".into()
                } else {
                    rprt(-1)
                };
            }
            'V' => {
                return rprt(if w.len() == 2 && w[1] == "VFOA" {
                    0
                } else {
                    -11
                });
            }
            'l' => {
                if w.len() != 2 {
                    return rprt(-1);
                }
                return match (w[1], radio.strength_db()) {
                    ("STRENGTH", Some(db)) => format!("{db:.0}\n"),
                    _ => rprt(-11),
                };
            }
            _ => {}
        }
    }
    match cmd {
        "\\chk_vfo" => "0\n".into(),
        "\\get_powerstat" => "1\n".into(),
        _ => rprt(-4),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn token() {
        assert!(!token_usable("") && !token_usable("0123456789abcde"));
        assert!(token_usable("0123456789abcdef"));
        assert!(!token_usable("0123456789abcde f") && !token_usable(&"a".repeat(300)));
        assert!(token_equal("0123456789abcdef", "0123456789abcdef"));
        assert!(!token_equal("0123456789abcdef", "0123456789abcdeg"));
        assert!(!token_equal("0123456789abcdef", "0123456789abcde"));
        assert!(token_equal("", ""));
        assert!(!token_equal(&"a".repeat(400), &"a".repeat(400)));
        assert_eq!(extract_token("Bearer abc", ""), "abc");
        assert_eq!(extract_token("bearer   abc  ", ""), "abc");
        assert_eq!(extract_token("Basic abc", "x=1&token=zz&y=2"), "zz");
        assert_eq!(extract_token("", "mytoken=1"), "");
        assert_eq!(extract_token("Bearer ", ""), "");
        let t = "0123456789abcdef";
        assert_eq!(authorise(true, false, "", ""), Auth::Allow);
        assert_eq!(authorise(true, true, t, t), Auth::Allow);
        assert_eq!(authorise(true, true, t, "x"), Auth::NeedToken);
        assert_eq!(authorise(true, true, "", ""), Auth::NoTokenConfigured);
        assert_eq!(authorise(false, false, t, ""), Auth::NeedToken);
        assert_eq!(
            authorise(false, false, "short", "short"),
            Auth::NoTokenConfigured
        );
        let a = new_token();
        assert_eq!(a.len(), 24);
        assert!(token_usable(&a));
        assert_ne!(a, new_token());
    }

    #[test]
    fn rate() {
        let mut r = RateLimiter::new(2.0, 3.0);
        let ok = (0..10).filter(|_| r.allow("a", 100.0)).count();
        assert_eq!(ok, 3);
        assert!(!r.allow("a", 100.2));
        assert!(r.allow("a", 100.6));
        assert!(r.allow("b", 100.0));
        let ra = r.retry_after("a", 100.6);
        assert!(ra > 0.3 && ra <= 0.5, "{ra}");
        assert!(r.allow("a", 200.0) && r.allow("a", 200.0) && r.allow("a", 200.0));
        assert!(!r.allow("a", 200.0));
        let mut small = RateLimiter::with_keys(1.0, 1.0, 4);
        for i in 0..100 {
            small.allow(&format!("k{i}"), 1.0);
        }
        assert!(small.keys() <= 4);
        for _ in 0..3 {
            r.allow("t", 50.0);
        }
        assert!(!r.allow("t", 40.0));
    }

    #[test]
    fn routes() {
        let r = parse_route("GET", "/api/v1/status");
        assert_eq!((r.ep, r.status), (Ep::Status, 200));
        let r = parse_route("POST", "/api/v1/status");
        assert_eq!((r.status, r.allow), (405, "GET"));
        let r = parse_route("GET", "/api/v1/gain");
        assert_eq!((r.status, r.allow), (405, "POST"));
        assert_eq!(
            parse_route("POST", "/api/v1/recording/start").ep,
            Ep::RecordStart
        );
        assert_eq!(parse_route("GET", "/").ep, Ep::Page);
        assert_eq!(parse_route("GET", "/api/v1/").ep, Ep::Index);
        let r = parse_route("GET", "/api/v2/status");
        assert!(r.status == 404 && r.msg.contains("version"));
        assert_eq!(parse_route("GET", "/api/v10/status").status, 404);
        for bad in ["/api/v1/../x", "/api//v1", "/a%20b", "/a\\b", "x"] {
            assert_eq!(parse_route("GET", bad).status, 400, "{bad}");
        }
        for p in [
            "/api/v1/keys",
            "/api/v1/x/voice_keys",
            "/api/v1/settings",
            "/api/v1/x/my-password",
            "/api/v1/apikey",
        ] {
            assert_eq!(parse_route("GET", p).status, 403, "{p}");
        }
        assert_eq!(parse_route("GET", "/api/v1/monkey").status, 403);
        assert_eq!(parse_route("GET", "/api/v1/x/server").ep, Ep::Extra);
        assert_eq!(parse_route("PUT", "/api/v1/x/server").status, 405);
        let r = parse_route("GET", "/api/v1/nothing");
        assert_eq!((r.status, r.msg.as_str()), (404, "no such endpoint"));
        assert!(endpoint_list().contains(&"POST /api/v1/frequency".to_owned()));
    }

    #[test]
    fn lines_and_ring() {
        let e = Event {
            kind: "ais.decode".into(),
            time: 1760000000.5,
            mode: "AIS".into(),
            mode_id: "ais".into(),
            freq_hz: 162025000.0,
            summary: "a\"b".into(),
            fields: vec![("mmsi".into(), "123".into())],
            position: Some((1.5, -2.0)),
        };
        let l = event_line(&e, 7, 0);
        assert_eq!(
            l,
            "{\"v\":1,\"seq\":7,\"type\":\"ais.decode\",\"time\":1760000000.500,\"mode\":\"AIS\",\"freqHz\":162025000,\"fields\":{\"summary\":\"a\\\"b\",\"mmsi\":\"123\",\"lat\":1.5,\"lon\":-2}}"
        );
        let v: serde_json::Value = serde_json::from_str(&l).unwrap();
        assert_eq!(v["fields"]["mmsi"], "123");
        let short = event_line(&e, 0, 100);
        assert!(short.ends_with(",\"truncated\":true}") && short.len() <= 100);
        assert_eq!(event_line(&e, 0, 10), "{\"v\":1,\"truncated\":true}");
        assert_eq!(e.ident(), "123");

        let mut r = EventRing::new(3);
        let mut cur = u64::MAX;
        let mut out = Vec::new();
        assert!(!r.since(&mut cur, 10, &mut out));
        assert_eq!(cur, 0);
        for i in 0..5 {
            assert_eq!(r.push(format!("{i}")), i);
        }
        assert!(r.since(&mut cur, 10, &mut out));
        assert_eq!(out, ["2", "3", "4"]);
        assert_eq!(cur, 5);
        out.clear();
        assert!(!r.since(&mut cur, 10, &mut out) && out.is_empty());
        let mut c2 = 3;
        r.since(&mut c2, 1, &mut out);
        assert_eq!((out.as_slice(), c2), (&["3".to_owned()][..], 4));
    }

    #[test]
    fn metrics_and_json() {
        let t = metrics_text(&Metrics {
            mode: "F\"M".into(),
            running: true,
            frequency_hz: 100e6,
            ..Metrics::default()
        });
        assert!(t.contains("onair_info{mode=\"F\\\"M\",device=\"\"} 1\n"));
        assert!(t.contains("onair_receiver_running 1\n"));
        assert!(t.contains("onair_frequency_hertz 100000000\n"));
        assert_eq!(json_num(1.0), "1");
        assert_eq!(json_num(0.5), "0.5");
        assert_eq!(json_num(f64::NAN), "null");
        assert_eq!(json_string("a\u{1}\n"), "\"a\\u0001\\n\"");
    }

    struct Fake {
        f: f64,
        m: String,
    }
    impl RigctlRadio for Fake {
        fn freq(&self) -> Option<f64> {
            Some(self.f)
        }
        fn set_freq(&mut self, hz: f64) -> bool {
            self.f = hz;
            true
        }
        fn mode(&self) -> Option<(String, i64)> {
            Some((self.m.clone(), 12500))
        }
        fn set_mode(&mut self, m: &str, _pb: i64) -> bool {
            self.m = m.into();
            true
        }
        fn strength_db(&self) -> Option<f64> {
            Some(-40.4)
        }
    }

    #[test]
    fn rigctl() {
        let mut r = Fake {
            f: 145e6,
            m: "FM".into(),
        };
        let mut q = false;
        let mut s = RigctlSession::default();
        let mut h = |l: &str, s: &mut RigctlSession, q: &mut bool| rigctl_handle(l, &mut r, q, s);
        assert_eq!(h("f", &mut s, &mut q), "145000000\n");
        assert_eq!(h("F 145500000", &mut s, &mut q), "RPRT 0\n");
        assert_eq!(h("+f", &mut s, &mut q), "145500000\n");
        assert_eq!(h("F x", &mut s, &mut q), "RPRT -1\n");
        assert_eq!(h("M usb 2400", &mut s, &mut q), "RPRT 0\n");
        assert_eq!(h("m", &mut s, &mut q), "USB\n12500\n");
        assert_eq!(h("M XYZ 0", &mut s, &mut q), "RPRT -1\n");
        assert_eq!(h("T 1", &mut s, &mut q), "RPRT -11\n");
        assert_eq!(h("T 0", &mut s, &mut q), "RPRT 0\n");
        assert_eq!(h("t", &mut s, &mut q), "0\n");
        assert_eq!(h("l STRENGTH", &mut s, &mut q), "-40\n");
        assert_eq!(h("s", &mut s, &mut q), "0\nVFOA\n");
        assert_eq!(h("\\chk_vfo", &mut s, &mut q), "0\n");
        assert_eq!(h("Z", &mut s, &mut q), "RPRT -4\n");
        assert_eq!(h("", &mut s, &mut q), "RPRT -1\n");
        assert_eq!(h("a\u{1}", &mut s, &mut q), "RPRT -8\n");
        assert!(h("POST / HTTP/1.1", &mut s, &mut q).is_empty() && q);
        assert!(h("Host: x", &mut s, &mut q).is_empty() && q);
        assert!(h("q", &mut s, &mut q).is_empty() && q);
        let mut s2 = RigctlSession {
            token: "0123456789abcdef".into(),
            required: true,
            ..Default::default()
        };
        assert_eq!(h("F 1000", &mut s2, &mut q), "RPRT -1\n");
        assert_eq!(h("f", &mut s2, &mut q), "145500000\n");
        assert_eq!(h("\\auth 0123456789abcdef", &mut s2, &mut q), "RPRT 0\n");
        assert_eq!(h("F 1000", &mut s2, &mut q), "RPRT 0\n");
        let mut s3 = s2.clone();
        s3.authed = false;
        h("\\auth x", &mut s3, &mut q);
        h("\\auth x", &mut s3, &mut q);
        assert!(h("\\auth x", &mut s3, &mut q).is_empty() && q);
    }
}
