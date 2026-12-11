// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

/// The WebSocket subprotocol of the API, and the start of the entry that
/// carries the token (see [`extract_token`]).
pub const WS_PROTOCOL: &str = "rusty_air_sdr.v1";
pub const WS_BEARER: &str = "rusty_air_sdr.bearer.";
/// The same two names of OnAir SDR. Clients made for it still connect.
pub const WS_PROTOCOLS: [&str; 2] = [WS_PROTOCOL, "onair.v1"];
const WS_BEARERS: [&str; 2] = [WS_BEARER, "onair.bearer."];

/// The token of a request: `Authorization: Bearer <t>`. A page in a browser
/// cannot set that header on a WebSocket, so there the token may come in
/// `Sec-WebSocket-Protocol` (`ws_protocols`) as the entry
/// `rusty_air_sdr.bearer.<the bytes of the token in hexadecimal>` (or `onair.bearer.`).
///
/// The token is never read from the address (`?token=`): an address stays
/// in the browser history, in copied links and in the logs of proxies.
pub fn extract_token(auth: &str, ws_protocols: &str) -> String {
    if auth.len() > 7 && auth.is_char_boundary(7) && auth[..7].eq_ignore_ascii_case("bearer ") {
        return auth[7..]
            .trim_start_matches(' ')
            .trim_end_matches([' ', '\r', '\t'])
            .to_owned();
    }
    for p in ws_protocols.split(',') {
        if let Some(hex) = WS_BEARERS.iter().find_map(|b| p.trim().strip_prefix(b)) {
            return hex_text(hex).unwrap_or_default();
        }
    }
    String::new()
}

/// The text of an even number of hexadecimal digits (at most 256 bytes).
fn hex_text(hex: &str) -> Option<String> {
    let h = hex.as_bytes();
    if h.is_empty() || !h.len().is_multiple_of(2) || h.len() > 512 {
        return None;
    }
    let digit = |c: u8| (c as char).to_digit(16).map(|d| d as u8);
    let bytes: Option<Vec<u8>> = h
        .chunks_exact(2)
        .map(|c| Some(digit(c[0])? << 4 | digit(c[1])?))
        .collect();
    String::from_utf8(bytes?).ok()
}

/// True when the query of an address has a `token` (or `access_token`)
/// parameter: such a request is refused, so that nobody goes on sending the
/// token where it is kept and logged.
pub fn query_has_token(query: &str) -> bool {
    query.split('&').any(|kv| {
        let k = kv.split('=').next().unwrap_or("");
        k.eq_ignore_ascii_case("token") || k.eq_ignore_ascii_case("access_token")
    })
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

impl Event {
    /// The event of a decode heard on `freq_hz`.
    pub fn from_decode(d: &rusty_air_sdr_core::Decode, freq_hz: f64) -> Event {
        let time = d
            .time
            .duration_since(std::time::UNIX_EPOCH)
            .map(|t| t.as_secs_f64())
            .unwrap_or(0.0);
        Event {
            kind: format!("{}.decode", d.mode.0),
            time,
            mode: rusty_air_sdr_modes::registry::name(d.mode).to_owned(),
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
