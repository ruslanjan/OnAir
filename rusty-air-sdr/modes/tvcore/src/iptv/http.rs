// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HTTP(S) GET for Internet TV (port of `core/src/tv/iptv_http.cpp` without its platform back ends): `ureq` with
//! rustls and the ring provider. Redirects are followed, every wait is bounded by a timeout, the proxy of the
//! environment is used except for the local machine.

use super::parse::parse_url;
use std::io::Read;
use std::sync::Arc;
use std::time::Duration;
use ureq::Agent;
use ureq::tls::{TlsConfig, TlsProvider};

/// Request settings of one stream.
#[derive(Clone, Debug)]
pub struct HttpOptions {
    pub user_agent: String,
    pub referer: String,
    pub headers: Vec<(String, String)>,
    /// Longest wait for the connection, the response and each read.
    pub timeout: Duration,
}

impl Default for HttpOptions {
    fn default() -> Self {
        HttpOptions {
            user_agent: String::new(),
            referer: String::new(),
            headers: Vec::new(),
            timeout: Duration::from_secs(15),
        }
    }
}

/// An open response.
pub struct HttpBody {
    pub reader: Box<dyn Read + Send>,
    pub content_type: String,
    /// `None` for a stream without a length (live).
    pub content_length: Option<u64>,
    /// The address after redirects.
    pub final_url: String,
}

/// The default User-Agent.
pub const USER_AGENT: &str = concat!("OnAir/", env!("CARGO_PKG_VERSION"));

/// An HTTP client: one agent through the environment's proxy, one direct for loopback addresses.
#[derive(Clone)]
pub struct HttpClient {
    proxied: Agent,
    direct: Agent,
}

// ring rather than aws-lc-rs (which needs cmake and a C toolchain set up for it); ring lacks the post-quantum key
// exchange, hence the deprecation note.
#[allow(deprecated)]
fn agent(timeout: Duration, proxy: bool) -> Agent {
    let tls = TlsConfig::builder()
        .provider(TlsProvider::Rustls)
        .unversioned_rustls_crypto_provider(Arc::new(rustls::crypto::ring::default_provider()))
        .build();
    let mut cfg = Agent::config_builder()
        .tls_config(tls)
        .timeout_connect(Some(timeout))
        .timeout_recv_response(Some(timeout))
        .timeout_per_read(Some(timeout))
        .timeout_send_request(Some(timeout))
        .max_redirects(10)
        .user_agent(USER_AGENT);
    if !proxy {
        cfg = cfg.proxy(None);
    }
    cfg.build().new_agent()
}

fn is_loopback(host: &str) -> bool {
    let h = host.trim_matches(['[', ']']);
    h.eq_ignore_ascii_case("localhost")
        || h.parse::<std::net::IpAddr>().is_ok_and(|a| a.is_loopback())
}

fn describe(e: ureq::Error) -> String {
    match e {
        ureq::Error::StatusCode(401) | ureq::Error::StatusCode(403) => {
            "the server refused access (HTTP 401/403: the link may need a login or have expired)"
                .into()
        }
        ureq::Error::StatusCode(404) => "the server has no such stream (HTTP 404)".into(),
        ureq::Error::StatusCode(c) => format!("the server answered HTTP {c}"),
        ureq::Error::Timeout(_) => "the server did not answer in time".into(),
        ureq::Error::HostNotFound => "the server's name was not found".into(),
        ureq::Error::ConnectionFailed => "could not connect to the server".into(),
        ureq::Error::TooManyRedirects => "too many redirects".into(),
        ureq::Error::Io(e) => format!("network error: {e}"),
        e => format!("{e}"),
    }
}

impl HttpClient {
    pub fn new(timeout: Duration) -> Self {
        HttpClient {
            proxied: agent(timeout, true),
            direct: agent(timeout, false),
        }
    }

    /// Start a GET; the body is read by the caller.
    pub fn open(&self, url: &str, o: &HttpOptions) -> Result<HttpBody, String> {
        let u = parse_url(url).ok_or_else(|| {
            format!(
                "this is not a valid address: {}",
                super::parse::redact_url(url)
            )
        })?;
        if u.scheme != "http" && u.scheme != "https" {
            return Err(format!("RustyAirSDR cannot open {}:// over HTTP", u.scheme));
        }
        let a = if is_loopback(&u.host) {
            &self.direct
        } else {
            &self.proxied
        };
        let mut req = a.get(url);
        if !o.user_agent.is_empty() {
            req = req.header("User-Agent", o.user_agent.as_str());
        }
        if !o.referer.is_empty() {
            req = req.header("Referer", o.referer.as_str());
        }
        for (k, v) in &o.headers {
            req = req.header(k.as_str(), v.as_str());
        }
        let resp = req.call().map_err(describe)?;
        let final_url = ureq::ResponseExt::get_uri(&resp).to_string();
        let h = resp.headers();
        let content_type = h
            .get("content-type")
            .and_then(|v| v.to_str().ok())
            .unwrap_or("")
            .to_ascii_lowercase();
        let content_length = h
            .get("content-length")
            .and_then(|v| v.to_str().ok())
            .and_then(|v| v.trim().parse().ok());
        let reader = Box::new(resp.into_body().into_reader());
        Ok(HttpBody {
            reader,
            content_type,
            content_length,
            final_url,
        })
    }

    /// GET a whole body of at most `max` bytes; also returns the address after redirects.
    pub fn get_all(
        &self,
        url: &str,
        o: &HttpOptions,
        max: usize,
    ) -> Result<(Vec<u8>, String), String> {
        let b = self.open(url, o)?;
        if b.content_length.is_some_and(|l| l > max as u64) {
            return Err(format!(
                "the answer is too big ({} bytes)",
                b.content_length.unwrap_or(0)
            ));
        }
        let mut v = Vec::new();
        b.reader
            .take(max as u64 + 1)
            .read_to_end(&mut v)
            .map_err(|e| format!("network error: {e}"))?;
        if v.len() > max {
            return Err(format!("the answer is bigger than {max} bytes"));
        }
        Ok((v, b.final_url))
    }
}
