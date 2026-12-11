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

mod http;
mod server;

pub use http::{content_type, static_path};
use http::{post, serve_app, serve_ws};
pub use server::flat_json;
use server::need_json;

pub const MAX_CONNS: usize = 16;
pub const MAX_WS: usize = 8;
/// The default port of the API.
pub const DEFAULT_PORT: u16 = 8785;
/// The default port of the MCP-only listener.
pub const DEFAULT_MCP_PORT: u16 = 8786;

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

// ------------------------------------------------------------------ one connection

struct Conn<'a> {
    sh: &'a Shared,
    s: TcpStream,
}

const PAGE_CSP: &str = "Content-Security-Policy: default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self' ws: wss:; img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'\r\nReferrer-Policy: no-referrer\r\n";
const APP_CSP: &str = "Content-Security-Policy: default-src 'self'; connect-src 'self'; img-src 'self' data: blob:; media-src 'self' blob:; style-src 'self' 'unsafe-inline'; script-src 'self'; worker-src 'self' blob:; object-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'self'\r\n";

struct WsGuard<'a>(&'a AtomicUsize);

struct AudioGuard<'a>(&'a Bridge, Option<u64>);

#[cfg(test)]
mod tests;
#[cfg(test)]
mod token_tests;
