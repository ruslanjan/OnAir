// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! All network services in one object, for the two owners: the
//! `rustyairsdr-server` binary and the app's network panel.
//!
//! [`NetSettings`] holds the settings of each service (JSON text through
//! serde). All services are off in the default settings, and each listener
//! binds to 127.0.0.1 unless its `lan` setting is on. [`NetServices::apply`]
//! changes only the services whose settings changed.

use crate::api::{
    ApiConfig, ApiOptions, ApiServer, ApiStatus, DEFAULT_MCP_PORT, Extra, McpHandler,
};
use crate::bridge::{AudioTap, Bridge};
use crate::feeds::{FEEDS, FeedConfig, Feeds};
use crate::mcp::{Mcp, McpOptions};
use crate::mqtt::{Mqtt, MqttConfig};
use crate::pskreporter::{PskConfig, PskReporter};
use crate::share::{ShareConfig, ShareServer, ShareTap};
use crate::wirecap::{WireCap, WireConfig};
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

/// The settings of all services. The default has every service off.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct NetSettings {
    /// The remote-control API, its web page and the WebSocket stream.
    pub api: ApiConfig,
    /// Also serve the MCP endpoint `/mcp` on the API port.
    pub mcp_on_api: bool,
    /// A listener for `/mcp` only (its own port and token).
    pub mcp: ApiConfig,
    /// The rtl_tcp share server.
    pub share: ShareConfig,
    pub feeds: FeedConfig,
    pub mqtt: MqttConfig,
    pub wire: WireConfig,
    /// PSK Reporter spots (sent to the internet when on).
    pub psk: PskConfig,
}

impl Default for NetSettings {
    fn default() -> Self {
        NetSettings {
            api: ApiConfig::default(),
            mcp_on_api: false,
            mcp: ApiConfig {
                port: DEFAULT_MCP_PORT,
                mcp_only: true,
                ..ApiConfig::default()
            },
            share: ShareConfig::default(),
            feeds: FeedConfig::default(),
            mqtt: MqttConfig::default(),
            wire: WireConfig {
                files: false,
                live: false,
                ..WireConfig::default()
            },
            psk: PskConfig::default(),
        }
    }
}

impl NetSettings {
    /// The settings as JSON text.
    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(self).unwrap_or_default()
    }

    /// Settings from JSON text; missing keys keep their default values.
    pub fn from_json(text: &str) -> Result<NetSettings, String> {
        let mut s: NetSettings = serde_json::from_str(text).map_err(|e| e.to_string())?;
        s.mcp.mcp_only = true;
        s.api.mcp_only = false;
        Ok(s)
    }

    /// True when one or more services are on.
    pub fn any_on(&self) -> bool {
        let f = &self.feeds;
        self.api.on
            || self.mcp.on
            || self.share.on
            || self.mqtt.on
            || self.psk.on
            || (!self.wire.modes.is_empty() && (self.wire.files || self.wire.live))
            || f.sbs
            || f.beast
            || f.kiss
            || f.ais
            || f.acars
            || f.gnss
            || f.ble
            || f.lora
            || f.aprs_is
    }
}

/// `/mcp` on the API port: answers only while the setting is on.
struct McpGate {
    on: AtomicBool,
    mcp: Arc<Mcp>,
}

impl McpHandler for McpGate {
    fn handle_http(&self, method: &str, body: &str) -> (u16, String) {
        if !self.on.load(Ordering::Relaxed) {
            return (404, "the MCP endpoint is off".into());
        }
        self.mcp.handle_http(method, body)
    }
}

/// What the owner gives to [`NetServices::new`] besides the bridge.
#[derive(Clone, Default)]
pub struct ServiceOptions {
    /// The page at `/` of the API (None: the built-in page).
    pub page: Option<String>,
    /// A folder of static files served under `/app/`.
    pub app_root: Option<PathBuf>,
    pub extra: Option<Arc<dyn Extra>>,
    pub mcp: McpOptions,
}

/// The built-in page of the API (C++ `server/web_ui.h`).
pub const INDEX_HTML: &str = include_str!("../assets/index.html");

/// The network services. Dropping it stops them all.
pub struct NetServices {
    pub bridge: Arc<Bridge>,
    pub mcp: Arc<Mcp>,
    gate: Arc<McpGate>,
    api: ApiServer,
    mcp_api: ApiServer,
    pub share: ShareServer,
    pub feeds: Arc<Feeds>,
    pub mqtt: Arc<Mqtt>,
    pub wire: Arc<WireCap>,
    pub psk: Arc<PskReporter>,
    cur: NetSettings,
    errors: Vec<(&'static str, String)>,
}

impl NetServices {
    /// Make the services (all off) and add the message outputs to the bridge.
    pub fn new(bridge: Arc<Bridge>, opt: ServiceOptions) -> NetServices {
        let mcp = Arc::new(Mcp::new(bridge.clone(), opt.mcp.clone()));
        let gate = Arc::new(McpGate {
            on: AtomicBool::new(false),
            mcp: mcp.clone(),
        });
        let api = ApiServer::new(
            bridge.clone(),
            ApiOptions {
                mcp: Some(gate.clone()),
                extra: opt.extra.clone(),
                page: Some(opt.page.clone().unwrap_or_else(|| INDEX_HTML.to_owned())),
                app_root: opt.app_root.clone(),
            },
        );
        let mcp_api = ApiServer::new(
            bridge.clone(),
            ApiOptions {
                mcp: Some(mcp.clone()),
                ..ApiOptions::default()
            },
        );
        let feeds = Arc::new(Feeds::new());
        let mqtt = Arc::new(Mqtt::new());
        let wire = Arc::new(WireCap::new());
        bridge.add_sink(feeds.clone());
        bridge.add_sink(mqtt.clone());
        bridge.add_sink(wire.clone());
        let psk = Arc::new(PskReporter::new());
        bridge.add_sink(psk.clone());
        let share = ShareServer::new(Some(bridge.clone()));
        NetServices {
            bridge,
            mcp,
            gate,
            api,
            mcp_api,
            share,
            feeds,
            mqtt,
            wire,
            psk,
            cur: NetSettings::default(),
            errors: Vec::new(),
        }
    }

    /// Apply the settings: only the services whose settings changed are
    /// started, stopped or restarted. Gives the errors (service, reason).
    pub fn apply(&mut self, s: &NetSettings) -> Vec<(&'static str, String)> {
        let first = self.errors.is_empty() && self.cur == NetSettings::default();
        let old = std::mem::replace(&mut self.cur, s.clone());
        let mut errs = Vec::new();
        let mut api = s.api.clone();
        api.mcp_only = false;
        self.gate.on.store(s.mcp_on_api, Ordering::Relaxed);
        if (first || api != old.api || self.api.port().is_none() == api.on)
            && let Err(e) = self.api.configure(api)
        {
            errs.push(("api", e));
        }
        let mut m = s.mcp.clone();
        m.mcp_only = true;
        if (first || m != old.mcp || self.mcp_api.port().is_none() == m.on)
            && let Err(e) = self.mcp_api.configure(m)
        {
            errs.push(("mcp", e));
        }
        if (first || s.share != old.share || self.share.port().is_none() == s.share.on)
            && let Err(e) = self.share.configure(s.share.clone())
        {
            errs.push(("share", e));
        }
        if first || s.feeds != old.feeds {
            self.feeds.configure(&s.feeds);
        }
        if (first || s.mqtt != old.mqtt)
            && let Err(e) = self.mqtt.configure(&s.mqtt)
        {
            errs.push(("mqtt", e));
        }
        if (first || s.wire != old.wire)
            && let Err(e) = self.wire.configure(&s.wire)
        {
            errs.push(("wireshark", e));
        }
        if first || s.psk != old.psk {
            self.psk.configure(&s.psk);
        }
        // Keep the errors of services that did not change.
        let mut keep: Vec<(&'static str, String)> = self
            .errors
            .iter()
            .filter(|(k, _)| !errs.iter().any(|(n, _)| n == k) && !changed(k, &old, s))
            .cloned()
            .collect();
        keep.extend(errs);
        self.errors = keep;
        self.errors.clone()
    }

    pub fn settings(&self) -> &NetSettings {
        &self.cur
    }

    /// The last error of each service that has one.
    pub fn errors(&self) -> &[(&'static str, String)] {
        &self.errors
    }

    pub fn api_status(&self) -> ApiStatus {
        self.api.status()
    }

    pub fn mcp_status(&self) -> ApiStatus {
        self.mcp_api.status()
    }

    /// The tap that feeds the rtl_tcp share server (add it to the engine).
    pub fn share_tap(&self) -> ShareTap {
        ShareTap(self.share.hub.clone())
    }

    /// The tap that feeds the audio listeners of the API.
    pub fn audio_tap(&self) -> AudioTap {
        AudioTap(self.bridge.audio.clone())
    }

    /// Short state lines (service, text) for a panel or a log.
    pub fn state_lines(&self) -> Vec<(String, String)> {
        let mut v = Vec::new();
        let a = self.api.status();
        v.push((
            "API".into(),
            if a.listening {
                format!(
                    "port {}, {} clients, {} WebSocket, {} requests, {} refused",
                    a.port, a.clients, a.ws_clients, a.requests, a.rejected
                )
            } else {
                "off".into()
            },
        ));
        let m = self.mcp_api.status();
        v.push((
            "MCP".into(),
            match (m.listening, self.cur.mcp_on_api && a.listening) {
                (true, _) => format!("port {}, client {}", m.port, self.mcp.client_name()),
                (false, true) => format!("on the API port, client {}", self.mcp.client_name()),
                _ => "off".into(),
            },
        ));
        v.push((
            "rtl_tcp share".into(),
            match self.share.port() {
                Some(p) => format!(
                    "port {p}, {} clients, {} bytes sent, {} dropped",
                    self.share.hub.clients(),
                    self.share.hub.sent_bytes(),
                    self.share.hub.dropped_bytes()
                ),
                None => "off".into(),
            },
        ));
        for id in FEEDS {
            let st = self.feeds.status(id);
            if st.active {
                v.push((
                    id.name().into(),
                    format!("{}, {} sent, {} dropped", st.state, st.sent, st.dropped),
                ));
            }
        }
        v.push((
            "MQTT".into(),
            format!(
                "{}, {} sent, {} dropped",
                self.mqtt.state(),
                self.mqtt.sent(),
                self.mqtt.dropped()
            ),
        ));
        v.push((
            "Wireshark".into(),
            format!(
                "{} packets, {} files",
                self.wire.packets(),
                self.wire.files().len()
            ),
        ));
        let p = self.psk.status();
        v.push((
            "PSK Reporter".into(),
            format!(
                "{}, {} spots sent{}",
                p.state,
                p.spots_sent,
                if p.last_error.is_empty() {
                    String::new()
                } else {
                    format!(", {}", p.last_error)
                }
            ),
        ));
        v
    }
}

fn changed(k: &str, a: &NetSettings, b: &NetSettings) -> bool {
    match k {
        "api" => a.api != b.api,
        "mcp" => a.mcp != b.mcp,
        "share" => a.share != b.share,
        "mqtt" => a.mqtt != b.mqtt,
        "wireshark" => a.wire != b.wire,
        _ => true,
    }
}

impl Drop for NetServices {
    fn drop(&mut self) {
        self.bridge.clear_sinks();
        self.feeds.stop();
        self.mqtt.stop();
        self.psk.stop();
        let _ = self.wire.configure(&WireConfig {
            modes: Default::default(),
            ..WireConfig::default()
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::net::http_roundtrip;

    #[test]
    fn default_is_all_off_and_loopback() {
        let s = NetSettings::default();
        assert!(!s.any_on());
        assert!(!s.api.lan && !s.mcp.lan && !s.share.lan && !s.feeds.lan);
        assert!(s.mcp.mcp_only);
        let mut n = NetServices::new(Arc::new(Bridge::default()), ServiceOptions::default());
        assert!(n.apply(&s).is_empty());
        assert!(n.api_status().port == 0 && !n.api_status().listening);
        assert!(n.share.port().is_none());
    }

    #[test]
    fn json_round_trip_and_partial_text() {
        let mut s = NetSettings::default();
        s.api.on = true;
        s.api.token = "abcdefghijklmnopq".into();
        s.feeds.sbs = true;
        s.mqtt.broker = "127.0.0.1:1883".into();
        s.wire.modes.insert("ais".into());
        let back = NetSettings::from_json(&s.to_json()).unwrap();
        assert_eq!(back, s);
        let p = NetSettings::from_json(r#"{"api":{"on":true,"port":9000}}"#).unwrap();
        assert!(p.api.on && p.api.port == 9000 && !p.api.lan);
        assert_eq!(p.mcp.port, DEFAULT_MCP_PORT);
        assert!(p.mcp.mcp_only);
        assert!(NetSettings::from_json("[1,2").is_err());
    }

    #[test]
    fn apply_starts_and_stops_listeners() {
        let mut n = NetServices::new(Arc::new(Bridge::default()), ServiceOptions::default());
        let mut s = NetSettings::default();
        s.api.on = true;
        s.api.port = 0;
        s.mcp_on_api = true;
        s.share.on = true;
        s.share.port = 0;
        assert!(n.apply(&s).is_empty());
        let port = n.api_status().port;
        assert!(port > 0);
        assert!(n.share.port().is_some());
        let (code, _, body) = http_roundtrip(
            port,
            b"GET / HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n",
        )
        .unwrap();
        assert_eq!(code, 200);
        assert!(String::from_utf8_lossy(&body).contains("RustyAirSDR server"));
        // /mcp answers while the gate is on.
        let init = r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18","capabilities":{},"clientInfo":{"name":"t","version":"1"}}}"#;
        let req = format!(
            "POST /mcp HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Type: application/json\r\nAccept: application/json, text/event-stream\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{init}",
            init.len()
        );
        let (code, _, body) = http_roundtrip(port, req.as_bytes()).unwrap();
        assert_eq!(code, 200, "{}", String::from_utf8_lossy(&body));
        assert!(String::from_utf8_lossy(&body).contains("protocolVersion"));
        s.mcp_on_api = false;
        n.apply(&s);
        assert_eq!(n.api_status().port, port, "the API did not restart");
        let (code, _, _) = http_roundtrip(port, req.as_bytes()).unwrap();
        assert_eq!(code, 404);
        // Off again.
        s.api.on = false;
        s.share.on = false;
        assert!(n.apply(&s).is_empty());
        assert!(!n.api_status().listening && n.share.port().is_none());
    }

    #[test]
    fn lan_without_token_is_an_error() {
        let mut n = NetServices::new(Arc::new(Bridge::default()), ServiceOptions::default());
        let mut s = NetSettings::default();
        s.api.on = true;
        s.api.lan = true;
        s.api.port = 0;
        let e = n.apply(&s);
        assert_eq!(e.len(), 1);
        assert_eq!(e[0].0, "api");
        assert!(!n.api_status().listening);
        // The error stays until the API settings change.
        s.feeds.lan = true;
        assert_eq!(n.apply(&s).len(), 1);
        s.api.on = false;
        assert!(n.apply(&s).is_empty());
    }
}
