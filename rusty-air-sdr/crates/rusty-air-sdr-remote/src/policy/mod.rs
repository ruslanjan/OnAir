// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The pure rules of the remote-control API (C++ `core/src/net/api_policy.cpp`):
//! the token, the rate limit, the routes and the refusal list, the message
//! lines and their ring, the Prometheus text and the rigctl commands.

use std::collections::{HashMap, VecDeque};

mod auth;
mod events;

pub use auth::{
    WS_BEARER, WS_PROTOCOL, WS_PROTOCOLS, authorise, endpoint_list, extract_token, json_num, json_string,
    new_token, parse_route, path_refused, query_has_token, token_equal, token_usable,
};
pub use events::{event_line, json_time, metrics_text, rigctl_handle};

pub const API_VERSION: u32 = 1;
pub const MAX_HEADER_BYTES: usize = 8192;
pub const MAX_BODY_BYTES: usize = 4096;
pub const MAX_PATH_BYTES: usize = 512;
pub const MIN_TOKEN_LEN: usize = 16;
/// Longest message line sent in one UDP datagram.
pub const MAX_UDP_LINE: usize = 1400;
pub const MAX_RIGCTL_LINE: usize = 256;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Auth {
    Allow,
    NeedToken,
    NoTokenConfigured,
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

/// The last messages, numbered from 0 (a ring: old ones fall out).
#[derive(Debug)]
pub struct EventRing {
    cap: usize,
    first: u64,
    q: VecDeque<String>,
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

#[cfg(test)]
mod tests;
