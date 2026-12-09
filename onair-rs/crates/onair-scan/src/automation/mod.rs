// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Automation rules (C++ `automation/rules.cpp`, `engine.cpp`): a rule has a
//! trigger (an event type, a family `adsb.*` or `*`), conditions (builder
//! rows and an expression, see [`crate::expr`]), limits (cooldown per key,
//! a limit per hour, a time window, a geofence) and actions.
//!
//! [`RuleEngine::process`] runs one event through the rules and gives the
//! actions to an [`ActionSink`]; [`AutoRunner`] does that on its own thread
//! from a bounded queue (a full queue drops the event and counts it).
//!
//! Actions done here: `log` (a CSV line in the log folder). Actions given to
//! the sink: `notify`, `tune`, `sound`, `webhook` (the request is built; the
//! sink sends it or says why not), `memory`, `record_iq`, `record_audio`.
//! `run` (start a program) is not ported: it is always refused.

use crate::event::{Event, Value, trigger_matches};
use crate::expr::{Env, Expr, distance_km, parse_polygon, point_in_polygon};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

mod engine;
mod rules;

pub use rules::{
    build_webhook, condition_expr, hash_text, make_id, render_template, valid_id, validate_rule,
};

/// The action types.
pub const ACTION_TYPES: &[&str] = &[
    "notify",
    "sound",
    "record_iq",
    "record_audio",
    "tune",
    "memory",
    "log",
    "webhook",
    "run",
];
/// The operators of the condition rows.
pub const COND_OPS: &[&str] = &[
    "==",
    "!=",
    "<",
    "<=",
    ">",
    ">=",
    "contains",
    "startswith",
    "endswith",
    "matches",
    "in",
    "has",
];
const MAX_ACTIONS: usize = 8;
const KEY_MAX: usize = 5000;
const MAX_RENDERED: usize = 8000;

/// One action: a type and its settings; each value is a template
/// (`{{callsign}} squawks {{squawk}}`).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct ActionSpec {
    #[serde(rename = "type")]
    pub kind: String,
    #[serde(default)]
    pub p: BTreeMap<String, String>,
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Cond {
    pub field: String,
    pub op: String,
    pub value: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Geo {
    #[default]
    Off,
    Circle,
    Polygon,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Rule {
    pub id: String,
    pub name: String,
    pub note: String,
    pub enabled: bool,
    pub trigger: String,
    /// An expression for what the rows cannot say; empty: always.
    pub when: String,
    pub conds: Vec<Cond>,
    /// The rows are joined by "or" (else "and").
    pub cond_any: bool,
    pub cooldown_s: f64,
    /// An event field that tells things apart ("hex"): one cooldown each.
    pub cooldown_key: String,
    /// 0: no limit.
    pub max_per_hour: u32,
    /// Local hours; -1: any time.
    pub window_from_hour: i32,
    pub window_to_hour: i32,
    pub geo: Geo,
    /// The circle is round the receiver position.
    pub geo_home: bool,
    pub geo_lat: f64,
    pub geo_lon: f64,
    pub geo_radius_km: f64,
    pub geo_polygon: String,
    /// Fire when inside (false: when outside).
    pub geo_inside: bool,
    /// Fire only when the thing comes in (needs `cooldown_key`).
    pub geo_enter_only: bool,
    pub actions: Vec<ActionSpec>,
}

/// A request for a web service (sent by the sink; the net package has the
/// HTTP client).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct WebRequest {
    pub label: String,
    pub url: String,
    pub content_type: String,
    pub body: String,
    /// "Name: value".
    pub headers: Vec<String>,
}

// ---------------------------------------------------------------- the engine

/// What happens outside the engine. `kind`: notify, sound, tune, memory,
/// webhook, record_iq, record_audio. `p`: the values filled in. Must not
/// block. Returns what was done, or why not.
pub trait ActionSink: Send {
    fn perform(
        &mut self,
        kind: &str,
        p: &BTreeMap<String, String>,
        web: Option<&WebRequest>,
    ) -> Result<String, String>;
}

/// One time a rule fired.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Firing {
    pub time: f64,
    pub rule: String,
    pub event_type: String,
    pub summary: String,
    pub ok: bool,
    pub actions: Vec<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RuleStats {
    pub matched: u64,
    pub fired: u64,
    pub suppressed: u64,
    pub errors: u64,
    pub last_fired: f64,
}

#[derive(Default)]
struct RuleRt {
    src: String,
    expr: Option<Result<Expr, String>>,
    last_fire: HashMap<String, f64>,
    hour_fires: VecDeque<f64>,
    geo_state: HashMap<String, bool>,
    stats: RuleStats,
    last_error: String,
}

/// Settings of the engine.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct EngineSettings {
    pub tz_offset_s: i32,
    /// All rules together.
    pub max_actions_per_minute: u32,
    /// Where `log` writes (empty: `log` fails).
    pub log_dir: String,
}

/// The rule engine (single thread; see [`AutoRunner`]).
#[derive(Default)]
pub struct RuleEngine {
    rules: Vec<Rule>,
    rt: HashMap<String, RuleRt>,
    pub settings: EngineSettings,
    pub station: Option<(f64, f64)>,
    minute: VecDeque<f64>,
    firings: VecDeque<Firing>,
}

const MAX_FIRINGS: usize = 500;

// ---------------------------------------------------------------- the thread

/// What the rule thread asks of the panel.
#[derive(Debug, Clone, PartialEq)]
pub struct ActionRequest {
    pub kind: String,
    pub p: BTreeMap<String, String>,
    pub web: Option<WebRequest>,
}

struct QueueSink {
    tx: crossbeam_channel::Sender<ActionRequest>,
}

/// Commands of the rule thread.
#[derive(Debug, Clone)]
pub enum AutoCmd {
    Rules(Vec<Rule>),
    Settings(EngineSettings),
    Station(Option<(f64, f64)>),
}

/// The recent firings and, per rule, the id, the counters and the last error.
pub type FiringView = (Vec<Firing>, Vec<(String, RuleStats, String)>);

/// The rule engine on its own thread.
pub struct AutoRunner {
    ev_tx: crossbeam_channel::Sender<Event>,
    cmd_tx: crossbeam_channel::Sender<AutoCmd>,
    req_rx: crossbeam_channel::Receiver<ActionRequest>,
    firings: Arc<Mutex<FiringView>>,
    dropped: Arc<AtomicU64>,
    thread: Option<std::thread::JoinHandle<()>>,
}

#[cfg(test)]
mod tests;
