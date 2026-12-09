// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The MCP server (Model Context Protocol, JSON-RPC 2.0; C++
//! `core/src/mcp/`, `docs/MCP.md`): an AI assistant drives the receiver
//! through tools. Transports: stdio (`onair-server --mcp-stdio`) and the
//! streamable HTTP endpoint `/mcp` of an [`crate::api::ApiServer`].
//!
//! The tools are a thin layer over the [`Bridge`]: they read the published
//! state and queue controls. There is no tool for files, programs, settings,
//! keys or transmitting. Every call goes to the activity log. Limits: 120
//! tool calls a minute, one call at a time, results cut at 48 KB.

use crate::bridge::{self, Bridge, Control};
use serde_json::{Map, Value, json};
use std::collections::VecDeque;
use std::io::{BufRead, Write};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The protocol versions this server knows, newest first.
pub const VERSIONS: [&str; 3] = ["2025-06-18", "2025-03-26", "2024-11-05"];

/// The settings.
#[derive(Debug, Clone, PartialEq)]
pub struct McpOptions {
    pub max_calls_per_minute: usize,
    pub max_result_bytes: usize,
    pub server_name: String,
    pub server_version: String,
}

impl Default for McpOptions {
    fn default() -> Self {
        McpOptions {
            max_calls_per_minute: 120,
            max_result_bytes: 48 * 1024,
            server_name: "onair".into(),
            server_version: env!("CARGO_PKG_VERSION").into(),
        }
    }
}

/// One entry of the activity log.
#[derive(Debug, Clone, PartialEq)]
pub struct Activity {
    pub seq: u64,
    pub time: f64,
    pub tool: String,
    pub args: String,
    pub ok: bool,
    pub outcome: String,
}

type Sink = Arc<dyn Fn(&Activity) + Send + Sync>;

struct State {
    log: VecDeque<Activity>,
    seq: u64,
    window: VecDeque<Instant>,
    client: String,
    sink: Option<Sink>,
}

/// The MCP server.
pub struct Mcp {
    bridge: Arc<Bridge>,
    opt: McpOptions,
    st: Mutex<State>,
    tool_lock: Mutex<()>,
}

struct ToolError(String);

type ToolResult = Result<Value, ToolError>;

fn err<T>(m: impl Into<String>) -> Result<T, ToolError> {
    Err(ToolError(m.into()))
}

fn clip(s: &str, n: usize) -> String {
    if s.len() <= n {
        return s.to_owned();
    }
    let mut e = n;
    while !s.is_char_boundary(e) {
        e -= 1;
    }
    format!("{}...", &s[..e])
}

fn now() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

/// A number argument; a numeric string ("15.2") is accepted too.
fn num_arg(a: &Map<String, Value>, k: &str) -> Result<Option<f64>, ToolError> {
    let bad = || ToolError(format!("{k} must be a number"));
    match a.get(k) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Number(n)) => n
            .as_f64()
            .filter(|v| v.is_finite())
            .map(Some)
            .ok_or_else(bad),
        Some(Value::String(s)) => s
            .trim()
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite())
            .map(Some)
            .ok_or_else(bad),
        _ => Err(bad()),
    }
}

fn need_num(a: &Map<String, Value>, k: &str) -> Result<f64, ToolError> {
    num_arg(a, k)?.ok_or_else(|| ToolError(format!("{k} is required")))
}

fn bool_arg(a: &Map<String, Value>, k: &str) -> Result<Option<bool>, ToolError> {
    match a.get(k) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Bool(b)) => Ok(Some(*b)),
        Some(Value::String(s)) if s == "true" || s == "false" => Ok(Some(s == "true")),
        _ => err(format!("{k} must be true or false")),
    }
}

fn prop(t: &str, d: &str) -> Value {
    json!({"type": t, "description": d})
}

fn schema(props: &[(&str, Value)], required: &[&str]) -> Value {
    let mut p = Map::new();
    for (k, v) in props {
        p.insert((*k).into(), v.clone());
    }
    json!({"type": "object", "properties": p, "required": required, "additionalProperties": false})
}

struct Tool {
    name: &'static str,
    title: &'static str,
    description: &'static str,
    schema: Value,
    read_only: bool,
}

fn tool(
    name: &'static str,
    title: &'static str,
    description: &'static str,
    schema: Value,
    read_only: bool,
) -> Tool {
    Tool {
        name,
        title,
        description,
        schema,
        read_only,
    }
}

fn tools() -> Vec<Tool> {
    vec![
        tool(
            "list_radios",
            "List radios",
            "List the radios and sources OnAir knows (SDRs, the built-in test signal): index, name, kind. Use the index with set_radio / start_receiver.",
            schema(&[], &[]),
            true,
        ),
        tool(
            "get_status",
            "Receiver status",
            "The receiver's state: running or not, radio, mode, frequency, sample rate, gain, and any error.",
            schema(&[], &[]),
            true,
        ),
        tool(
            "set_radio",
            "Configure the radio",
            "Change the radio: pick one by index (this restarts the receiver on it), the gain (dB) or automatic gain, and the frequency. Give only what you want to change.",
            schema(
                &[
                    ("device", prop("integer", "Radio index from list_radios.")),
                    (
                        "gain_db",
                        prop("number", "Total gain in dB (turns automatic gain off)."),
                    ),
                    (
                        "auto_gain",
                        prop("boolean", "Turn automatic gain on or off."),
                    ),
                    ("frequency_mhz", prop("number", "Centre frequency in MHz.")),
                ],
                &[],
            ),
            false,
        ),
        tool(
            "tune",
            "Tune",
            "Tune the radio to a frequency (MHz). Starts the receiver if it is stopped. Returns the status.",
            schema(
                &[(
                    "frequency_mhz",
                    prop("number", "Frequency in MHz, e.g. 162.55."),
                )],
                &["frequency_mhz"],
            ),
            false,
        ),
        tool(
            "start_receiver",
            "Start the receiver",
            "Start the receiver on the selected radio (or the radio with the given index) in the current mode and frequency.",
            schema(
                &[(
                    "device",
                    prop("integer", "Radio index from list_radios (optional)."),
                )],
                &[],
            ),
            false,
        ),
        tool(
            "stop_receiver",
            "Stop the receiver",
            "Stop the receiver (the radio is released).",
            schema(&[], &[]),
            false,
        ),
        tool(
            "list_modes",
            "List decoder modes",
            "The decoder modes OnAir has: number, id, name, group, usual frequency. Use query to narrow it (e.g. 'ais', 'pager'). Use the id with set_mode.",
            schema(
                &[
                    (
                        "query",
                        prop(
                            "string",
                            "Words to look for in the mode name, id, group or keys.",
                        ),
                    ),
                    (
                        "limit",
                        prop("integer", "At most this many (default 40, at most 200)."),
                    ),
                ],
                &[],
            ),
            true,
        ),
        tool(
            "set_mode",
            "Set the decoder mode",
            "Choose the decoder mode (by id, name or number from list_modes). Optionally tune in the same step.",
            schema(
                &[
                    (
                        "mode",
                        prop(
                            "string",
                            "Mode id, name or number, e.g. 'ais', 'adsb', 'fm'.",
                        ),
                    ),
                    (
                        "frequency_mhz",
                        prop("number", "Frequency to tune to afterwards (MHz)."),
                    ),
                    (
                        "start",
                        prop("boolean", "Start the receiver afterwards (default true)."),
                    ),
                ],
                &["mode"],
            ),
            false,
        ),
        tool(
            "get_decoder_state",
            "Decoder state",
            "What the running decoder reports: lock, level, SNR, its text, its settings, and the names of its tables and images.",
            schema(&[], &[]),
            true,
        ),
        tool(
            "get_messages",
            "Decoded messages",
            "Decoded messages since a cursor, each with type, time, mode, frequency and fields. Pass the 'next' value of the previous call as 'since' to get only new ones.",
            schema(
                &[
                    (
                        "since",
                        prop(
                            "integer",
                            "Cursor from the previous call (omit: the most recent messages).",
                        ),
                    ),
                    (
                        "max",
                        prop("integer", "At most this many (default 50, at most 200)."),
                    ),
                ],
                &[],
            ),
            true,
        ),
        tool(
            "get_spectrum",
            "Spectrum",
            "The current spectrum: centre, span, noise floor, the strongest peaks (frequency, dB over the floor, rough width) and optionally the bins (dBFS).",
            schema(
                &[
                    (
                        "bins",
                        prop(
                            "integer",
                            "Resolution used to look for peaks (default 512, 16 to 4096).",
                        ),
                    ),
                    (
                        "include_bins",
                        prop("boolean", "Also return the bins (at most 256 values)."),
                    ),
                    (
                        "max_peaks",
                        prop("integer", "How many peaks to list (default 12)."),
                    ),
                ],
                &[],
            ),
            true,
        ),
        tool(
            "get_receiver_health",
            "Receiver health (why it is not decoding)",
            "Lock, level, SNR and plain-language hints about why the decoder is not decoding.",
            schema(&[], &[]),
            true,
        ),
    ]
}

/// How an assistant should use the tools (the `onair://guide` resource).
pub const GUIDE: &str = "OnAir MCP guide for AI assistants\n\n\
OnAir is a software-defined-radio receiver with several hundred decoder modes. You drive it with tools.\n\n\
Typical flow for 'decode X on F MHz':\n\
1. get_status / list_radios: is a radio there and running? (The radio 'Test signal' is a built-in synthetic signal of the selected mode, not real RF.)\n\
2. list_modes {query: 'X'} -> set_mode {mode: id, frequency_mhz: F}.\n\
3. get_decoder_state and get_messages show what it decodes.\n\
4. If it does not lock: get_receiver_health and get_spectrum give hints (gain, wrong frequency, no signal).\n\n\
Notes:\n\
- Every tool call is shown to the user in OnAir's activity log.\n\
- Frequencies are in MHz.\n\
- There are no tools for files, settings, keys or transmitting. Encrypted traffic is never decoded.\n";

fn rpc_error(id: Value, code: i64, msg: &str) -> String {
    json!({"jsonrpc": "2.0", "id": id, "error": {"code": code, "message": msg}}).to_string()
}

fn rpc_result(id: Value, result: Value) -> String {
    json!({"jsonrpc": "2.0", "id": id, "result": result}).to_string()
}

fn tool_json(t: &Tool) -> Value {
    json!({
        "name": t.name, "title": t.title, "description": t.description, "inputSchema": t.schema,
        "annotations": {"title": t.title, "readOnlyHint": t.read_only, "destructiveHint": false, "idempotentHint": true, "openWorldHint": false}
    })
}

fn mode_row(d: &onair_core::ModeDef) -> Value {
    json!({
        "number": bridge::mode_number(d.info.id), "id": d.info.id.0, "name": d.info.name, "group": d.info.group,
        "blurb": d.info.blurb, "usual_mhz": (d.info.default_frequency / 1e3).round() / 1e3,
    })
}

impl Mcp {
    pub fn new(bridge: Arc<Bridge>, opt: McpOptions) -> Mcp {
        Mcp {
            bridge,
            opt,
            st: Mutex::new(State {
                log: VecDeque::new(),
                seq: 0,
                window: VecDeque::new(),
                client: String::new(),
                sink: None,
            }),
            tool_lock: Mutex::new(()),
        }
    }

    fn st(&self) -> std::sync::MutexGuard<'_, State> {
        self.st.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// A function that sees each activity entry (the server prints them).
    pub fn set_activity_sink(&self, f: impl Fn(&Activity) + Send + Sync + 'static) {
        self.st().sink = Some(Arc::new(f));
    }

    /// The activity entries after `since`.
    pub fn activity(&self, since: u64) -> Vec<Activity> {
        self.st()
            .log
            .iter()
            .filter(|a| a.seq > since)
            .cloned()
            .collect()
    }

    /// The name the client gave in `initialize`.
    pub fn client_name(&self) -> String {
        self.st().client.clone()
    }

    fn record(&self, tool: &str, args: &Value, ok: bool, outcome: &str) {
        let (a, sink) = {
            let mut s = self.st();
            s.seq += 1;
            let a = Activity {
                seq: s.seq,
                time: now(),
                tool: tool.into(),
                args: if args.is_null() {
                    String::new()
                } else {
                    clip(&args.to_string(), 300)
                },
                ok,
                outcome: clip(outcome, 300),
            };
            s.log.push_back(a.clone());
            while s.log.len() > 500 {
                s.log.pop_front();
            }
            (a, s.sink.clone())
        };
        if let Some(f) = sink {
            f(&a);
        }
    }

    fn rate_ok(&self) -> bool {
        let mut s = self.st();
        let t = Instant::now();
        while s
            .window
            .front()
            .is_some_and(|w| t.duration_since(*w) > Duration::from_secs(60))
        {
            s.window.pop_front();
        }
        if s.window.len() >= self.opt.max_calls_per_minute.max(1) {
            return false;
        }
        s.window.push_back(t);
        true
    }

    /// One JSON-RPC message in, the answer out ("" for a notification).
    pub fn handle_message(&self, text: &str) -> String {
        let msg: Value = match serde_json::from_str(text) {
            Ok(v) => v,
            Err(e) => return rpc_error(Value::Null, -32700, &format!("Parse error: {e}")),
        };
        if msg.is_array() {
            return rpc_error(Value::Null, -32600, "Batches are not supported");
        }
        let Some(m) = msg.as_object() else {
            return rpc_error(Value::Null, -32600, "Invalid request");
        };
        let id = m.get("id").cloned();
        if let Some(i) = &id
            && !(i.is_string() || i.is_number())
        {
            return rpc_error(
                Value::Null,
                -32600,
                "Invalid request: id must be a string or a number",
            );
        }
        let idv = id.clone().unwrap_or(Value::Null);
        let Some(method) = m.get("method") else {
            if m.contains_key("result") || m.contains_key("error") {
                return String::new(); // an answer from the client: ignore it
            }
            return rpc_error(idv, -32600, "Invalid request: no method");
        };
        let (Some(method), Some("2.0")) =
            (method.as_str(), m.get("jsonrpc").and_then(Value::as_str))
        else {
            return rpc_error(
                idv,
                -32600,
                "Invalid request: jsonrpc must be \"2.0\" and method a string",
            );
        };
        if id.is_none() {
            return String::new(); // notifications/initialized, notifications/cancelled
        }
        let params = match m.get("params") {
            None => Map::new(),
            Some(Value::Object(p)) => p.clone(),
            Some(_) => return rpc_error(idv, -32602, "params must be an object"),
        };
        self.dispatch(idv, method, &params)
    }

    fn dispatch(&self, idv: Value, method: &str, params: &Map<String, Value>) -> String {
        let s = |k: &str| {
            params
                .get(k)
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_owned()
        };
        let pv = Value::Object(params.clone());
        match method {
            "initialize" => {
                let want = s("protocolVersion");
                let use_v = VERSIONS
                    .iter()
                    .find(|v| **v == want)
                    .copied()
                    .unwrap_or(VERSIONS[0]);
                let ci = params.get("clientInfo").cloned().unwrap_or(Value::Null);
                self.st().client = ci
                    .get("name")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_owned();
                self.record("initialize", &ci, true, &format!("protocol {use_v}"));
                rpc_result(
                    idv,
                    json!({
                        "protocolVersion": use_v,
                        "capabilities": {"tools": {"listChanged": false}, "resources": {"subscribe": false, "listChanged": false}, "prompts": {"listChanged": false}},
                        "serverInfo": {"name": self.opt.server_name, "title": "OnAir software-defined radio", "version": self.opt.server_version},
                        "instructions": "OnAir drives a software-defined radio. Read the onair://guide resource first. Typical: get_status, list_modes, set_mode {mode, frequency_mhz}, get_messages. All your calls are shown to the user."
                    }),
                )
            }
            "ping" | "logging/setLevel" => rpc_result(idv, json!({})),
            "completion/complete" => {
                rpc_result(idv, json!({"completion": {"values": [], "hasMore": false}}))
            }
            "tools/list" => {
                let list: Vec<Value> = tools().iter().map(tool_json).collect();
                rpc_result(idv, json!({"tools": list}))
            }
            "tools/call" => {
                let name = s("name");
                if name.is_empty() {
                    return rpc_error(idv, -32602, "params.name is required");
                }
                if !tools().iter().any(|t| t.name == name) {
                    return rpc_error(idv, -32602, &format!("Unknown tool: {name}"));
                }
                let args = params.get("arguments").cloned().unwrap_or(json!({}));
                rpc_result(idv, self.call_tool(&name, &args))
            }
            "resources/list" => rpc_result(
                idv,
                json!({"resources": [
                    {"uri": "onair://guide", "name": "OnAir guide for AI assistants", "description": "How to use the OnAir tools.", "mimeType": "text/plain"},
                    {"uri": "onair://status", "name": "Receiver status", "description": "Running, radio, mode, frequency, sample rate, gain.", "mimeType": "application/json"},
                    {"uri": "onair://modes", "name": "Decoder modes", "description": "All decoder modes with number, id, name and group.", "mimeType": "application/json"},
                    {"uri": "onair://activity", "name": "AI activity log", "description": "The tool calls an AI made in this session.", "mimeType": "application/json"}
                ]}),
            ),
            "resources/templates/list" => rpc_result(
                idv,
                json!({"resourceTemplates": [{"uriTemplate": "onair://mode/{id}", "name": "Mode information", "description": "One decoder mode. {id} is an id, name or number from list_modes.", "mimeType": "application/json"}]}),
            ),
            "resources/read" => {
                let uri = s("uri");
                match self.read_resource(&uri) {
                    Ok((mime, text)) => {
                        self.record("resources/read", &pv, true, &uri);
                        rpc_result(
                            idv,
                            json!({"contents": [{"uri": uri, "mimeType": mime, "text": text}]}),
                        )
                    }
                    Err(e) => {
                        self.record("resources/read", &pv, false, &e);
                        rpc_error(idv, -32002, &format!("{e}: {uri}"))
                    }
                }
            }
            "prompts/list" => rpc_result(
                idv,
                json!({"prompts": [
                    {"name": "find_and_decode", "title": "Find a signal and decode it", "description": "Decode a kind of signal near a frequency.",
                     "arguments": [{"name": "signal", "description": "What to look for, e.g. AIS, ADS-B, pagers.", "required": true}, {"name": "frequency_mhz", "description": "Roughly where, in MHz.", "required": false}]},
                    {"name": "why_not_decoding", "title": "Why is nothing decoding?", "description": "Diagnose why the receiver is not decoding and suggest fixes.", "arguments": []}
                ]}),
            ),
            "prompts/get" => {
                let name = s("name");
                match prompt_text(&name, params.get("arguments")) {
                    Ok(text) => {
                        self.record("prompts/get", &pv, true, &name);
                        rpc_result(
                            idv,
                            json!({"description": name, "messages": [{"role": "user", "content": {"type": "text", "text": text}}]}),
                        )
                    }
                    Err(e) => rpc_error(idv, -32602, &e),
                }
            }
            _ => rpc_error(idv, -32601, &format!("Method not found: {method}")),
        }
    }

    fn read_resource(&self, uri: &str) -> Result<(&'static str, String), String> {
        let b = &self.bridge;
        Ok(match uri {
            "onair://guide" => ("text/plain", GUIDE.into()),
            "onair://status" => ("application/json", b.status_json()),
            "onair://modes" => ("application/json", bridge::modes_json()),
            "onair://activity" => {
                let v: Vec<Value> = self
                    .activity(0)
                    .iter()
                    .map(|a| json!({"time": a.time, "tool": a.tool, "args": a.args, "ok": a.ok, "outcome": a.outcome}))
                    .collect();
                ("application/json", Value::Array(v).to_string())
            }
            u if u.starts_with("onair://mode/") => {
                let d = bridge::mode_by_key(&u[13..]).ok_or("no such mode")?;
                ("application/json", mode_row(d).to_string())
            }
            _ => return Err("unknown resource".into()),
        })
    }

    /// Run a tool: the MCP `tools/call` result.
    pub fn call_tool(&self, name: &str, args: &Value) -> Value {
        let fail = |m: &str| {
            self.record(name, args, false, m);
            json!({"content": [{"type": "text", "text": m}], "isError": true})
        };
        let a = match args {
            Value::Object(o) => o.clone(),
            Value::Null => Map::new(),
            _ => return fail("arguments must be an object"),
        };
        if !tools().iter().any(|t| t.name == name) {
            return fail(&format!("Unknown tool '{name}'."));
        }
        if !self.rate_ok() {
            return fail(&format!(
                "Rate limit: more than {} tool calls in a minute. Wait a little.",
                self.opt.max_calls_per_minute
            ));
        }
        let _one = self.tool_lock.lock().unwrap_or_else(|e| e.into_inner());
        match self.run_tool(name, &a) {
            Ok(v) => {
                let mut txt = v.to_string();
                let max = self.opt.max_result_bytes;
                if txt.len() > max {
                    let mut e = max;
                    while !txt.is_char_boundary(e) {
                        e -= 1;
                    }
                    txt = format!(
                        "{}... [result cut at {max} bytes; ask for less, e.g. a smaller limit]",
                        &txt[..e]
                    );
                }
                self.record(name, args, true, "ok");
                json!({"content": [{"type": "text", "text": txt}], "isError": false})
            }
            Err(ToolError(m)) => fail(&m),
        }
    }

    fn status(&self) -> Value {
        let v: Value = serde_json::from_str(&self.bridge.status_json()).unwrap_or(Value::Null);
        let mut o = Map::new();
        if let Some(src) = v.as_object() {
            for (k, x) in src {
                if k == "frequencyHz" {
                    if let Some(f) = x.as_f64() {
                        o.insert("frequency_mhz".into(), json!((f / 1e3).round() / 1e3));
                    }
                } else {
                    o.insert(k.clone(), x.clone());
                }
            }
        }
        Value::Object(o)
    }

    /// Wait (at most `ms`) until the published state passes `ok`.
    fn wait_for(&self, ms: u64, ok: impl Fn(&onair_engine::Snapshot) -> bool) {
        let t = Instant::now();
        while t.elapsed() < Duration::from_millis(ms) {
            if ok(&self.bridge.snapshot()) {
                return;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    fn ctl(&self, c: Control) -> Result<(), ToolError> {
        self.bridge.control(c).map_err(ToolError)
    }

    fn tune_to(&self, mhz: f64) -> Result<f64, ToolError> {
        let hz = mhz * 1e6;
        self.bridge.set_frequency(hz).map_err(ToolError)?;
        Ok(hz)
    }

    fn device_arg(&self, a: &Map<String, Value>) -> Result<Option<usize>, ToolError> {
        match num_arg(a, "device")? {
            None => Ok(None),
            Some(v) if v >= 0.0 && v == v.floor() && (v as usize) < self.bridge.devices().len() => {
                Ok(Some(v as usize))
            }
            Some(_) => err("no such radio index (see list_radios)"),
        }
    }

    fn run_tool(&self, name: &str, a: &Map<String, Value>) -> ToolResult {
        let b = &self.bridge;
        match name {
            "list_radios" => Ok(
                json!({"radios": serde_json::from_str::<Value>(&b.devices_json()).unwrap_or(Value::Null)}),
            ),
            "get_status" => Ok(self.status()),
            "set_radio" => {
                // Check all arguments before any change.
                let dev = self.device_arg(a)?;
                let auto = bool_arg(a, "auto_gain")?;
                let gain = num_arg(a, "gain_db")?;
                if gain.is_some_and(|g| !(-100.0..=200.0).contains(&g)) {
                    return err("gain_db out of range");
                }
                let freq = num_arg(a, "frequency_mhz")?;
                let mut changed = Vec::new();
                if let Some(d) = dev {
                    self.ctl(Control::Stop)?;
                    self.ctl(Control::Start(Some(d)))?;
                    changed.push("device");
                }
                if let Some(on) = auto {
                    self.ctl(Control::Gain(if on {
                        None
                    } else {
                        Some(b.metrics().gain_db as f32)
                    }))?;
                    changed.push("auto_gain");
                }
                if let Some(g) = gain {
                    self.ctl(Control::Gain(Some(g as f32)))?;
                    changed.push("gain");
                }
                if let Some(f) = freq {
                    let hz = self.tune_to(f)?;
                    self.wait_for(1000, |s| (s.center + s.offset - hz).abs() < 1.0);
                    changed.push("frequency");
                }
                Ok(json!({"changed": changed, "status": self.status()}))
            }
            "tune" => {
                let hz = self.tune_to(need_num(a, "frequency_mhz")?)?;
                if !b.snapshot().running {
                    self.ctl(Control::Start(None))?;
                }
                self.wait_for(1500, |s| {
                    s.running && (s.center + s.offset - hz).abs() < 1.0
                });
                Ok(self.status())
            }
            "start_receiver" => {
                let d = self.device_arg(a)?;
                if b.snapshot().running && d.is_none() {
                    return Ok(self.status());
                }
                self.ctl(Control::Start(d))?;
                self.wait_for(1500, |s| s.running);
                Ok(self.status())
            }
            "stop_receiver" => {
                self.ctl(Control::Stop)?;
                self.wait_for(1500, |s| !s.running);
                Ok(self.status())
            }
            "list_modes" => {
                let q = a
                    .get("query")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .trim()
                    .to_lowercase();
                let lim = num_arg(a, "limit")?.unwrap_or(40.0).clamp(1.0, 200.0) as usize;
                let rows: Vec<&onair_core::ModeDef> = onair_modes::registry::all()
                    .iter()
                    .filter(|d| q.is_empty() || d.info.matches(&q))
                    .collect();
                let modes: Vec<Value> = rows.iter().take(lim).map(|d| mode_row(d)).collect();
                Ok(json!({"total_matching": rows.len(), "returned": modes.len(), "modes": modes}))
            }
            "set_mode" => {
                let key = a
                    .get("mode")
                    .and_then(Value::as_str)
                    .ok_or_else(|| ToolError("mode is required".into()))?;
                let d = bridge::mode_by_key(key).ok_or_else(|| {
                    ToolError(format!("no mode '{key}': call list_modes to find the id"))
                })?;
                let freq = num_arg(a, "frequency_mhz")?;
                let start = bool_arg(a, "start")?.unwrap_or(true);
                self.ctl(Control::Mode(d.info.id))?;
                let hz = match freq {
                    Some(f) => Some(self.tune_to(f)?),
                    None => None,
                };
                if start {
                    self.ctl(Control::Start(None))?;
                }
                let id = d.info.id;
                self.wait_for(2000, |s| {
                    s.mode == Some(id) && hz.is_none_or(|h| (s.center + s.offset - h).abs() < 1.0)
                });
                Ok(json!({"mode": mode_row(d), "status": self.status()}))
            }
            "get_decoder_state" => {
                let mut seq = 0;
                let tel: Value =
                    serde_json::from_str(&b.telemetry_json(&mut seq)).unwrap_or(Value::Null);
                Ok(json!({"status": self.status(), "decoder": tel}))
            }
            "get_messages" => {
                let max = num_arg(a, "max")?.unwrap_or(50.0).clamp(1.0, 200.0) as usize;
                let mut lines = Vec::new();
                let (gap, cur) = match num_arg(a, "since")? {
                    Some(s) => {
                        let mut c = s.max(0.0) as u64;
                        (b.events_since(&mut c, max, &mut lines), c)
                    }
                    None => {
                        let mut c = 0;
                        b.events_since(&mut c, bridge::EVENT_RING, &mut lines);
                        let from = lines.len().saturating_sub(max);
                        lines.drain(..from);
                        (false, c)
                    }
                };
                let msgs: Vec<Value> = lines
                    .iter()
                    .map(|l| serde_json::from_str(l).unwrap_or_else(|_| Value::String(l.clone())))
                    .collect();
                Ok(
                    json!({"message_stream": true, "next": cur, "gap": gap, "count": msgs.len(), "messages": msgs}),
                )
            }
            "get_spectrum" => {
                let bins = num_arg(a, "bins")?.unwrap_or(512.0).clamp(16.0, 4096.0) as usize;
                let peaks = num_arg(a, "max_peaks")?.unwrap_or(12.0).clamp(1.0, 40.0) as usize;
                let with_bins = bool_arg(a, "include_bins")?.unwrap_or(false);
                let snap = b.snapshot();
                if !snap.running || snap.spectrum.is_empty() {
                    return err(
                        "no spectrum: the receiver is not running or has not delivered samples (call start_receiver)",
                    );
                }
                let db = bridge::decimate_max(&snap.spectrum, bins);
                let mut o = spectrum_summary(&db, snap.center, snap.sample_rate, peaks);
                if with_bins {
                    let v: Vec<f64> = bridge::decimate_max(&db, 256)
                        .iter()
                        .map(|d| (f64::from(*d) * 10.0).round() / 10.0)
                        .collect();
                    o["bins_dbfs"] = json!(v);
                }
                Ok(o)
            }
            "get_receiver_health" => {
                let snap = b.snapshot();
                let st = &snap.status;
                let mut hints: Vec<String> = Vec::new();
                if !snap.running {
                    hints.push("The receiver is not running: call start_receiver.".into());
                }
                if let Some(e) = &snap.error {
                    hints.push(format!("The engine reports an error: {e}"));
                }
                if snap.running && !st.locked {
                    hints.push("The decoder has no lock: check the frequency and the mode (list_modes), or look at get_spectrum for a signal.".into());
                }
                if snap.running && st.level_db > -3.0 {
                    hints.push(
                        "The input level is near full scale: lower the gain (set_radio gain_db)."
                            .into(),
                    );
                }
                if snap.running && st.level_db < -90.0 {
                    hints.push(
                        "The signal level is very low: raise the gain or check the antenna.".into(),
                    );
                }
                if snap.dropped > 0 {
                    hints.push(format!("{} blocks or messages were dropped: the computer may be too slow for this mode.", snap.dropped));
                }
                if hints.is_empty() {
                    hints.push("No problem seen.".into());
                }
                Ok(
                    json!({"status": self.status(), "locked": st.locked, "level_db": st.level_db, "snr_db": st.snr_db, "hints": hints}),
                )
            }
            _ => err("unknown tool"),
        }
    }
}

fn prompt_text(name: &str, args: Option<&Value>) -> Result<String, String> {
    let g = |k: &str| match args.and_then(|a| a.get(k)) {
        Some(Value::String(s)) => s.clone(),
        Some(Value::Number(n)) => n.to_string(),
        _ => String::new(),
    };
    match name {
        "find_and_decode" => {
            let (sig, f) = (g("signal"), g("frequency_mhz"));
            if sig.is_empty() {
                return Err("argument 'signal' is required".into());
            }
            let (near, with) = if f.is_empty() { (String::new(), String::new()) } else { (format!(" around {f} MHz"), format!(" with frequency_mhz {f}")) };
            Ok(format!(
                "Use the OnAir tools to decode {sig}{near}. Start with get_status, find the mode with list_modes, then set_mode{with}. If it does not lock, call get_receiver_health and get_spectrum, fix what they suggest and try again. When it decodes, summarise what you got (get_decoder_state, get_messages)."
            ))
        }
        "why_not_decoding" => Ok("OnAir is not decoding anything. Call get_status and get_receiver_health, look at get_spectrum, and explain in plain words what is wrong and what I should change. Apply safe fixes yourself (gain, frequency) and tell me what you changed.".into()),
        _ => Err("unknown prompt".into()),
    }
}

/// Peaks of a spectrum line: local maxima 8 dB over the median, width where
/// the level falls 6 dB.
pub fn spectrum_summary(db: &[f32], center: f64, rate: f64, max_peaks: usize) -> Value {
    let n = db.len();
    let mut sorted: Vec<f32> = db.iter().copied().filter(|v| v.is_finite()).collect();
    sorted.sort_by(f32::total_cmp);
    let floor = sorted.get(sorted.len() / 2).copied().unwrap_or(-120.0);
    let bin = if n > 0 { rate / n as f64 } else { 0.0 };
    let f0 = center - rate / 2.0;
    let mut pk: Vec<(f32, usize)> = (1..n.saturating_sub(1))
        .filter(|&i| db[i] >= floor + 8.0 && db[i] >= db[i - 1] && db[i] > db[i + 1])
        .map(|i| (db[i], i))
        .collect();
    pk.sort_by(|x, y| y.0.total_cmp(&x.0));
    let mut taken: Vec<usize> = Vec::new();
    let mut peaks = Vec::new();
    for (v, i) in pk {
        if peaks.len() >= max_peaks {
            break;
        }
        if taken.iter().any(|t| t.abs_diff(i) < 3) {
            continue;
        }
        taken.push(i);
        let (mut l, mut r) = (i, i);
        while l > 0 && db[l] > v - 6.0 {
            l -= 1;
        }
        while r + 1 < n && db[r] > v - 6.0 {
            r += 1;
        }
        peaks.push(json!({
            "frequency_mhz": (f0 + (i as f64 + 0.5) * bin).round() / 1e6,
            "over_floor_db": (f64::from(v - floor) * 10.0).round() / 10.0,
            "width_khz": ((r - l) as f64 * bin / 100.0).round() / 10.0,
        }));
    }
    json!({"centre_mhz": center / 1e6, "span_mhz": rate / 1e6, "noise_floor_dbfs": (f64::from(floor) * 10.0).round() / 10.0, "peaks": peaks})
}

impl crate::api::McpHandler for Mcp {
    fn handle_http(&self, method: &str, body: &str) -> (u16, String) {
        match method {
            "GET" => (
                405,
                "this server has no event stream; POST JSON-RPC to /mcp".into(),
            ),
            "DELETE" => (200, String::new()),
            _ if body.trim().is_empty() => (400, "{\"error\":\"empty body\"}".into()),
            _ => {
                let out = self.handle_message(body);
                if out.is_empty() {
                    (202, out)
                } else {
                    (200, out)
                }
            }
        }
    }
}

/// The stdio transport: one JSON-RPC message per line in, one answer per
/// line out. Ends at the end of the input.
pub fn run_stdio(m: &Mcp, input: impl BufRead, mut out: impl Write) -> std::io::Result<()> {
    for line in input.lines() {
        let line = line?;
        let line = line.trim_end_matches(['\r', ' ']);
        if line.is_empty() {
            continue;
        }
        let r = m.handle_message(line);
        if !r.is_empty() {
            writeln!(out, "{r}")?;
            out.flush()?;
        }
    }
    Ok(())
}

/// The text a user pastes into the Claude Desktop configuration.
pub fn snippet_claude_desktop(exe: &str, url: &str, token: &str) -> String {
    let esc = |s: &str| s.replace('\\', "\\\\").replace('"', "\\\"");
    if !exe.is_empty() {
        return format!(
            "{{\n  \"mcpServers\": {{\n    \"onair\": {{\n      \"command\": \"{}\",\n      \"args\": [\"--mcp-stdio\"]\n    }}\n  }}\n}}\n",
            esc(exe)
        );
    }
    let mut a = format!("\"-y\", \"mcp-remote\", \"{}\"", esc(url));
    if !token.is_empty() {
        a += &format!(", \"--header\", \"Authorization:Bearer {}\"", esc(token));
    }
    format!(
        "{{\n  \"mcpServers\": {{\n    \"onair\": {{\n      \"command\": \"npx\",\n      \"args\": [{a}]\n    }}\n  }}\n}}\n"
    )
}

/// The command that adds the server to Claude Code.
pub fn snippet_claude_code(url: &str, token: &str) -> String {
    let mut c = format!("claude mcp add --transport http onair {url}");
    if !token.is_empty() {
        c += &format!(" --header \"Authorization: Bearer {token}\"");
    }
    c + "\n"
}

#[cfg(test)]
mod tests;
