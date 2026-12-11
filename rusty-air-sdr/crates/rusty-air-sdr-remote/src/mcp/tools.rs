// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for McpOptions {
    fn default() -> Self {
        McpOptions {
            max_calls_per_minute: 120,
            max_result_bytes: 48 * 1024,
            server_name: "rustyairsdr".into(),
            server_version: env!("CARGO_PKG_VERSION").into(),
        }
    }
}

pub(super) fn err<T>(m: impl Into<String>) -> Result<T, ToolError> {
    Err(ToolError(m.into()))
}

pub(super) fn clip(s: &str, n: usize) -> String {
    if s.len() <= n {
        return s.to_owned();
    }
    let mut e = n;
    while !s.is_char_boundary(e) {
        e -= 1;
    }
    format!("{}...", &s[..e])
}

pub(super) fn now() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

/// A number argument; a numeric string ("15.2") is accepted too.
pub(super) fn num_arg(a: &Map<String, Value>, k: &str) -> Result<Option<f64>, ToolError> {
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

pub(super) fn need_num(a: &Map<String, Value>, k: &str) -> Result<f64, ToolError> {
    num_arg(a, k)?.ok_or_else(|| ToolError(format!("{k} is required")))
}

pub(super) fn bool_arg(a: &Map<String, Value>, k: &str) -> Result<Option<bool>, ToolError> {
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

pub(super) fn tools() -> Vec<Tool> {
    vec![
        tool(
            "list_radios",
            "List radios",
            "List the radios and sources RustyAirSDR knows (SDRs, the built-in test signal): index, name, kind. Use the index with set_radio / start_receiver.",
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
            "The decoder modes RustyAirSDR has: number, id, name, group, usual frequency. Use query to narrow it (e.g. 'ais', 'pager'). Use the id with set_mode.",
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

pub(super) fn rpc_error(id: Value, code: i64, msg: &str) -> String {
    json!({"jsonrpc": "2.0", "id": id, "error": {"code": code, "message": msg}}).to_string()
}

pub(super) fn rpc_result(id: Value, result: Value) -> String {
    json!({"jsonrpc": "2.0", "id": id, "result": result}).to_string()
}

pub(super) fn tool_json(t: &Tool) -> Value {
    json!({
        "name": t.name, "title": t.title, "description": t.description, "inputSchema": t.schema,
        "annotations": {"title": t.title, "readOnlyHint": t.read_only, "destructiveHint": false, "idempotentHint": true, "openWorldHint": false}
    })
}

pub(super) fn mode_row(d: &rusty_air_sdr_core::ModeDef) -> Value {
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
    pub(super) fn st(&self) -> std::sync::MutexGuard<'_, State> {
        self.st.lock().unwrap_or_else(|e| e.into_inner())
    }
    /// A function that sees each activity entry (the server prints them).
    pub fn set_activity_sink(&self, f: impl Fn(&Activity) + Send + Sync + 'static) {
        self.st().sink = Some(Arc::new(f));
    }
}
