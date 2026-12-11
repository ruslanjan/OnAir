// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

/// The start of the address of one mode resource.
const MODE_URI: &str = "rusty-air-sdr://mode/";

use super::*;

impl Mcp {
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
                        "serverInfo": {"name": self.opt.server_name, "title": "RustyAirSDR software-defined radio", "version": self.opt.server_version},
                        "instructions": "RustyAirSDR drives a software-defined radio. Read the rusty-air-sdr://guide resource first. Typical: get_status, list_modes, set_mode {mode, frequency_mhz}, get_messages. All your calls are shown to the user."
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
                    {"uri": "rusty-air-sdr://guide", "name": "RustyAirSDR guide for AI assistants", "description": "How to use the RustyAirSDR tools.", "mimeType": "text/plain"},
                    {"uri": "rusty-air-sdr://status", "name": "Receiver status", "description": "Running, radio, mode, frequency, sample rate, gain.", "mimeType": "application/json"},
                    {"uri": "rusty-air-sdr://modes", "name": "Decoder modes", "description": "All decoder modes with number, id, name and group.", "mimeType": "application/json"},
                    {"uri": "rusty-air-sdr://activity", "name": "AI activity log", "description": "The tool calls an AI made in this session.", "mimeType": "application/json"}
                ]}),
            ),
            "resources/templates/list" => rpc_result(
                idv,
                json!({"resourceTemplates": [{"uriTemplate": "rusty-air-sdr://mode/{id}", "name": "Mode information", "description": "One decoder mode. {id} is an id, name or number from list_modes.", "mimeType": "application/json"}]}),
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
            "rusty-air-sdr://guide" => ("text/plain", GUIDE.into()),
            "rusty-air-sdr://status" => ("application/json", b.status_json()),
            "rusty-air-sdr://modes" => ("application/json", bridge::modes_json()),
            "rusty-air-sdr://activity" => {
                let v: Vec<Value> = self
                    .activity(0)
                    .iter()
                    .map(|a| json!({"time": a.time, "tool": a.tool, "args": a.args, "ok": a.ok, "outcome": a.outcome}))
                    .collect();
                ("application/json", Value::Array(v).to_string())
            }
            u if u.starts_with(MODE_URI) => {
                let d = bridge::mode_by_key(&u[MODE_URI.len()..]).ok_or("no such mode")?;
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
    pub(super) fn status(&self) -> Value {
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
    pub(super) fn wait_for(&self, ms: u64, ok: impl Fn(&rusty_air_sdr_engine::Snapshot) -> bool) {
        let t = Instant::now();
        while t.elapsed() < Duration::from_millis(ms) {
            if ok(&self.bridge.snapshot()) {
                return;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
    }
    pub(super) fn ctl(&self, c: Control) -> Result<(), ToolError> {
        self.bridge.control(c).map_err(ToolError)
    }
    pub(super) fn tune_to(&self, mhz: f64) -> Result<f64, ToolError> {
        let hz = mhz * 1e6;
        self.bridge.set_frequency(hz).map_err(ToolError)?;
        Ok(hz)
    }
    pub(super) fn device_arg(&self, a: &Map<String, Value>) -> Result<Option<usize>, ToolError> {
        match num_arg(a, "device")? {
            None => Ok(None),
            Some(v) if v >= 0.0 && v == v.floor() && (v as usize) < self.bridge.devices().len() => {
                Ok(Some(v as usize))
            }
            Some(_) => err("no such radio index (see list_radios)"),
        }
    }
}
