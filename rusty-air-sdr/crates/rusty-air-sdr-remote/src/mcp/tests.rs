// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use rusty_air_sdr_core::ModeId;
use rusty_air_sdr_engine::Snapshot;

fn call(m: &Mcp, req: Value) -> Value {
    serde_json::from_str(&m.handle_message(&req.to_string())).unwrap()
}

fn rpc(m: &Mcp, method: &str, params: Value) -> Value {
    call(
        m,
        json!({"jsonrpc": "2.0", "id": 1, "method": method, "params": params}),
    )
}

fn run(m: &Mcp, name: &str, args: Value) -> (bool, Value) {
    let r = rpc(m, "tools/call", json!({"name": name, "arguments": args}));
    let res = &r["result"];
    let text = res["content"][0]["text"].as_str().unwrap().to_owned();
    let v = serde_json::from_str(&text).unwrap_or(Value::String(text));
    (res["isError"].as_bool().unwrap(), v)
}

fn mcp() -> (Mcp, Arc<Bridge>) {
    let b = Arc::new(Bridge::new(bridge::default_devices(ModeId("fm"))));
    (Mcp::new(b.clone(), McpOptions::default()), b)
}

#[test]
fn protocol() {
    let (m, _) = mcp();
    let r = rpc(
        &m,
        "initialize",
        json!({"protocolVersion": "2025-03-26", "clientInfo": {"name": "test"}}),
    );
    assert_eq!(r["result"]["protocolVersion"], "2025-03-26");
    assert_eq!(r["result"]["serverInfo"]["name"], "rustyairsdr");
    assert_eq!(m.client_name(), "test");
    let r = call(
        &m,
        json!({"jsonrpc": "2.0", "id": "a", "method": "initialize", "params": {"protocolVersion": "1999"}}),
    );
    assert_eq!(
        (r["id"].as_str(), r["result"]["protocolVersion"].as_str()),
        (Some("a"), Some("2025-06-18"))
    );
    assert_eq!(
        m.handle_message("{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}"),
        ""
    );
    assert_eq!(call(&m, json!({"x": 1}))["error"]["code"], -32600);
    let bad: Value = serde_json::from_str(&m.handle_message("{bad")).unwrap();
    assert_eq!(bad["error"]["code"], -32700);
    assert_eq!(call(&m, json!([1]))["error"]["code"], -32600);
    assert_eq!(
        call(&m, json!({"jsonrpc": "1.0", "id": 1, "method": "ping"}))["error"]["code"],
        -32600
    );
    assert_eq!(
        call(&m, json!({"jsonrpc": "2.0", "id": [1], "method": "ping"}))["error"]["code"],
        -32600
    );
    assert_eq!(rpc(&m, "nope", json!({}))["error"]["code"], -32601);
    assert_eq!(rpc(&m, "ping", json!(3))["error"]["code"], -32602);
    assert_eq!(rpc(&m, "ping", json!({}))["result"], json!({}));
    let r = rpc(&m, "tools/list", json!({}));
    let list = r["result"]["tools"].as_array().unwrap();
    let names: Vec<&str> = list.iter().map(|t| t["name"].as_str().unwrap()).collect();
    assert!(names.contains(&"set_mode") && names.len() == 12);
    assert!(
        !names.iter().any(|n| n.starts_with("tx")),
        "no transmit tools"
    );
    assert!(list.iter().all(|t| t["inputSchema"]["type"] == "object"));
    assert_eq!(
        rpc(&m, "tools/call", json!({"name": "read_file"}))["error"]["code"],
        -32602
    );
    let r = rpc(&m, "resources/read", json!({"uri": "rusty-air-sdr://guide"}));
    assert!(
        r["result"]["contents"][0]["text"]
            .as_str()
            .unwrap()
            .contains("guide")
    );
    let r = rpc(&m, "resources/read", json!({"uri": "rusty-air-sdr://mode/ais"}));
    assert!(
        r["result"]["contents"][0]["text"]
            .as_str()
            .unwrap()
            .contains("\"id\":\"ais\"")
    );
    assert_eq!(
        rpc(&m, "resources/read", json!({"uri": "file:///etc/passwd"}))["error"]["code"],
        -32002
    );
    let r = rpc(
        &m,
        "prompts/get",
        json!({"name": "find_and_decode", "arguments": {"signal": "AIS", "frequency_mhz": 162}}),
    );
    assert!(
        r["result"]["messages"][0]["content"]["text"]
            .as_str()
            .unwrap()
            .contains("around 162 MHz")
    );
    assert_eq!(
        rpc(&m, "prompts/get", json!({"name": "find_and_decode"}))["error"]["code"],
        -32602
    );
    let r = rpc(&m, "resources/read", json!({"uri": "rusty-air-sdr://activity"}));
    assert!(
        r["result"]["contents"][0]["text"]
            .as_str()
            .unwrap()
            .contains("initialize")
    );

    use crate::api::McpHandler;
    assert_eq!(m.handle_http("GET", "").0, 405);
    assert_eq!(
        m.handle_http("POST", "{\"jsonrpc\":\"2.0\",\"method\":\"x\"}"),
        (202, String::new())
    );
    assert_eq!(m.handle_http("POST", " ").0, 400);

    let mut out = Vec::new();
    let input = "{\"jsonrpc\":\"2.0\",\"id\":7,\"method\":\"ping\"}\r\n\n{\"jsonrpc\":\"2.0\",\"method\":\"n\"}\n";
    run_stdio(&m, input.as_bytes(), &mut out).unwrap();
    let line: Value = serde_json::from_slice(&out).unwrap();
    assert_eq!(line, json!({"jsonrpc": "2.0", "id": 7, "result": {}}));
    assert_eq!(out.iter().filter(|c| **c == b'\n').count(), 1);
}

#[test]
fn tools_over_the_bridge() {
    let (m, b) = mcp();
    let (e, v) = run(&m, "list_modes", json!({"query": "ais", "limit": "5"}));
    assert!(
        !e && v["modes"]
            .as_array()
            .unwrap()
            .iter()
            .any(|x| x["id"] == "ais"),
        "{v}"
    );
    let (e, v) = run(&m, "list_radios", json!({}));
    assert!(!e && v["radios"].is_array(), "{v}");
    let (e, v) = run(&m, "set_mode", json!({"mode": "nothing-like-this"}));
    assert!(e && v.as_str().unwrap().contains("list_modes"));
    assert!(run(&m, "tune", json!({"frequency_mhz": "abc"})).0);
    assert!(run(&m, "tune", json!({})).0);
    assert!(!run(&m, "tune", json!({"frequency_mhz": "162.55"})).0);
    assert!(run(&m, "set_radio", json!({"device": 99})).0);
    assert!(
        run(&m, "get_spectrum", json!({})).0,
        "no spectrum when stopped"
    );
    let c = b.take_controls(10);
    assert_eq!(c, [Control::Frequency(162.55e6), Control::Start(None)]);

    let mut spec = vec![-90.0f32; 1024];
    spec[700] = -40.0;
    let snap = Snapshot {
        running: true,
        center: 100e6,
        sample_rate: 1.024e6,
        spectrum: spec,
        spectrum_seq: 1,
        mode: Some(ModeId("fm")),
        ..Snapshot::default()
    };
    b.publish(
        Arc::new(snap),
        &[rusty_air_sdr_core::Decode::new(ModeId("fm"), "hi")],
        1.0,
    );
    let (e, v) = run(
        &m,
        "get_spectrum",
        json!({"bins": 1024, "include_bins": true}),
    );
    assert!(!e, "{v}");
    let f = v["peaks"][0]["frequency_mhz"].as_f64().unwrap();
    assert!((f - 100.1885).abs() < 0.001, "{f}");
    assert_eq!(v["bins_dbfs"].as_array().unwrap().len(), 256);
    let (_, v) = run(&m, "get_messages", json!({}));
    assert_eq!(
        (v["count"].as_u64(), v["next"].as_u64()),
        (Some(1), Some(1)),
        "{v}"
    );
    let (_, v) = run(&m, "get_messages", json!({"since": 1}));
    assert_eq!(v["count"], 0);
    let (_, v) = run(&m, "get_receiver_health", json!({}));
    assert!(
        v["hints"]
            .as_array()
            .unwrap()
            .iter()
            .any(|h| h.as_str().unwrap().contains("no lock"))
    );
    let (e, v) = run(&m, "get_decoder_state", json!({}));
    assert!(!e && v["decoder"].is_object(), "{v}");
    assert!(m.activity(0).iter().any(|a| a.tool == "tune" && a.ok));
    assert!(m.activity(0).iter().any(|a| a.tool == "set_radio" && !a.ok));
}

#[test]
fn limits() {
    let b = Arc::new(Bridge::default());
    let m = Mcp::new(
        b,
        McpOptions {
            max_calls_per_minute: 2,
            max_result_bytes: 100,
            ..McpOptions::default()
        },
    );
    let (e, v) = run(&m, "list_modes", json!({}));
    assert!(!e && v.as_str().unwrap().contains("result cut at 100 bytes"));
    run(&m, "get_status", json!({}));
    let (e, v) = run(&m, "get_status", json!({}));
    assert!(e && v.as_str().unwrap().starts_with("Rate limit"));
    assert_eq!(m.call_tool("get_status", &json!([1]))["isError"], true);
    assert!(
        snippet_claude_desktop("C:\\x\\rustyairsdr-server.exe", "", "")
            .contains("C:\\\\x\\\\rustyairsdr-server.exe")
    );
    assert!(
        snippet_claude_desktop("", "http://127.0.0.1:8786/mcp", "t")
            .contains("Authorization:Bearer t")
    );
    assert_eq!(
        snippet_claude_code("u", ""),
        "claude mcp add --transport http rusty-air-sdr u\n"
    );
}
