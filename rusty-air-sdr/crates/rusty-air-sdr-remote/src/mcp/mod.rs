// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The MCP server (Model Context Protocol, JSON-RPC 2.0; C++
//! `core/src/mcp/`, `docs/MCP.md`): an AI assistant drives the receiver
//! through tools. Transports: stdio (`rustyairsdr-server --mcp-stdio`) and the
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

mod protocol;
mod run;
mod tools;

use run::prompt_text;
pub use run::{run_stdio, snippet_claude_code, snippet_claude_desktop, spectrum_summary};
use tools::{
    bool_arg, clip, err, mode_row, need_num, now, num_arg, rpc_error, rpc_result, tool_json, tools,
};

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

struct Tool {
    name: &'static str,
    title: &'static str,
    description: &'static str,
    schema: Value,
    read_only: bool,
}

/// How an assistant should use the tools (the `rusty-air-sdr://guide` resource).
pub const GUIDE: &str = "RustyAirSDR MCP guide for AI assistants\n\n\
RustyAirSDR is a software-defined-radio receiver with several hundred decoder modes. You drive it with tools.\n\n\
Typical flow for 'decode X on F MHz':\n\
1. get_status / list_radios: is a radio there and running? (The radio 'Test signal' is a built-in synthetic signal of the selected mode, not real RF.)\n\
2. list_modes {query: 'X'} -> set_mode {mode: id, frequency_mhz: F}.\n\
3. get_decoder_state and get_messages show what it decodes.\n\
4. If it does not lock: get_receiver_health and get_spectrum give hints (gain, wrong frequency, no signal).\n\n\
Notes:\n\
- Every tool call is shown to the user in RustyAirSDR's activity log.\n\
- Frequencies are in MHz.\n\
- There are no tools for files, settings, keys or transmitting. Encrypted traffic is never decoded.\n";

#[cfg(test)]
mod tests;
