// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! OnAir modes: Plugins. The C++ app loads native shared libraries through a C ABI
//! (core/src/plugin, sdk/include/rusty_air_sdr_plugin.h), or runs them in a helper process. This port
//! runs every plugin as a separate program that speaks JSON lines on stdin / stdout (the protocol
//! is in README.md): no foreign code in the program, no `unsafe`, and a plugin that crashes or
//! hangs takes nothing down with it.
//!
//! The mode `plugins` forwards the channel's IQ (or its FM audio) to the plugin and shows what
//! the plugin reports: decodes, tables, text, images and status.

pub mod host;
pub mod wire;

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ImageOut, ModeDef, ModeId, ModeInfo, Param, ParamKind,
    Receiver, Result, RxOutput, RxStatus, TableOut, TextOut,
};
use serde_json::{Map, Value, json};

use host::{PluginProcess, Up};

pub const ID: ModeId = ModeId("plugins");
/// Complex input rate (and the rate of the FM audio given to a plugin).
pub const RATE: f64 = 48_000.0;
/// Samples per message to the plugin (50 ms), whatever the block size of the caller.
pub const CHUNK: usize = 2400;

pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: ID,
        name: "Plugins",
        group: "Plugins",
        blurb: "Plugins: add decoders without rebuilding RustyAirSDR; a plugin is a program that gets the channel's IQ or audio and reports decodes and tables",
        default_frequency: 433.92e6,
        sample_rate: RATE,
        source_rate: 1_024_000.0,
        bandwidth: 40_000.0,
        band_center: 0.0,
        audio: false,
        keys: "plugins plugin add-on addon extension sdk external program json",
    },
    receiver: || Box::new(PluginRx::new()),
    generator: Some(|| Box::new(ToneBurstGen::new())),
}];

// limits on what a plugin may report (as the C++ host)
const MAX_TABLES: usize = 8;
const MAX_COLUMNS: usize = 24;
const MAX_ROWS: usize = 2000;
const MAX_CELL: usize = 512;
const MAX_TEXT: usize = 1000;
const MAX_FIELDS: usize = 32;
const MAX_SETTINGS: usize = 64;
const MAX_IMAGES: usize = 4;
const MAX_IMAGE_SIDE: u64 = 4096;
const MAX_IMAGE_BYTES: u64 = 4 << 20;
/// Messages taken from the plugin per `process` call.
const MSGS_PER_CALL: usize = 2000;
/// A plugin that has not said hello by then is reported.
const HELLO_TIMEOUT: Duration = Duration::from_millis(3500);

/// What the plugin gets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Input {
    Iq,
    FmAudio,
}

/// The plugin host mode.
pub struct PluginRx {
    command: String,
    input: Input,
    fm_deviation: f64,
    proc_: Option<PluginProcess>,
    started: Option<Instant>,
    plugin_name: String,
    plugin_version: String,
    hello: bool,
    error: String,
    plugin_status: String,
    locked: bool,
    snr_db: Option<f32>,
    /// Settings the plugin declared, with their values.
    settings: Vec<Param>,
    tables: BTreeMap<String, TableOut>,
    images: usize,
    image_keys: Vec<String>,
    pending: Vec<Complex32>,
    audio: Vec<f32>,
    fm: rusty_air_sdr_dsp::demod::FmDemod,
    seq: u64,
    sample_pos: u64,
    center: f64,
    offset: f64,
    decodes: u64,
    bad_lines: u64,
}

impl Default for PluginRx {
    fn default() -> Self {
        Self::new()
    }
}

impl PluginRx {
    pub fn new() -> Self {
        PluginRx {
            command: String::new(),
            input: Input::Iq,
            fm_deviation: 5000.0,
            proc_: None,
            started: None,
            plugin_name: String::new(),
            plugin_version: String::new(),
            hello: false,
            error: String::new(),
            plugin_status: String::new(),
            locked: false,
            snr_db: None,
            settings: Vec::new(),
            tables: BTreeMap::new(),
            images: 0,
            image_keys: Vec::new(),
            pending: Vec::new(),
            audio: Vec::new(),
            fm: rusty_air_sdr_dsp::demod::FmDemod::new(RATE as f32, 5000.0),
            seq: 0,
            sample_pos: 0,
            center: 0.0,
            offset: 0.0,
            decodes: 0,
            bad_lines: 0,
        }
    }

    /// A host running `command` at once (tests, other front ends).
    pub fn with_command(command: &str) -> Self {
        let mut r = Self::new();
        r.command = command.trim().to_owned();
        r.start();
        r
    }

    fn start(&mut self) {
        self.proc_ = None;
        self.hello = false;
        self.plugin_name.clear();
        self.plugin_version.clear();
        self.error.clear();
        self.plugin_status.clear();
        self.locked = false;
        self.snr_db = None;
        self.settings.clear();
        self.tables.clear();
        self.image_keys.clear();
        self.pending.clear();
        self.audio.clear();
        self.seq = 0;
        self.sample_pos = 0;
        self.started = None;
        if self.command.is_empty() {
            return;
        }
        match PluginProcess::start(&self.command) {
            Ok(p) => {
                self.proc_ = Some(p);
                self.started = Some(Instant::now());
                self.send(json!({
                    "type": "init",
                    "protocol": wire::PROTOCOL,
                    "mode": ID.0,
                    "input": if self.input == Input::Iq { "iq" } else { "audio" },
                    "sample_rate": RATE,
                    "center_hz": self.center,
                    "offset_hz": self.offset,
                }));
            }
            Err(e) => self.error = e,
        }
    }

    fn send(&mut self, v: Value) -> bool {
        match &mut self.proc_ {
            Some(p) => p.send(v.to_string()),
            None => false,
        }
    }

    /// Hand a full chunk of samples to the plugin (dropped when it is behind).
    fn flush_chunk(&mut self) {
        let t = self.sample_pos as f64 / RATE;
        let msg = match self.input {
            Input::Iq => {
                let mut f = Vec::with_capacity(CHUNK * 2);
                for c in self.pending.drain(..CHUNK) {
                    f.push(c.re);
                    f.push(c.im);
                }
                json!({ "type": "iq", "seq": self.seq, "t": t, "n": CHUNK, "data": wire::pack_f32(&f) })
            }
            Input::FmAudio => {
                let block: Vec<Complex32> = self.pending.drain(..CHUNK).collect();
                self.fm.process(&block, &mut self.audio);
                json!({ "type": "audio", "seq": self.seq, "t": t, "n": self.audio.len(),
                        "rate": RATE, "data": wire::pack_f32(&self.audio) })
            }
        };
        self.seq += 1;
        self.sample_pos += CHUNK as u64;
        let dropped_before = self.proc_.as_ref().map_or(0, |p| p.dropped);
        self.send(msg);
        if self.proc_.as_ref().map_or(0, |p| p.dropped) > dropped_before {
            log::debug!("plugin behind: a block was dropped");
        }
    }

    fn handle(&mut self, m: Map<String, Value>, out: &mut RxOutput, changed: &mut Vec<String>) {
        let s = |k: &str, max: usize| -> String {
            m.get(k)
                .and_then(Value::as_str)
                .map(|x| wire::clean(x, max))
                .unwrap_or_default()
        };
        match m.get("type").and_then(Value::as_str).unwrap_or("") {
            "hello" => {
                self.hello = true;
                self.plugin_name = s("name", 64);
                self.plugin_version = s("version", 32);
                let proto = m.get("protocol").and_then(Value::as_u64).unwrap_or(0);
                if proto != wire::PROTOCOL {
                    self.error = format!(
                        "the plugin speaks protocol {proto}, this host {}",
                        wire::PROTOCOL
                    );
                }
                self.settings = m
                    .get("settings")
                    .and_then(Value::as_array)
                    .map(|a| a.iter().take(MAX_SETTINGS).filter_map(setting_of).collect())
                    .unwrap_or_default();
            }
            "decode" => {
                let mut d = Decode::new(ID, s("summary", MAX_CELL));
                if let Some(f) = m.get("fields") {
                    let pairs: Vec<(String, String)> = match f {
                        Value::Object(o) => {
                            o.iter().map(|(k, v)| (k.clone(), value_text(v))).collect()
                        }
                        Value::Array(a) => a
                            .iter()
                            .filter_map(|p| {
                                let p = p.as_array()?;
                                Some((value_text(p.first()?), value_text(p.get(1)?)))
                            })
                            .collect(),
                        _ => Vec::new(),
                    };
                    for (k, v) in pairs.into_iter().take(MAX_FIELDS) {
                        d = d.field(wire::clean(&k, 64), wire::clean(&v, MAX_CELL));
                    }
                }
                if let (Some(lat), Some(lon)) = (
                    m.get("lat").and_then(Value::as_f64),
                    m.get("lon").and_then(Value::as_f64),
                ) {
                    d = d.at(lat, lon);
                }
                if let Some(p) = Some(&self.plugin_name).filter(|n| !n.is_empty()) {
                    d = d.field("plugin", p);
                }
                self.decodes += 1;
                out.decodes.push(d);
            }
            "table" => {
                let key = s("key", 64);
                if !self.tables.contains_key(&key) && self.tables.len() >= MAX_TABLES {
                    return;
                }
                let columns: Vec<String> = m
                    .get("columns")
                    .and_then(Value::as_array)
                    .map(|a| {
                        a.iter()
                            .take(MAX_COLUMNS)
                            .map(|c| wire::clean(&value_text(c), 64))
                            .collect()
                    })
                    .unwrap_or_default();
                let rows: Vec<Vec<String>> = m
                    .get("rows")
                    .and_then(Value::as_array)
                    .map(|a| {
                        a.iter()
                            .take(MAX_ROWS)
                            .map(|r| row_of(r, columns.len()))
                            .collect()
                    })
                    .unwrap_or_default();
                let title = s("title", 128);
                self.tables.insert(
                    key.clone(),
                    TableOut {
                        key: key.clone(),
                        title,
                        columns,
                        rows,
                    },
                );
                changed.push(key);
            }
            "row" => {
                let key = s("key", 64);
                if let Some(t) = self.tables.get_mut(&key)
                    && let Some(r) = m.get("row")
                {
                    t.rows.insert(0, row_of(r, t.columns.len()));
                    t.rows.truncate(MAX_ROWS);
                    changed.push(key);
                }
            }
            "clear" => {
                let key = s("key", 64);
                if let Some(t) = self.tables.get_mut(&key) {
                    t.rows.clear();
                    changed.push(key);
                }
            }
            "status" => {
                self.plugin_status = s("text", 200);
                if let Some(l) = m.get("locked").and_then(Value::as_bool) {
                    self.locked = l;
                }
                self.snr_db = m
                    .get("snr_db")
                    .and_then(Value::as_f64)
                    .filter(|x| x.is_finite())
                    .map(|x| x as f32);
            }
            "text" | "log" => {
                let channel = if m.get("type").and_then(Value::as_str) == Some("log") {
                    "log".to_owned()
                } else {
                    let c = s("channel", 64);
                    if c.is_empty() { "plugin".into() } else { c }
                };
                // keep new lines in running text, nothing else
                let text: String = m
                    .get(if channel == "log" { "line" } else { "text" })
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .chars()
                    .take(MAX_TEXT)
                    .map(|c| if c.is_control() && c != '\n' { ' ' } else { c })
                    .collect();
                let text = if channel == "log" {
                    format!("{text}\n")
                } else {
                    text
                };
                out.text.push(TextOut { channel, text });
            }
            "image" => {
                if let Some(img) = self.image_of(&m) {
                    out.images.push(img);
                }
            }
            "error" => self.error = s("message", 200),
            _ => self.bad_lines += 1,
        }
    }

    fn image_of(&mut self, m: &Map<String, Value>) -> Option<ImageOut> {
        let key = wire::clean(m.get("key")?.as_str()?, 64);
        let w = m.get("width")?.as_u64()?;
        let h = m.get("height")?.as_u64()?;
        if w == 0
            || h == 0
            || w > MAX_IMAGE_SIDE
            || h > MAX_IMAGE_SIDE
            || w * h * 4 > MAX_IMAGE_BYTES
        {
            return None;
        }
        let rgba = wire::b64_decode(m.get("rgba")?.as_str()?)?;
        if rgba.len() as u64 != w * h * 4 {
            return None;
        }
        if !self.image_keys.contains(&key) {
            if self.image_keys.len() >= MAX_IMAGES {
                return None;
            }
            self.image_keys.push(key.clone());
        }
        self.images += 1;
        Some(ImageOut {
            key,
            title: m
                .get("title")
                .and_then(Value::as_str)
                .map(|t| wire::clean(t, 128))
                .unwrap_or_default(),
            width: w as u32,
            height: h as u32,
            rgba,
            partial: m.get("partial").and_then(Value::as_bool).unwrap_or(false),
        })
    }

    /// The plugin's last stderr lines (its own diagnostics).
    pub fn plugin_log(&self) -> Vec<String> {
        self.proc_
            .as_ref()
            .map(PluginProcess::stderr_tail)
            .unwrap_or_default()
    }
}

mod receiver;
mod report;
mod tone;

use report::*;
pub use tone::{BURST_TONES, ToneBurstGen};
