// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! OnAir modes: Plugins. The C++ app loads native shared libraries through a C ABI
//! (core/src/plugin, sdk/include/onair_plugin.h), or runs them in a helper process. This port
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

use onair_core::{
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
        blurb: "Plugins: add decoders without rebuilding OnAir; a plugin is a program that gets the channel's IQ or audio and reports decodes and tables",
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
    fm: onair_dsp::demod::FmDemod,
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
            fm: onair_dsp::demod::FmDemod::new(RATE as f32, 5000.0),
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

fn value_text(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        Value::Null => String::new(),
        other => other.to_string(),
    }
}

fn row_of(r: &Value, cols: usize) -> Vec<String> {
    let mut row: Vec<String> = r
        .as_array()
        .map(|a| {
            a.iter()
                .take(MAX_COLUMNS)
                .map(|c| wire::clean(&value_text(c), MAX_CELL))
                .collect()
        })
        .unwrap_or_default();
    if cols > 0 {
        row.resize(cols, String::new());
    }
    row
}

/// A setting the plugin declared: `{"key", "label", "kind": bool|int|float|choice|text, "value",
/// "min", "max", "options"}`.
fn setting_of(v: &Value) -> Option<Param> {
    let o = v.as_object()?;
    let key = o.get("key")?.as_str()?;
    if key.is_empty()
        || key.len() > 64
        || !key.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
    {
        return None;
    }
    let label = wire::clean(o.get("label").and_then(Value::as_str).unwrap_or(key), 64);
    let value = o.get("value").map(value_text).unwrap_or_default();
    let num = |k: &str, d: f64| {
        o.get(k)
            .and_then(Value::as_f64)
            .filter(|x| x.is_finite())
            .unwrap_or(d)
    };
    let kind = match o.get("kind").and_then(Value::as_str).unwrap_or("text") {
        "bool" => ParamKind::Bool,
        "int" => ParamKind::Int {
            min: num("min", -1e15) as i64,
            max: num("max", 1e15) as i64,
        },
        "float" => ParamKind::Float {
            min: num("min", -1e300),
            max: num("max", 1e300),
        },
        "choice" => ParamKind::Choice(
            o.get("options")?
                .as_array()?
                .iter()
                .take(64)
                .filter_map(|x| x.as_str().map(|s| wire::clean(s, 64)))
                .collect(),
        ),
        _ => ParamKind::Text,
    };
    let value = if kind.check(&value).is_ok() {
        value
    } else {
        match &kind {
            ParamKind::Bool => "false".into(),
            ParamKind::Choice(c) => c.first()?.clone(),
            ParamKind::Int { min, .. } => min.to_string(),
            ParamKind::Float { min, .. } => min.to_string(),
            ParamKind::Text => String::new(),
        }
    };
    Some(Param::new(
        &format!("plugin.{key}"),
        &label,
        wire::clean(&value, MAX_CELL),
        kind,
    ))
}

impl Receiver for PluginRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.proc_.is_none() {
            return;
        }
        for &c in iq {
            let ok = c.re.is_finite() && c.im.is_finite();
            self.pending.push(if ok { c } else { Complex32::default() });
            if self.pending.len() >= CHUNK {
                self.flush_chunk();
            }
        }
        let mut changed = Vec::new();
        for _ in 0..MSGS_PER_CALL {
            let Some(up) = self.proc_.as_mut().and_then(PluginProcess::poll) else {
                break;
            };
            match up {
                Up::Msg(m) => self.handle(m, out, &mut changed),
                Up::Bad(_) => self.bad_lines += 1,
                Up::Closed(why) => {
                    self.error = why;
                    break;
                }
            }
        }
        if self.proc_.as_ref().is_some_and(PluginProcess::is_closed) {
            // gone: stop feeding it (its last messages were read above)
            self.proc_ = None;
        }
        changed.sort();
        changed.dedup();
        for k in changed {
            if let Some(t) = self.tables.get(&k) {
                out.tables.push(t.clone());
            }
        }
    }

    fn status(&self) -> RxStatus {
        let mut text = if self.command.is_empty() {
            "no plugin: set the plugin command".to_owned()
        } else if !self.error.is_empty() {
            format!("plugin: {}", self.error)
        } else if !self.hello {
            if self.started.is_some_and(|t| t.elapsed() > HELLO_TIMEOUT) {
                "plugin: no hello from the plugin (is it an OnAir plugin?)".to_owned()
            } else {
                "plugin: starting".to_owned()
            }
        } else {
            let mut t = format!("{} {}", self.plugin_name, self.plugin_version);
            if !self.plugin_status.is_empty() {
                t += ": ";
                t += &self.plugin_status;
            }
            t
        };
        if let Some(p) = &self.proc_
            && p.dropped > 0
        {
            text += &format!(" ({} blocks dropped: the plugin is slow)", p.dropped);
        }
        if self.bad_lines > 0 {
            text += &format!(" ({} bad lines)", self.bad_lines);
        }
        RxStatus {
            locked: self.locked,
            level_db: 0.0,
            snr_db: self.snr_db,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.pending.clear();
        self.send(json!({ "type": "reset" }));
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![
            Param::text(
                "command",
                "Plugin program and arguments (no shell)",
                &self.command,
            ),
            Param::choice(
                "input",
                "The plugin gets",
                if self.input == Input::Iq {
                    "iq"
                } else {
                    "fm audio"
                },
                &["iq", "fm audio"],
            ),
            Param::float(
                "fm_deviation",
                "FM deviation (Hz)",
                self.fm_deviation,
                100.0,
                20_000.0,
            ),
        ];
        v.extend(self.settings.iter().cloned());
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "command" => {
                if value.len() > 4096 {
                    return Err(Error::Format("command too long".into()));
                }
                self.command = value.trim().to_owned();
                self.start();
                if self.error.is_empty() {
                    Ok(())
                } else {
                    Err(Error::Format(self.error.clone()))
                }
            }
            "input" => {
                self.input = match value {
                    "iq" => Input::Iq,
                    "fm audio" => Input::FmAudio,
                    _ => return Err(Error::Format(format!("\"{value}\": iq or fm audio"))),
                };
                self.start();
                Ok(())
            }
            "fm_deviation" => {
                let k = ParamKind::Float {
                    min: 100.0,
                    max: 20_000.0,
                };
                k.check(value)?;
                self.fm_deviation = value.trim().parse().unwrap_or(5000.0);
                self.fm = onair_dsp::demod::FmDemod::new(RATE as f32, self.fm_deviation as f32);
                Ok(())
            }
            _ => {
                let Some(p) = self.settings.iter_mut().find(|p| p.key == key) else {
                    return Err(Error::Unsupported(format!("no setting \"{key}\"")));
                };
                p.kind.check(value)?;
                p.value = value.to_owned();
                let k = key.trim_start_matches("plugin.").to_owned();
                self.send(json!({ "type": "setting", "key": k, "value": value }));
                Ok(())
            }
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        self.center = center;
        self.offset = offset;
        self.send(json!({ "type": "tuning", "center_hz": center, "offset_hz": offset }));
    }
}

/// The test signal: tone bursts (60 ms on, 140 ms off) at -6, +3 and +9 kHz in turn, which the
/// example plugin finds.
pub struct ToneBurstGen {
    n: u64,
    phase: f64,
}

/// The burst tones of [`ToneBurstGen`], Hz.
pub const BURST_TONES: [f64; 3] = [-6000.0, 3000.0, 9000.0];

impl Default for ToneBurstGen {
    fn default() -> Self {
        Self::new()
    }
}

impl ToneBurstGen {
    pub fn new() -> Self {
        ToneBurstGen { n: 0, phase: 0.0 }
    }
}

impl Generator for ToneBurstGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let period = (0.2 * RATE) as u64;
        let on = (0.06 * RATE) as u64;
        for o in out {
            let k = self.n / period;
            let p = self.n % period;
            let f = BURST_TONES[(k % 3) as usize];
            self.phase = (self.phase + std::f64::consts::TAU * f / RATE) % std::f64::consts::TAU;
            *o = if p < on {
                Complex32::new(0.5 * self.phase.cos() as f32, 0.5 * self.phase.sin() as f32)
            } else {
                Complex32::default()
            };
            self.n += 1;
        }
    }
}
