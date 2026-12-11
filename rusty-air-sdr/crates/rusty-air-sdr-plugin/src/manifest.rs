// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The plugin manifest `plugin.toml` (`docs/PLUGINS.md`, "The manifest"): the
//! text is read, each value is checked and limited. A manifest with an
//! error is refused as a whole, with a message that names the field.

use rusty_air_sdr_core::extend::{MODULATIONS, SignatureDef};
use rusty_air_sdr_core::{GROUPS, ParamKind};
use serde::Deserialize;

/// The interface version that this host has. A plugin gives it as `abi`.
pub const ABI: u32 = 1;
/// The largest manifest file, bytes.
pub const MAX_MANIFEST: u64 = 256 << 10;
const MAX_MODES: usize = 16;
const MAX_CODECS: usize = 16;
const MAX_SIGNATURES: usize = 256;
const MAX_PARAMS: usize = 32;
const DEFAULT_MEMORY_MB: u32 = 32;
const MAX_MEMORY_MB: u32 = 256;

/// The manifest after the checks.
#[derive(Debug, Clone, PartialEq)]
pub struct Manifest {
    pub id: String,
    pub name: String,
    pub version: String,
    pub author: String,
    pub license: String,
    pub description: String,
    /// The file name of the WebAssembly module in the plugin folder; empty
    /// when the plugin has signatures only.
    pub wasm: String,
    /// The most memory that one instance can use, MiB.
    pub memory_mb: u32,
    pub modes: Vec<ModeEntry>,
    pub codecs: Vec<CodecEntry>,
    pub signatures: Vec<SignatureDef>,
}

/// One mode of a plugin.
#[derive(Debug, Clone, PartialEq)]
pub struct ModeEntry {
    pub id: String,
    pub name: String,
    pub group: String,
    pub blurb: String,
    pub default_frequency: f64,
    pub sample_rate: f64,
    pub source_rate: f64,
    pub bandwidth: f64,
    pub band_center: f64,
    pub audio: bool,
    pub keys: String,
    pub params: Vec<ParamEntry>,
}

/// One setting of a mode, with its default value.
#[derive(Debug, Clone, PartialEq)]
pub struct ParamEntry {
    pub key: String,
    pub label: String,
    pub default: String,
    pub kind: ParamKind,
}

/// One speech codec of a plugin.
#[derive(Debug, Clone, PartialEq)]
pub struct CodecEntry {
    pub id: String,
    pub name: String,
    pub sample_rate: u32,
}

#[derive(Deserialize, Default)]
#[serde(default)]
struct RawManifest {
    abi: u32,
    id: String,
    name: String,
    version: String,
    author: String,
    license: String,
    description: String,
    wasm: String,
    memory_mb: Option<u32>,
    mode: Vec<RawMode>,
    codec: Vec<RawCodec>,
    signature: Vec<RawSignature>,
}

#[derive(Deserialize, Default)]
#[serde(default)]
struct RawMode {
    id: String,
    name: String,
    group: Option<String>,
    blurb: String,
    default_frequency: f64,
    sample_rate: f64,
    source_rate: Option<f64>,
    bandwidth: Option<f64>,
    band_center: f64,
    audio: bool,
    keys: String,
    param: Vec<RawParam>,
}

#[derive(Deserialize, Default)]
#[serde(default)]
struct RawParam {
    key: String,
    label: String,
    kind: String,
    default: String,
    min: Option<f64>,
    max: Option<f64>,
    options: Vec<String>,
}

#[derive(Deserialize, Default)]
#[serde(default)]
struct RawCodec {
    id: String,
    name: String,
    sample_rate: Option<u32>,
}

#[derive(Deserialize, Default)]
#[serde(default)]
struct RawSignature {
    name: String,
    mode: String,
    family: Option<String>,
    modulation: String,
    also: Vec<String>,
    rates: Vec<f64>,
    bandwidth: Vec<f64>,
    deviation: f64,
    duty: Option<String>,
    burst_ms: f64,
    period_ms: f64,
    bands: Vec<[f64; 2]>,
    note: String,
}

/// True for an id: lower-case letters, digits and `_`, 1 to `max` bytes.
pub fn is_id(s: &str, max: usize) -> bool {
    !s.is_empty()
        && s.len() <= max
        && s.bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
}

/// One line of text of at most `max` bytes, control characters as spaces.
fn line(s: &str, max: usize) -> String {
    let mut end = s.len().min(max);
    while !s.is_char_boundary(end) {
        end -= 1;
    }
    s[..end]
        .chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .collect::<String>()
        .trim()
        .to_owned()
}

fn finite(what: &str, v: f64, lo: f64, hi: f64) -> Result<f64, String> {
    if v.is_finite() && v >= lo && v <= hi {
        Ok(v)
    } else {
        Err(format!("{what} must be from {lo} to {hi}"))
    }
}

fn numbers(what: &str, v: &[f64], hi: f64) -> Result<Vec<f64>, String> {
    if v.len() > 16 {
        return Err(format!("{what}: at most 16 values"));
    }
    v.iter().map(|x| finite(what, *x, 0.0, hi)).collect()
}

/// Reads and checks the text of a `plugin.toml`.
pub fn parse(text: &str) -> Result<Manifest, String> {
    let raw: RawManifest = toml::from_str(text).map_err(|e| format!("plugin.toml: {e}"))?;
    if raw.abi != ABI {
        return Err(format!(
            "abi = {}: this program has plugin interface version {ABI}",
            raw.abi
        ));
    }
    if !is_id(&raw.id, 24) {
        return Err("id: use 1 to 24 lower-case letters, digits or _".into());
    }
    let wasm = raw.wasm.trim().to_owned();
    if wasm.contains(['/', '\\']) || wasm == ".." || wasm.len() > 128 {
        return Err("wasm: give a file name in the plugin folder, not a path".into());
    }
    if wasm.is_empty() && (!raw.mode.is_empty() || !raw.codec.is_empty()) {
        return Err("wasm: a plugin with a mode or a codec needs a WebAssembly file".into());
    }
    if raw.mode.len() > MAX_MODES || raw.codec.len() > MAX_CODECS {
        return Err(format!("at most {MAX_MODES} modes and {MAX_CODECS} codecs"));
    }
    if raw.signature.len() > MAX_SIGNATURES {
        return Err(format!("at most {MAX_SIGNATURES} signatures"));
    }
    let memory_mb = raw.memory_mb.unwrap_or(DEFAULT_MEMORY_MB);
    if !(1..=MAX_MEMORY_MB).contains(&memory_mb) {
        return Err(format!("memory_mb must be from 1 to {MAX_MEMORY_MB}"));
    }
    let mut m = Manifest {
        name: line(&raw.name, 64),
        version: line(&raw.version, 32),
        author: line(&raw.author, 128),
        license: line(&raw.license, 64),
        description: line(&raw.description, 512),
        id: raw.id,
        wasm,
        memory_mb,
        modes: Vec::new(),
        codecs: Vec::new(),
        signatures: Vec::new(),
    };
    if m.name.is_empty() {
        m.name = m.id.clone();
    }
    for (n, r) in raw.mode.iter().enumerate() {
        let e = mode(r).map_err(|e| format!("mode {} ({}): {e}", n + 1, r.id))?;
        if m.modes.iter().any(|x| x.id == e.id) {
            return Err(format!("mode id \"{}\" is used two times", e.id));
        }
        m.modes.push(e);
    }
    for (n, r) in raw.codec.iter().enumerate() {
        if !is_id(&r.id, 24) {
            return Err(format!(
                "codec {}: id: use lower-case letters, digits or _",
                n + 1
            ));
        }
        let rate = r.sample_rate.unwrap_or(8000);
        if !(4000..=96_000).contains(&rate) {
            return Err(format!(
                "codec {}: sample_rate must be from 4000 to 96000",
                r.id
            ));
        }
        if m.codecs.iter().any(|x| x.id == r.id) {
            return Err(format!("codec id \"{}\" is used two times", r.id));
        }
        m.codecs.push(CodecEntry {
            id: r.id.clone(),
            name: if r.name.trim().is_empty() {
                r.id.clone()
            } else {
                line(&r.name, 64)
            },
            sample_rate: rate,
        });
    }
    for (n, r) in raw.signature.iter().enumerate() {
        let s = signature(r).map_err(|e| format!("signature {} ({}): {e}", n + 1, r.name))?;
        m.signatures.push(s);
    }
    Ok(m)
}

fn mode(r: &RawMode) -> Result<ModeEntry, String> {
    if !is_id(&r.id, 32) {
        return Err("id: use 1 to 32 lower-case letters, digits or _".into());
    }
    let group = r.group.clone().unwrap_or_else(|| "Plugins".into());
    if !GROUPS.contains(&group.as_str()) {
        return Err(format!("group \"{group}\" is not a group of the mode list"));
    }
    let sample_rate = finite("sample_rate", r.sample_rate, 1000.0, 4_000_000.0)?;
    let source_rate = finite(
        "source_rate",
        r.source_rate.unwrap_or(sample_rate.max(1_024_000.0)),
        sample_rate,
        64_000_000.0,
    )?;
    if r.param.len() > MAX_PARAMS {
        return Err(format!("at most {MAX_PARAMS} settings"));
    }
    let mut params = Vec::new();
    for p in &r.param {
        let e = param(p).map_err(|e| format!("setting \"{}\": {e}", p.key))?;
        if params.iter().any(|x: &ParamEntry| x.key == e.key) {
            return Err(format!("setting \"{}\" is there two times", e.key));
        }
        params.push(e);
    }
    Ok(ModeEntry {
        id: r.id.clone(),
        name: if r.name.trim().is_empty() {
            r.id.clone()
        } else {
            line(&r.name, 48)
        },
        group,
        blurb: line(&r.blurb, 240),
        default_frequency: finite("default_frequency", r.default_frequency, 0.0, 1e12)?,
        sample_rate,
        source_rate,
        bandwidth: finite(
            "bandwidth",
            r.bandwidth.unwrap_or(sample_rate * 0.8),
            1.0,
            sample_rate,
        )?,
        band_center: finite("band_center", r.band_center, -sample_rate, sample_rate)?,
        audio: r.audio,
        keys: line(&r.keys, 240),
        params,
    })
}

fn param(p: &RawParam) -> Result<ParamEntry, String> {
    if !is_id(&p.key, 32) {
        return Err("key: use lower-case letters, digits or _".into());
    }
    let range = |lo: f64, hi: f64| -> Result<(f64, f64), String> {
        let (a, b) = (p.min.unwrap_or(lo), p.max.unwrap_or(hi));
        if a.is_finite() && b.is_finite() && a <= b {
            Ok((a, b))
        } else {
            Err("min must not be more than max".to_owned())
        }
    };
    let kind = match p.kind.as_str() {
        "bool" => ParamKind::Bool,
        "int" => {
            let (a, b) = range(-1e15, 1e15)?;
            ParamKind::Int {
                min: a as i64,
                max: b as i64,
            }
        }
        "float" => {
            let (a, b) = range(-1e300, 1e300)?;
            ParamKind::Float { min: a, max: b }
        }
        "choice" => {
            if p.options.is_empty() || p.options.len() > 64 {
                return Err("a choice needs 1 to 64 options".into());
            }
            ParamKind::Choice(p.options.iter().map(|o| line(o, 64)).collect())
        }
        "text" | "" => ParamKind::Text,
        k => {
            return Err(format!(
                "kind \"{k}\": use bool, int, float, choice or text"
            ));
        }
    };
    let default = line(&p.default, 256);
    check_value(&kind, &default).map_err(|e| format!("default: {e}"))?;
    Ok(ParamEntry {
        key: p.key.clone(),
        label: if p.label.trim().is_empty() {
            p.key.clone()
        } else {
            line(&p.label, 64)
        },
        default,
        kind,
    })
}

/// Checks a value of a setting against its kind (the host does this before the plugin sees the value).
pub fn check_value(kind: &ParamKind, value: &str) -> Result<(), String> {
    let ok = match kind {
        ParamKind::Bool => value == "true" || value == "false",
        ParamKind::Int { min, max } => value.parse::<i64>().is_ok_and(|v| v >= *min && v <= *max),
        ParamKind::Float { min, max } => value
            .parse::<f64>()
            .is_ok_and(|v| v.is_finite() && v >= *min && v <= *max),
        ParamKind::Choice(o) => o.iter().any(|x| x == value),
        ParamKind::Text => value.len() <= 256,
    };
    if ok {
        Ok(())
    } else {
        Err(format!("\"{value}\" is not a permitted value"))
    }
}

fn signature(r: &RawSignature) -> Result<SignatureDef, String> {
    let name = line(&r.name, 64);
    if name.is_empty() {
        return Err("name is empty".into());
    }
    let class = |s: &String| -> Result<String, String> {
        if MODULATIONS.contains(&s.as_str()) {
            Ok(s.clone())
        } else {
            Err(format!(
                "modulation \"{s}\": use one of {}",
                MODULATIONS.join(", ")
            ))
        }
    };
    if !r.mode.is_empty() && !is_id(&r.mode, 32) {
        return Err("mode: give the id of a mode".into());
    }
    if r.bands.len() > 16 {
        return Err("bands: at most 16 ranges".into());
    }
    let mut bands = Vec::new();
    for b in &r.bands {
        let lo = finite("bands", b[0], 0.0, 1e6)?;
        let hi = finite("bands", b[1], lo, 1e6)?;
        bands.push((lo, hi));
    }
    Ok(SignatureDef {
        name,
        mode: r.mode.clone(),
        family: line(r.family.as_deref().unwrap_or("Plugins"), 48),
        modulation: class(&r.modulation)?,
        also: r.also.iter().map(class).collect::<Result<_, _>>()?,
        rates: numbers("rates", &r.rates, 1e9)?,
        bandwidth: numbers("bandwidth", &r.bandwidth, 1e9)?,
        deviation: finite("deviation", r.deviation, 0.0, 1e9)?,
        duty: match r.duty.as_deref() {
            None | Some("any") => 0,
            Some("continuous") => 1,
            Some("bursty") => 2,
            Some(d) => return Err(format!("duty \"{d}\": use any, continuous or bursty")),
        },
        burst_ms: finite("burst_ms", r.burst_ms, 0.0, 1e7)?,
        period_ms: finite("period_ms", r.period_ms, 0.0, 1e7)?,
        bands,
        note: line(&r.note, 240),
    })
}
