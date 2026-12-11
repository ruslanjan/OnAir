// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! RustyAirSDR modes: Mode Builder, a decoder built from a description instead of code.
//!
//! A mode definition (JSON, the format of docs/MODE-BUILDER.md, which the C++ Signal Lab and Mode
//! Builder also read and write) gives the modulation, line code, sync word, frame length,
//! scrambler, FEC, interleaver, CRC, fields and a display template. [`rx::Core`] builds its
//! pipeline from it and turns IQ into frames; [`signal::generate`] makes a test signal from the same
//! definition. Port of core/src/modebuilder (def, bits, fec, frames, gen, rx, the examples).

pub mod def;
pub mod fec;
pub mod frames;
pub mod rx;
pub mod signal;
pub mod stage;

#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeDef, ModeId, ModeInfo, Param, Receiver, Result,
    RxOutput, RxStatus, TableOut,
};

pub use def::{Definition, ParseResult, parse_definition};
pub use frames::Frame;

pub const ID: ModeId = ModeId("mode_builder");
/// Complex input rate of the receiver and output rate of the generator. A definition's own
/// `sample_rate` is the rate of its recordings; the live receiver resamples nothing itself, the
/// engine gives it this rate and the pipeline decimates from it.
pub const RATE: f64 = 250_000.0;

/// The built-in example definitions (data/modes of the C++ tree), (file name, JSON).
pub const EXAMPLES: &[(&str, &str)] = &[
    (
        "ook-433-sensor",
        include_str!("../data/ook-433-sensor.json"),
    ),
    (
        "fsk4-telemetry",
        include_str!("../data/fsk4-telemetry.json"),
    ),
    ("pocsag-like", include_str!("../data/pocsag-like.json")),
    (
        "gmsk-conv-beacon",
        include_str!("../data/gmsk-conv-beacon.json"),
    ),
    (
        "bpsk-rs-telemetry",
        include_str!("../data/bpsk-rs-telemetry.json"),
    ),
    (
        "hdlc-fsk-packet",
        include_str!("../data/hdlc-fsk-packet.json"),
    ),
];

/// The example used when nothing else is chosen.
pub const DEFAULT_EXAMPLE: &str = "ook-433-sensor";

/// The Signal view in the status line: the clusters and the eye quality.
fn signal_text(v: &rx::SignalView) -> String {
    if !v.have {
        return String::new();
    }
    let mut t = format!(", {} of {} levels, {:.0} dB", v.clusters, v.levels, v.snr_db);
    if v.resolved && (v.unit == "Hz" || v.modulation == def::Mod::Psk) {
        t += &format!(", offset {:+.0} Hz", v.offset_hz);
    }
    t
}

/// The definition of a built-in example.
pub fn example(name: &str) -> Option<Definition> {
    let (_, text) = EXAMPLES.iter().find(|(n, _)| *n == name)?;
    let r = parse_definition(text);
    r.ok.then_some(r.def)
}

pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: ID,
        name: "Mode Builder",
        group: "Custom Modes",
        blurb: "Mode Builder: describe a digital protocol (modulation, sync word, frame, FEC, CRC, fields) and decode it without code",
        default_frequency: 433.92e6,
        sample_rate: RATE,
        source_rate: 1_024_000.0,
        bandwidth: 20_000.0,
        band_center: 0.0,
        audio: false,
        keys: "mode builder custom decoder no code json definition user protocol ook fsk psk",
    },
    receiver: || Box::new(ModeBuilderRx::new()),
    generator: Some(|| Box::new(ModeBuilderGen::new())),
}];

/// Rows kept in the frames table.
const TABLE_ROWS: usize = 200;

/// The Mode Builder receiver: a [`rx::Core`] for the chosen definition, with settings.
pub struct ModeBuilderRx {
    example: String,
    /// JSON typed by the user; empty: the example.
    text: String,
    offset_hz: f64,
    def: Option<Definition>,
    /// Errors of the definition (the receiver does not run while there are any).
    error: String,
    core: Option<rx::Core>,
    rows: std::collections::VecDeque<Vec<String>>,
    decodes: u64,
}

impl Default for ModeBuilderRx {
    fn default() -> Self {
        Self::new()
    }
}

impl ModeBuilderRx {
    pub fn new() -> Self {
        let mut r = ModeBuilderRx {
            example: DEFAULT_EXAMPLE.into(),
            text: String::new(),
            offset_hz: 0.0,
            def: None,
            error: String::new(),
            core: None,
            rows: Default::default(),
            decodes: 0,
        };
        r.rebuild();
        r
    }

    /// A receiver for one definition (tests, other front ends).
    pub fn with_definition(d: Definition) -> Self {
        let mut r = Self::new();
        r.def = Some(d);
        r.error.clear();
        r.restart();
        r
    }

    fn rebuild(&mut self) {
        let text = if self.text.trim().is_empty() {
            EXAMPLES
                .iter()
                .find(|(n, _)| *n == self.example)
                .map_or("", |e| e.1)
        } else {
            self.text.as_str()
        };
        let p = parse_definition(text);
        if p.ok {
            self.def = Some(p.def);
            self.error.clear();
        } else {
            self.def = None;
            self.error = p.error_text();
        }
        self.restart();
    }

    fn restart(&mut self) {
        self.rows.clear();
        self.core = self.def.as_ref().and_then(|d| {
            // the live rate must carry the definition
            let bw = d.bandwidth();
            if RATE < 4.0 * d.symbol_rate || RATE < bw * 1.1 || d.offset_hz.abs() + bw / 2.0 > RATE / 2.0 {
                self.error = format!(
                    "the definition does not fit in the receiver's {} kHz: symbol rate or bandwidth too high",
                    RATE / 1e3
                );
                return None;
            }
            Some(rx::Core::new(d.clone(), RATE, self.offset_hz))
        });
    }

    fn emit(&mut self, f: &Frame, out: &mut RxOutput) {
        let Some(d) = &self.def else { return };
        let summary = if f.display.is_empty() {
            frames::hex_bytes(&f.bytes)
        } else {
            f.display.clone()
        };
        let mut dec = Decode::new(ID, summary).field("definition", &d.id);
        for v in &f.fields {
            let t = if v.units.is_empty() {
                v.text.clone()
            } else {
                format!("{} {}", v.text, v.units)
            };
            dec = dec.field(&v.name, t);
        }
        let crc = if !f.has_crc {
            "-"
        } else if f.crc_ok {
            "ok"
        } else {
            "bad"
        };
        dec = dec
            .field("crc", crc)
            .field("sync_errors", f.sync_errors)
            .field("fec_corrected", f.fec_corrected)
            .field("snr_db", format!("{:.1}", f.snr_db))
            .field("hex", frames::hex_bytes(&f.bytes));
        if !f.payload.is_empty() {
            dec = dec.field("payload", &f.payload);
        }
        let lat = d
            .fields
            .iter()
            .zip(&f.fields)
            .find(|(fd, v)| fd.ty == def::FieldType::Lat && v.numeric);
        let lon = d
            .fields
            .iter()
            .zip(&f.fields)
            .find(|(fd, v)| fd.ty == def::FieldType::Lon && v.numeric);
        if let (Some((_, la)), Some((_, lo))) = (lat, lon) {
            // a position only on a frame that carries one (display rules may pick other types)
            if la.num != 0.0 || lo.num != 0.0 {
                dec = dec.at(la.num, lo.num);
            }
        }
        if f.good() {
            self.decodes += 1;
        }
        out.decodes.push(dec);
        let mut row = vec![
            format!("{:.3}", f.time_sec),
            crc.into(),
            f.sync_errors.to_string(),
            f.fec_corrected.to_string(),
            format!("{:.1}", f.snr_db),
        ];
        row.extend(f.fields.iter().map(|v| v.text.clone()));
        row.push(f.display.clone());
        self.rows.push_front(row);
        self.rows.truncate(TABLE_ROWS);
    }

    fn table(&self) -> TableOut {
        let mut columns: Vec<String> = ["time s", "crc", "sync err", "fec", "snr dB"]
            .iter()
            .map(|s| (*s).to_owned())
            .collect();
        if let Some(d) = &self.def {
            columns.extend(d.fields.iter().map(|f| {
                if f.units.is_empty() {
                    f.name.clone()
                } else {
                    format!("{} ({})", f.name, f.units)
                }
            }));
        }
        columns.push("display".into());
        TableOut {
            key: "frames".into(),
            title: self
                .def
                .as_ref()
                .map_or_else(|| "Frames".into(), |d| format!("Frames: {}", d.name)),
            columns,
            rows: self.rows.iter().cloned().collect(),
        }
    }
}

impl Receiver for ModeBuilderRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let Some(core) = &mut self.core else { return };
        core.feed(iq);
        let frames = core.take();
        if frames.is_empty() {
            return;
        }
        for f in &frames {
            self.emit(f, out);
        }
        out.tables.push(self.table());
    }

    fn status(&self) -> RxStatus {
        let Some(core) = &self.core else {
            return RxStatus {
                text: format!("definition: {}", self.error.lines().next().unwrap_or("")),
                ..RxStatus::default()
            };
        };
        let st = core.stats();
        let name = self.def.as_ref().map_or("", |d| d.name.as_str());
        RxStatus {
            locked: st.open,
            level_db: 0.0,
            snr_db: (st.frames > 0).then_some(st.snr_db as f32),
            text: format!(
                "{name}: {} frames, {} sync hits{}{}",
                st.frames,
                st.sync_hits,
                if st.open { ", signal" } else { "" },
                signal_text(&core.signal_view())
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.restart();
    }

    fn params(&self) -> Vec<Param> {
        let names: Vec<&str> = EXAMPLES.iter().map(|e| e.0).collect();
        vec![
            Param::choice("example", "Example definition", &self.example, &names),
            Param::text(
                "definition",
                "Definition (JSON; empty: the example)",
                &self.text,
            ),
            Param::float(
                "offset_hz",
                "Signal offset (Hz)",
                self.offset_hz,
                -RATE / 2.0,
                RATE / 2.0,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "example" => {
                if !EXAMPLES.iter().any(|e| e.0 == value) {
                    return Err(Error::Format(format!("no example \"{value}\"")));
                }
                self.example = value.into();
                self.rebuild();
                Ok(())
            }
            "definition" => {
                if value.len() > def::MAX_TEXT {
                    return Err(Error::Format("definition larger than 1 MiB".into()));
                }
                if !value.trim().is_empty() {
                    let p = parse_definition(value);
                    if !p.ok {
                        return Err(Error::Format(p.error_text()));
                    }
                }
                self.text = value.into();
                self.rebuild();
                Ok(())
            }
            "offset_hz" => {
                let v: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\": not a number")))?;
                if !v.is_finite() || v.abs() > RATE / 2.0 {
                    return Err(Error::Format(format!("\"{value}\": out of range")));
                }
                self.offset_hz = v;
                self.restart();
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}

/// The test signal: random frames of the default example, noise free, over and over.
pub struct ModeBuilderGen {
    def: Definition,
    rng: signal::Rng,
    buf: Vec<Complex32>,
    pos: usize,
}

impl Default for ModeBuilderGen {
    fn default() -> Self {
        Self::new()
    }
}

impl ModeBuilderGen {
    pub fn new() -> Self {
        Self::with_definition(example(DEFAULT_EXAMPLE).unwrap_or_default())
    }
    pub fn with_definition(def: Definition) -> Self {
        ModeBuilderGen {
            def,
            rng: signal::Rng::new(1),
            buf: Vec::new(),
            pos: 0,
        }
    }
    fn refill(&mut self) {
        let frames: Vec<Vec<u8>> = (0..4)
            .map(|_| signal::random_frame(&self.def, &mut self.rng))
            .collect();
        let o = signal::GenOptions {
            fs: RATE,
            snr_db: 200.0,
            ..signal::GenOptions::default()
        };
        self.buf = signal::generate(&self.def, &frames, &o);
        if self.buf.is_empty() {
            self.buf = vec![Complex32::default(); 4096];
        }
        self.pos = 0;
    }
}

impl Generator for ModeBuilderGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.pos >= self.buf.len() {
                self.refill();
            }
            let n = (out.len() - i).min(self.buf.len() - self.pos);
            out[i..i + n].copy_from_slice(&self.buf[self.pos..self.pos + n]);
            self.pos += n;
            i += n;
        }
    }
}
