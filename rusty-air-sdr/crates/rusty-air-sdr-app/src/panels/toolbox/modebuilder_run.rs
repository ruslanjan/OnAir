// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tests of the Mode Builder window (port of `testRecording`,
//! `testGenerated`, `framesTable` and the frame exports of
//! `app/panels/modebuilder_ui.cpp` and `core/src/modebuilder/frames.cpp`):
//! decode a generated signal or an IQ recording with a definition, show the
//! frames and write them as CSV or JSON.

use egui::{Color32, RichText, Ui};
use rusty_air_sdr_mode_modebuilder::def::FieldType;
use rusty_air_sdr_mode_modebuilder::frames::{Frame, hex_bytes};
use rusty_air_sdr_mode_modebuilder::signal::{GenOptions, Rng, generate, random_frame};
use rusty_air_sdr_mode_modebuilder::rx::SignalView;
use rusty_air_sdr_mode_modebuilder::{Definition, rx};
use rusty_air_sdr_core::{Complex32, Source};
use rusty_air_sdr_source::{FileOptions, IqFileSource, IqWriter};
use serde::{Deserialize, Serialize};
use std::path::Path;

/// The largest part of a recording that one test reads (samples).
const MAX_SAMPLES: u64 = 60_000_000;
/// The rows that the table shows (the newest frames).
const TABLE_ROWS: usize = 200;

/// The options of the generated test signal.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct GenSet {
    pub(super) frames: usize,
    pub(super) snr_db: f64,
    /// Frequency error, Hz.
    pub(super) cfo_hz: f64,
    /// Symbol clock error, ppm.
    pub(super) clock_ppm: f64,
}

impl Default for GenSet {
    fn default() -> Self {
        GenSet { frames: 8, snr_db: 20.0, cfo_hz: 0.0, clock_ppm: 0.0 }
    }
}

impl GenSet {
    fn options(&self, seed: u32) -> GenOptions {
        GenOptions { snr_db: self.snr_db, cfo_hz: self.cfo_hz, clock_ppm: self.clock_ppm, seed, ..GenOptions::default() }
    }
    fn count(&self) -> usize {
        self.frames.clamp(1, 500)
    }
}

/// The result of one test.
#[derive(Debug, Clone, Default)]
pub(super) struct TestResult {
    /// One line for the person.
    pub(super) text: String,
    /// Frames sent (0 for a recording).
    pub(super) sent: usize,
    /// Good frames that were sent.
    pub(super) matched: usize,
    /// Good frames that were not sent (must be 0 for a generated signal).
    pub(super) false_frames: usize,
    /// All frames found, oldest first.
    pub(super) frames: Vec<Frame>,
    /// The definition that decoded them (for the table and the exports).
    pub(super) def: Definition,
    /// The Signal view of the receiver at the end of the test.
    pub(super) signal: SignalView,
}

fn random_frames(d: &Definition, n: usize, seed: u32) -> Vec<Vec<u8>> {
    let mut rng = Rng::new(seed.wrapping_mul(7919) | 1);
    (0..n).map(|_| random_frame(d, &mut rng)).collect()
}

/// Send random frames through the generator and the receiver.
pub(super) fn run_generated(d: &Definition, g: &GenSet, seed: u32) -> TestResult {
    let sent = random_frames(d, g.count(), seed);
    let iq = generate(d, &sent, &g.options(seed));
    let mut core = rx::Core::new(d.clone(), d.sample_rate, 0.0);
    let mut frames = Vec::new();
    for c in iq.chunks(4096) {
        core.feed(c);
        frames.extend(core.take());
    }
    let signal = core.signal_view();
    core.flush();
    frames.extend(core.take());
    let good = frames.iter().filter(|f| f.good()).count();
    let matched = frames.iter().filter(|f| f.good() && sent.contains(&f.bytes)).count();
    TestResult {
        text: format!(
            "Test signal: {} frames sent, {matched} decoded correctly, {} listed (SNR {:.0} dB, offset {:.0} Hz, clock {:.0} ppm)",
            sent.len(),
            frames.len(),
            g.snr_db,
            g.cfo_hz,
            g.clock_ppm
        ),
        sent: sent.len(),
        matched,
        false_frames: good - matched,
        frames,
        def: d.clone(),
        signal,
    }
}

/// Write the generated test signal as complex float32 at the definition's rate.
pub(super) fn save_signal(d: &Definition, g: &GenSet, seed: u32, path: &Path) -> Result<String, String> {
    let iq = generate(d, &random_frames(d, g.count(), seed), &g.options(seed));
    let fail = |e: rusty_air_sdr_core::Error| format!("Cannot write {}: {e}", path.display());
    let mut w = IqWriter::create(path, rusty_air_sdr_source::IqFormat::Cf32 { big_endian: false }).map_err(fail)?;
    w.write(&iq).map_err(fail)?;
    w.finish().map_err(fail)?;
    Ok(format!("Wrote {} (complex float32, {:.0} Hz)", path.display(), d.sample_rate))
}

/// Decode an IQ recording (raw, WAV or SigMF). `rate` 0: the rate of the
/// file, or the definition's rate when the file does not give one.
/// `offset` is the signal frequency minus the centre of the recording.
pub(super) fn run_recording(d: &Definition, path: &Path, rate: f64, offset: f64) -> Result<TestResult, String> {
    let open = |r: Option<f64>| IqFileSource::open(path, &FileOptions { rate: r, ..FileOptions::default() });
    let mut src = if rate > 0.0 { open(Some(rate)) } else { open(None).or_else(|_| open(Some(d.sample_rate))) }.map_err(|e| e.to_string())?;
    let rate = src.sample_rate();
    let mut core = rx::Core::new(d.clone(), rate, offset);
    let mut buf = vec![Complex32::new(0.0, 0.0); 65536];
    let (mut frames, mut total) = (Vec::new(), 0u64);
    while total < MAX_SAMPLES {
        match src.read(&mut buf) {
            Ok(0) | Err(_) => break,
            Ok(n) => {
                total += n as u64;
                core.feed(&buf[..n]);
                frames.extend(core.take());
            }
        }
    }
    let signal = core.signal_view();
    core.flush();
    frames.extend(core.take());
    let st = core.stats();
    Ok(TestResult {
        text: format!(
            "{} frames from {:.1} s of recording ({} sync words, {} symbols)",
            frames.len(),
            total as f64 / rate,
            st.sync_hits,
            st.symbols
        ),
        frames,
        def: d.clone(),
        signal,
        ..TestResult::default()
    })
}

fn column(f: &rusty_air_sdr_mode_modebuilder::def::Field) -> String {
    if f.units.is_empty() { f.name.clone() } else { format!("{} ({})", f.name, f.units) }
}

fn crc_text(f: &Frame) -> &'static str {
    match (f.has_crc, f.crc_ok) {
        (false, _) => "",
        (true, true) => "ok",
        (true, false) => "bad",
    }
}

/// The frames as CSV: one line for each frame, one column for each field.
pub(super) fn frames_csv(d: &Definition, frames: &[Frame]) -> String {
    fn cell(s: &str) -> String {
        if s.contains([',', '"', '\n']) { format!("\"{}\"", s.replace('"', "\"\"")) } else { s.to_string() }
    }
    let mut o = String::from("time_s,crc,sync_errors,fec_corrected,snr_db");
    for f in &d.fields {
        o += &format!(",{}", cell(&column(f)));
    }
    o += ",display,hex\n";
    for fr in frames {
        o += &format!("{:.6},{},{},{},{:.1}", fr.time_sec, crc_text(fr), fr.sync_errors, fr.fec_corrected, fr.snr_db);
        for (i, f) in d.fields.iter().enumerate() {
            o.push(',');
            let Some(v) = fr.fields.get(i) else { continue };
            let plain = v.numeric && !matches!(f.ty, FieldType::Enum | FieldType::Bitflags | FieldType::Bool);
            o += &cell(&if plain { format!("{}", v.num) } else { v.text.clone() });
        }
        o += &format!(",{},{}\n", cell(&fr.display), hex_bytes(&fr.bytes));
    }
    o
}

/// The frames as JSON.
pub(super) fn frames_json(d: &Definition, frames: &[Frame]) -> String {
    let list: Vec<serde_json::Value> = frames
        .iter()
        .map(|fr| {
            let fields: serde_json::Map<String, serde_json::Value> = fr
                .fields
                .iter()
                .map(|v| {
                    let as_num = v.numeric && v.num.is_finite() && v.text.parse::<f64>().is_ok();
                    (v.name.clone(), if as_num { serde_json::json!(v.num) } else { serde_json::json!(v.text) })
                })
                .collect();
            serde_json::json!({
                "time_s": fr.time_sec,
                "crc": fr.has_crc.then_some(fr.crc_ok),
                "sync_errors": fr.sync_errors,
                "fec_corrected": fr.fec_corrected,
                "snr_db": (fr.snr_db * 10.0).round() / 10.0,
                "hex": hex_bytes(&fr.bytes),
                "fields": fields,
                "display": fr.display,
            })
        })
        .collect();
    let mut s = serde_json::to_string_pretty(&serde_json::json!({ "mode": d.id, "frames": list })).unwrap_or_default();
    s.push('\n');
    s
}

/// The frame table, newest first. Point at the time to see the bytes.
pub(super) fn table(ui: &mut Ui, r: &TestResult) {
    let d = &r.def;
    let nf = d.fields.len().min(48);
    if r.frames.len() > TABLE_ROWS {
        ui.weak(format!("The table shows the newest {TABLE_ROWS} of {} frames. The exports have all frames.", r.frames.len()));
    }
    egui::ScrollArea::both().id_salt("mb_frames").max_height(260.0).show(ui, |ui| {
        egui::Grid::new("mb_frames_grid").striped(true).show(ui, |ui| {
            for h in ["Time (s)", "Check", "SNR", "Sync err", "FEC fixed"] {
                ui.strong(h);
            }
            for f in d.fields.iter().take(nf) {
                ui.strong(column(f));
            }
            ui.strong("Display");
            ui.end_row();
            for f in r.frames.iter().rev().take(TABLE_ROWS) {
                ui.label(format!("{:.3}", f.time_sec)).on_hover_text(hex_bytes(&f.bytes));
                if !f.has_crc {
                    ui.weak("-");
                } else if f.good() {
                    ui.label(RichText::new("ok").color(Color32::from_rgb(90, 190, 90)));
                } else {
                    ui.label(RichText::new(if f.fec_failed { "FEC" } else { "bad" }).color(Color32::from_rgb(230, 80, 70)));
                }
                ui.label(format!("{:.0}", f.snr_db));
                ui.label(f.sync_errors.to_string());
                ui.label(f.fec_corrected.to_string());
                for i in 0..nf {
                    ui.label(f.fields.get(i).map_or("", |v| v.text.as_str()));
                }
                ui.label(&f.display);
                ui.end_row();
            }
        });
    });
}
