// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The aviation, rail and road receivers (C++ `core/src/avroad`): one receiver shell that hands the channel to the
//! decoder of the mode and keeps the list of what was decoded (newest first), the headline and the facts.

use crate::util::clean;
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Param, Receiver, RxOutput, RxStatus, TableOut};
use std::collections::VecDeque;

pub mod detect;
pub mod dsrc;
pub mod eot;
pub mod ermes;
pub mod fanet;
pub mod gbas;
pub mod its;
pub mod ofdm80211;
pub mod ogn;
pub mod ogn_ldpc;
pub mod radar;

#[cfg(test)]
mod tests;

const MAX_ROWS: usize = 500;
const SHOW_ROWS: usize = 200;
const REPORT_SEC: f64 = 0.25;
const DECODING_SEC: f64 = 8.0;
const ENERGY_SEC: f64 = 2.0;

/// Motion and station type as far as a message carries them (802.11p BSM / CAM); `None` when it does not.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Motion {
    pub speed_ms: Option<f32>,
    pub heading_deg: Option<f32>,
    pub station_type: Option<i32>,
}

/// One decoded item of the list.
#[derive(Clone, Debug)]
pub struct Row {
    pub time_sec: f64,
    pub kind: String,
    pub id: String,
    pub text: String,
    pub level_db: f32,
    pub pos: Option<(f64, f64)>,
    pub motion: Motion,
}

/// What a decoder reports to the receiver.
pub struct Sink {
    mode: ModeId,
    fs: f64,
    /// Input samples before the current block.
    pub base: u64,
    decodes: Vec<Decode>,
    pub rows: VecDeque<Row>,
    pub ok: u64,
    pub bad: u64,
    snr: f32,
    cfo: f64,
    last_good: f64,
    last_energy: f64,
}

impl Sink {
    fn new(mode: ModeId, fs: f64) -> Sink {
        Sink {
            mode,
            fs,
            base: 0,
            decodes: Vec::new(),
            rows: VecDeque::new(),
            ok: 0,
            bad: 0,
            snr: 0.0,
            cfo: 0.0,
            last_good: -1e9,
            last_energy: -1e9,
        }
    }
    /// Signal seconds at the start of the current block.
    pub fn now(&self) -> f64 {
        self.base as f64 / self.fs
    }
    pub fn row(
        &mut self,
        kind: &str,
        id: &str,
        text: &str,
        level_db: f32,
        pos: Option<(f64, f64)>,
    ) {
        self.row_motion(kind, id, text, level_db, pos, Motion::default());
    }
    pub fn row_motion(
        &mut self,
        kind: &str,
        id: &str,
        text: &str,
        level_db: f32,
        pos: Option<(f64, f64)>,
        mo: Motion,
    ) {
        let mut d = Decode::new(self.mode, format!("{kind} {id}: {text}"))
            .field("kind", kind)
            .field("id", id)
            .field("text", text);
        if level_db != 0.0 {
            d = d.field("level_db", format!("{level_db:.1}"));
        }
        if let Some(s) = mo.speed_ms {
            d = d.field("speed_ms", format!("{s:.2}"));
        }
        if let Some(h) = mo.heading_deg {
            d = d.field("heading_deg", format!("{h:.1}"));
        }
        if let Some(t) = mo.station_type {
            d = d.field("station_type", its::station_type_name(t));
        }
        if let Some((la, lo)) = pos {
            d = d.at(la, lo);
        }
        let pos = d.position;
        self.decodes.push(d);
        self.rows.push_front(Row {
            time_sec: self.now(),
            kind: kind.to_owned(),
            id: id.to_owned(),
            text: text.to_owned(),
            level_db,
            pos,
            motion: mo,
        });
        if self.rows.len() > MAX_ROWS {
            self.rows.pop_back();
        }
    }
    pub fn good(&mut self, snr_db: f32, cfo_hz: f64) {
        self.ok += 1;
        self.snr = if snr_db.is_finite() { snr_db } else { 0.0 };
        self.cfo = if cfo_hz.is_finite() { cfo_hz } else { 0.0 };
        self.last_good = self.now();
        self.last_energy = self.last_good;
    }
    pub fn bad(&mut self) {
        self.bad += 1;
        self.last_energy = self.now();
    }
    pub fn energy(&mut self) {
        self.last_energy = self.now();
    }
    fn state(&self) -> u8 {
        let t = self.now();
        if t - self.last_good < DECODING_SEC {
            2
        } else if t - self.last_energy < ENERGY_SEC {
            1
        } else {
            0
        }
    }
}

/// The headline and the facts a decoder shows.
#[derive(Default, Debug, Clone)]
pub struct Facts {
    pub headline: String,
    pub facts: Vec<(String, String)>,
}

impl Facts {
    pub fn fact(&mut self, k: &str, v: impl Into<String>) {
        self.facts.push((k.to_owned(), v.into()));
    }
    /// The value of a fact (tests).
    pub fn get(&self, k: &str) -> String {
        self.facts
            .iter()
            .find(|f| f.0 == k)
            .map(|f| f.1.clone())
            .unwrap_or_default()
    }
}

/// One mode's decoder.
pub trait Dec: Send {
    /// Samples at the mode's rate, the channel at 0 Hz.
    fn feed(&mut self, x: &[Complex32], s: &mut Sink);
    fn reset(&mut self);
    fn fill(&self, f: &mut Facts);
    /// The channel's radio frequency (centre + offset).
    fn set_freq(&mut self, _hz: f64) {}
    /// Extra tables (weather radar sweeps, trackers).
    fn tables(&self, _out: &mut Vec<TableOut>) {}
    fn params(&self) -> Vec<Param> {
        Vec::new()
    }
    fn set_param(&mut self, key: &str, _value: &str) -> rusty_air_sdr_core::Result<()> {
        Err(rusty_air_sdr_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }
}

/// The receiver shell.
pub struct AvRx {
    id: ModeId,
    title: &'static str,
    dec: Box<dyn Dec>,
    sink: Sink,
    buf: Vec<Complex32>,
    level: f32,
    next_report: f64,
    decodes: u64,
}

impl AvRx {
    pub fn new(id: ModeId, title: &'static str, fs: f64, dec: Box<dyn Dec>) -> AvRx {
        AvRx {
            id,
            title,
            dec,
            sink: Sink::new(id, fs),
            buf: Vec::new(),
            level: -120.0,
            next_report: 0.0,
            decodes: 0,
        }
    }
    /// The headline and facts now.
    pub fn facts(&self) -> Facts {
        let mut f = Facts::default();
        self.dec.fill(&mut f);
        f
    }
    pub fn rows(&self) -> &VecDeque<Row> {
        &self.sink.rows
    }
    pub fn good(&self) -> u64 {
        self.sink.ok
    }
    pub fn bad(&self) -> u64 {
        self.sink.bad
    }
    fn report(&self, out: &mut RxOutput) {
        let rows = self
            .sink
            .rows
            .iter()
            .take(SHOW_ROWS)
            .map(|r| {
                let mut v = vec![
                    format!("{:.1}", r.time_sec),
                    r.kind.clone(),
                    r.id.clone(),
                    r.text.clone(),
                ];
                v.push(
                    r.pos
                        .map(|(a, b)| format!("{a:.5} {b:.5}"))
                        .unwrap_or_default(),
                );
                v.push(if r.level_db != 0.0 {
                    format!("{:.1}", r.level_db)
                } else {
                    String::new()
                });
                v
            })
            .collect();
        out.tables.push(TableOut {
            key: "rows".into(),
            title: self.title.into(),
            columns: ["time s", "kind", "id", "content", "position", "level dB"]
                .iter()
                .map(|s| (*s).to_owned())
                .collect(),
            rows,
        });
        let f = self.facts();
        let mut rows = vec![vec!["headline".to_owned(), f.headline.clone()]];
        rows.extend(f.facts.iter().map(|(k, v)| vec![k.clone(), v.clone()]));
        rows.push(vec![
            "frames".into(),
            format!("{} good, {} bad", self.sink.ok, self.sink.bad),
        ]);
        out.tables.push(TableOut {
            key: "facts".into(),
            title: "Facts".into(),
            columns: vec!["what".into(), "value".into()],
            rows,
        });
        self.dec.tables(&mut out.tables);
    }
}

impl Receiver for AvRx {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.buf.clear();
        self.buf.extend(iq.iter().map(|&v| clean(v)));
        let mut e = 0.0f64;
        let mut k = 0usize;
        for v in self.buf.iter().step_by(16) {
            e += v.norm_sqr() as f64;
            k += 1;
        }
        self.level = crate::util::db(e / k.max(1) as f64);
        self.dec.feed(&self.buf, &mut self.sink);
        self.sink.base += iq.len() as u64;
        self.decodes += self.sink.decodes.len() as u64;
        out.decodes.append(&mut self.sink.decodes);
        if self.sink.now() >= self.next_report {
            self.next_report = self.sink.now() + REPORT_SEC;
            self.report(out);
        }
    }
    fn status(&self) -> RxStatus {
        let st = self.sink.state();
        RxStatus {
            locked: st == 2,
            level_db: self.level,
            snr_db: if st == 2 { Some(self.sink.snr) } else { None },
            text: self.facts().headline,
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.dec.reset();
    }
    fn params(&self) -> Vec<Param> {
        self.dec.params()
    }
    fn set_param(&mut self, key: &str, value: &str) -> rusty_air_sdr_core::Result<()> {
        self.dec.set_param(key, value)
    }
    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        if f.is_finite() {
            self.dec.set_freq(f);
        }
    }
}
