// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The frame every mode of this crate shares (port of `core/src/x40/x40_rx.cpp`, `x40_int.h`, `x40_dsp.h`; copied from the x40a crate):
//! a [`Decoder`] reads complex baseband and reports rows (events or decoded messages), counts and a headline with facts;
//! [`X40Rx`] turns that into the generic receiver output (decodes for decoders; tables and text for measurement modes).

use rusty_air_sdr_core::{
    Complex32, Decode, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
    TextOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub type C32 = Complex32;

/// One row a decoder reports: an event of a measurement or a decoded message.
#[derive(Clone, Debug, Default)]
pub struct Row {
    pub time: f64,
    pub kind: String,
    pub id: String,
    pub text: String,
    pub level_db: f32,
    /// Extra structured fields for the decode.
    pub fields: Vec<(String, String)>,
}

/// What a decoder reports to its receiver (the C++ `Sink`).
#[derive(Default)]
pub struct Sink {
    /// Stream time in seconds at the start of the block being fed.
    pub now: f64,
    pub rows: Vec<Row>,
    pub ok: u64,
    pub bad: u64,
    pub snr: f32,
    pub cfo: f64,
    pub good_seen: bool,
    pub energy_seen: bool,
}

impl Sink {
    pub fn row(
        &mut self,
        kind: &str,
        id: impl Into<String>,
        text: impl Into<String>,
        level_db: f32,
    ) {
        self.row_with(kind, id, text, level_db, Vec::new());
    }
    /// A row with the frequency it is at (an offset from the centre, Hz).
    pub fn row_at(
        &mut self,
        kind: &str,
        id: impl Into<String>,
        text: impl Into<String>,
        level_db: f32,
        offset_hz: f64,
    ) {
        self.row_with(
            kind,
            id,
            text,
            level_db,
            vec![("offset_hz".to_owned(), format!("{offset_hz:.1}"))],
        );
    }
    pub fn row_with(
        &mut self,
        kind: &str,
        id: impl Into<String>,
        text: impl Into<String>,
        level_db: f32,
        fields: Vec<(String, String)>,
    ) {
        if self.rows.len() >= 1000 {
            return;
        }
        self.rows.push(Row {
            time: self.now,
            kind: kind.to_owned(),
            id: id.into(),
            text: text.into(),
            level_db: if level_db.is_finite() {
                level_db
            } else {
                -99.0
            },
            fields,
        });
    }
    pub fn good(&mut self, snr: f32, cfo: f64) {
        self.ok += 1;
        self.snr = snr;
        self.cfo = cfo;
        self.good_seen = true;
        self.energy_seen = true;
    }
    pub fn bad(&mut self) {
        self.bad += 1;
        self.energy_seen = true;
    }
    pub fn energy(&mut self) {
        self.energy_seen = true;
    }
}

/// The headline and facts of a decoder (the C++ `X40Telemetry` part a decoder fills).
#[derive(Clone, Debug, Default)]
pub struct Tel {
    pub headline: String,
    pub facts: Vec<(String, String)>,
    pub plots: Vec<Plot>,
}

impl Tel {
    pub fn fact(&mut self, k: &str, v: impl Into<String>) {
        self.facts.push((k.to_owned(), v.into()));
    }
}

/// A decoder of one mode.
pub trait Decoder: Send {
    /// Set the input rate; false when the decoder cannot work at it.
    fn configure(&mut self, fs: f64) -> bool;
    fn reset(&mut self);
    fn feed(&mut self, x: &[C32], out: &mut Sink);
    fn fill(&self, t: &mut Tel);
    fn params(&self) -> Vec<Param> {
        Vec::new()
    }
    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(rusty_air_sdr_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }
    fn set_center_hz(&mut self, _hz: f64) {}
    /// Audio made by the decoder since the last call (48 kHz).
    fn take_audio(&mut self) -> Option<rusty_air_sdr_core::AudioBlock> {
        None
    }
}

/// How a mode reports its rows.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    /// Each row is a decoded message: a `Decode`.
    Decoder,
    /// Each row is an event of a measurement: the event table and the text log.
    Measure,
}

const REPORT_SEC: f64 = 0.25;
const DECODING_SEC: f64 = 8.0;
const ENERGY_SEC: f64 = 2.0;
const MAX_EVENTS: usize = 200;
/// Samples per call of the decoder, so a huge block does not make a huge scratch buffer.
const CHUNK: usize = 1 << 16;

#[cfg(test)]
pub mod testutil {
    use super::*;
    use rusty_air_sdr_core::Generator;

    /// Run a receiver over samples in blocks of `block`; returns all outputs merged.
    pub fn run(rx: &mut dyn Receiver, x: &[C32], block: usize) -> RxOutput {
        let mut all = RxOutput::default();
        let mut out = RxOutput::default();
        for c in x.chunks(block.max(1)) {
            out.clear();
            rx.process(c, &mut out);
            all.decodes.append(&mut out.decodes);
            all.text.append(&mut out.text);
            all.tables.append(&mut out.tables);
            for img in out.images.drain(..) {
                all.images.retain(|i| i.key != img.key);
                all.images.push(img);
            }
        }
        all
    }

    /// Run a receiver over `n` samples of a generator, made in pieces of 65536 and fed in blocks of `block`.
    pub fn run_gen(
        rx: &mut dyn Receiver,
        g: &mut dyn Generator,
        n: usize,
        block: usize,
    ) -> RxOutput {
        let mut all = RxOutput::default();
        let mut buf = vec![C32::default(); 65536];
        let mut done = 0;
        while done < n {
            let m = (n - done).min(buf.len());
            g.generate(&mut buf[..m]);
            let o = run(rx, &buf[..m], block);
            all.decodes.extend(o.decodes);
            all.text.extend(o.text);
            all.tables.extend(o.tables);
            for img in o.images {
                all.images.retain(|i| i.key != img.key);
                all.images.push(img);
            }
            done += m;
        }
        // keep only the newest table per key (a long run makes thousands)
        let mut seen = std::collections::HashSet::new();
        let mut keep = Vec::new();
        for t in all.tables.into_iter().rev() {
            if seen.insert(t.key.clone()) {
                keep.push(t);
            }
        }
        keep.reverse();
        all.tables = keep;
        all
    }

    /// The last table with this key suffix.
    pub fn last_table<'a>(o: &'a RxOutput, suffix: &str) -> Option<&'a TableOut> {
        o.tables.iter().rev().find(|t| t.key.ends_with(suffix))
    }

    /// The value of a fact in the last facts table.
    pub fn fact(o: &RxOutput, k: &str) -> String {
        last_table(o, "-facts")
            .and_then(|t| t.rows.iter().find(|r| r[0] == k).map(|r| r[1].clone()))
            .unwrap_or_default()
    }

    /// The number at the start of a fact (or -999).
    pub fn fact_num(o: &RxOutput, k: &str) -> f64 {
        let s = fact(o, k);
        let t: String = s
            .trim_start()
            .chars()
            .take_while(|c| c.is_ascii_digit() || *c == '.' || *c == '-' || *c == '+')
            .collect();
        t.parse().unwrap_or(-999.0)
    }

    /// The event lines without their time stamps (the time is that of the block the event was found in).
    pub fn events(o: &RxOutput) -> Vec<String> {
        o.text
            .iter()
            .map(|t| {
                t.text
                    .split_once(" s  ")
                    .map(|x| x.1)
                    .unwrap_or(&t.text)
                    .to_owned()
            })
            .collect()
    }

    pub fn status_text(o: &RxOutput) -> String {
        fact(o, "status")
    }

    /// Add complex noise of sigma per quadrature.
    pub fn add_noise(x: &mut [C32], sigma: f64, seed: u64) {
        let mut r = Rng::new(seed);
        for v in x.iter_mut() {
            *v += r.cnoise(sigma);
        }
    }

    /// Random, NaN, empty and huge input must not panic.
    pub fn robustness(mut rx: Box<dyn Receiver>, fs: f64) {
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut r = Rng::new(7);
        let n = (fs * 0.3) as usize;
        let x: Vec<C32> = (0..n).map(|_| r.cnoise(1.0)).collect();
        rx.process(&x, &mut out);
        let nan = vec![C32::new(f32::NAN, f32::INFINITY); 5000];
        rx.process(&nan, &mut out);
        let big = vec![C32::new(1e30, -1e30); 5000];
        rx.process(&big, &mut out);
        rx.process(&x, &mut out);
        let _ = rx.status();
        rx.reset();
        rx.process(&x[..1000.min(x.len())], &mut out);
    }

    /// Samples from a generator.
    pub fn gen_samples(g: &mut dyn Generator, n: usize) -> Vec<C32> {
        let mut v = vec![C32::default(); n];
        g.generate(&mut v);
        v
    }
}

mod dsp;
mod generator;
mod plot;
mod rx;
pub use dsp::*;
pub use generator::*;
pub use plot::*;
pub use rx::*;
