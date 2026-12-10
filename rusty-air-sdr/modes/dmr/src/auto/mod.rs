// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Digital voice (auto): finds which system is on the air (DMR, P25 phase 1, NXDN, dPMR, Yaesu System Fusion, D-STAR,
//! TETRA) from its frame syncs, reports it with how sure the finding is, and decodes the systems of this crate (DMR,
//! P25, TETRA) at the same time. The input (72 kHz) is taken in fixed chunks of 0.25 s so the output does not depend on
//! the caller's block size; every second the last two seconds are classified.

pub mod detect;

#[cfg(test)]
mod tests;

use crate::dmr::{DmrGen, DmrReceiver};
use crate::p25::{P25Gen, P25Receiver};
use crate::tetra::{TetraGen, TetraReceiver};
use detect::{Finding, Sys, Verdict, classify};
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_dsp::Resampler;

pub const ID: ModeId = ModeId("digital_voice_auto");
pub const RATE: f64 = 72_000.0;
const CHUNK: usize = 18_000;
const WINDOW: usize = 2 * 72_000;
const EVERY: usize = 4;
/// A decoder whose last decode is this many chunks old (4 s) no longer counts as decoding.
const DECODED_CHUNKS: usize = 16;

pub struct AutoReceiver {
    chunk: Vec<Complex32>,
    hist: Vec<Complex32>,
    chunks: usize,
    to48: Resampler,
    s48: Vec<Complex32>,
    dmr: DmrReceiver,
    p25: P25Receiver,
    tetra: TetraReceiver,
    sub: RxOutput,
    last: Option<Finding>,
    reported: Option<Sys>,
    quiet: usize,
    level_db: f32,
    decodes: u64,
    out: Vec<Decode>,
    /// The voice of the DMR and P25 receivers (codec plug-ins).
    audio: Option<rusty_air_sdr_core::AudioBlock>,
    tables: Vec<TableOut>,
    /// The chunk in which the DMR, P25 and TETRA decoder last gave a decode.
    decoded_at: [Option<usize>; 3],
}

impl Default for AutoReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl AutoReceiver {
    pub fn new() -> AutoReceiver {
        AutoReceiver {
            chunk: Vec::with_capacity(CHUNK),
            hist: Vec::with_capacity(WINDOW),
            chunks: 0,
            to48: Resampler::new(RATE, 48_000.0),
            s48: Vec::new(),
            dmr: DmrReceiver::new(),
            p25: P25Receiver::new(),
            tetra: TetraReceiver::new(),
            sub: RxOutput::default(),
            last: None,
            reported: None,
            quiet: 0,
            level_db: -120.0,
            decodes: 0,
            out: Vec::new(),
            audio: None,
            tables: Vec::new(),
            decoded_at: [None; 3],
        }
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &v in iq {
            let ok = v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e6 && v.im.abs() < 1e6;
            self.chunk
                .push(if ok { v } else { Complex32::new(0.0, 0.0) });
            if self.chunk.len() == CHUNK {
                self.run_chunk();
                self.chunk.clear();
            }
        }
        out.decodes.append(&mut self.out);
        out.tables.append(&mut self.tables);
        if let Some(a) = self.audio.take() {
            rusty_air_sdr_core::codec::append_audio(&mut out.audio, a);
        }
    }

    fn take(&mut self, sys: &'static str) {
        if !self.sub.decodes.is_empty() {
            let k = match sys {
                "DMR" => 0,
                "P25" => 1,
                _ => 2,
            };
            self.decoded_at[k] = Some(self.chunks);
        }
        for d in self.sub.decodes.drain(..) {
            let mut n = Decode::new(ID, format!("{sys}: {}", d.summary)).field("system", sys);
            n.fields.extend(d.fields);
            n.position = d.position;
            n.time = d.time;
            self.decodes += 1;
            self.out.push(n);
        }
        for mut t in self.sub.tables.drain(..) {
            // the quality table keeps its key: the app shows it in the Receiver tab
            if t.key != rusty_air_sdr_core::quality::QUALITY_KEY {
                t.key = format!("auto_{}", t.key);
            }
            self.tables.push(t);
        }
        if let Some(a) = self.sub.audio.take() {
            rusty_air_sdr_core::codec::append_audio(&mut self.audio, a);
        }
        self.sub.clear();
    }

    fn run_chunk(&mut self) {
        let p: f64 = self
            .chunk
            .iter()
            .map(|v| f64::from(v.norm_sqr()))
            .sum::<f64>()
            / CHUNK as f64;
        self.level_db = (10.0 * p.max(1e-20).log10()) as f32;
        let chunk = std::mem::take(&mut self.chunk);
        self.to48.process(&chunk, &mut self.s48);
        let s48 = std::mem::take(&mut self.s48);
        self.sub.clear();
        self.dmr.process(&s48, &mut self.sub);
        self.take("DMR");
        self.p25.process(&s48, &mut self.sub);
        self.take("P25");
        self.s48 = s48;
        self.tetra.process(&chunk, &mut self.sub);
        self.take("TETRA");
        if self.hist.len() + chunk.len() > WINDOW {
            let drop = self.hist.len() + chunk.len() - WINDOW;
            self.hist.drain(..drop);
        }
        self.hist.extend_from_slice(&chunk);
        self.chunk = chunk;
        self.chunks += 1;
        if self.chunks.is_multiple_of(EVERY) && self.hist.len() == WINDOW {
            let f = classify(&self.hist, RATE);
            self.on_finding(f);
        }
    }

    fn on_finding(&mut self, f: Finding) {
        let found = match (f.sys, f.verdict) {
            (Some(s), Verdict::Sure | Verdict::Likely) => Some(s),
            _ => None,
        };
        // decoded frames (with their checks) say more than the syncs: while a decoder here decodes, a system that
        // is not decoded here is not reported
        let found = match (found, self.decoding()) {
            (Some(s), Some((d, _))) if s != d && !s.decoded() => None,
            (x, _) => x,
        };
        match found {
            Some(s) => {
                self.quiet = 0;
                if self.reported != Some(s) {
                    self.reported = Some(s);
                    let sure = if f.verdict == Verdict::Sure {
                        "sure"
                    } else {
                        "likely"
                    };
                    let d = Decode::new(
                        ID,
                        format!(
                            "{} detected ({sure}, {:.0} %): {}",
                            s.name(),
                            f.confidence * 100.0,
                            f.why
                        ),
                    )
                    .field("system", s.name())
                    .field("verdict", sure)
                    .field("confidence", format!("{:.2}", f.confidence))
                    .field("symbol_rate", format!("{:.0}", f.baud))
                    .field("sync_hits", f.hits)
                    .field("inverted", f.inverted)
                    .field("deviation_hz", format!("{:.0}", f.dev_hz))
                    .field(
                        "decoded_here",
                        if s.decoded() {
                            "yes"
                        } else {
                            "no (detection only)"
                        },
                    );
                    self.decodes += 1;
                    self.out.push(d);
                }
            }
            None => {
                self.quiet += 1;
                if self.quiet >= 3 {
                    self.reported = None;
                }
            }
        }
        self.tables.push(TableOut {
            key: "voice_auto".into(),
            title: "Digital voice system".into(),
            columns: vec![
                "System".into(),
                "Verdict".into(),
                "Confidence".into(),
                "Why".into(),
            ],
            rows: vec![vec![
                f.sys.map_or("unknown".into(), |s| s.name().to_string()),
                format!("{:?}", f.verdict).to_lowercase(),
                format!("{:.0} %", f.confidence * 100.0),
                f.why.clone(),
            ]],
        });
        self.last = Some(f);
    }

    /// The last finding.
    pub fn finding(&self) -> Option<&Finding> {
        self.last.as_ref()
    }

    /// The decoder here that decodes frames now (the one of the reported system first) and its status: locked, and
    /// a decode in the last [`DECODED_CHUNKS`] chunks (a lock on a sync alone is not enough).
    fn decoding(&self) -> Option<(Sys, RxStatus)> {
        let all = [
            (Sys::Dmr, self.dmr.status()),
            (Sys::P25, self.p25.status()),
            (Sys::Tetra, self.tetra.status()),
        ];
        let recent = |k: usize| {
            self.decoded_at[k].is_some_and(|c| self.chunks.saturating_sub(c) < DECODED_CHUNKS)
        };
        let mut locked = all
            .into_iter()
            .enumerate()
            .filter(|(k, (_, st))| st.locked && recent(*k))
            .map(|(_, x)| x);
        let first = locked.next();
        match self.reported {
            Some(r) if first.as_ref().is_some_and(|(s, _)| *s != r) => {
                locked.find(|(s, _)| *s == r).or(first)
            }
            _ => first,
        }
    }

    /// Locked when the finding is sure or likely, or when a decoder here decodes frames (as the C++ receiver: the
    /// frames lock the status, the classifier only names the system). The SNR and the state are the decoder's.
    pub fn status(&self) -> RxStatus {
        let found = self
            .last
            .as_ref()
            .filter(|f| f.sys.is_some() && f.verdict != Verdict::Unsure);
        let decoding = self.decoding();
        let (locked, mut text) = match (found, &decoding) {
            (Some(f), _) => (
                true,
                format!("{}: {}", f.sys.map_or("", |s| s.name()), f.why),
            ),
            (None, Some((s, _))) => (true, format!("{}: frames decode", s.name())),
            (None, None) => match &self.last {
                Some(f) => (false, format!("searching: {}", f.why)),
                None => (false, "searching".into()),
            },
        };
        let sub = match (&decoding, self.reported) {
            (Some((_, st)), _) => Some(st.clone()),
            (None, Some(Sys::Dmr)) => Some(self.dmr.status()),
            (None, Some(Sys::P25)) => Some(self.p25.status()),
            (None, Some(Sys::Tetra)) => Some(self.tetra.status()),
            _ => None,
        };
        if let Some(s) = &sub {
            text.push_str(&format!(" | {}", s.text));
        }
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: sub.and_then(|s| s.snr_db),
            text,
            decodes: self.decodes,
        }
    }
}

impl Receiver for AutoReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        AutoReceiver::process(self, iq, out);
    }
    fn status(&self) -> RxStatus {
        AutoReceiver::status(self)
    }
    fn reset(&mut self) {
        *self = AutoReceiver::new();
    }
}

/// Test signal: the DMR, P25 and TETRA test signals in turn, `segment_s` seconds each, at 72 kHz.
pub struct AutoGen {
    segment: usize,
    pos: usize,
    dmr: DmrGen,
    p25: P25Gen,
    tetra: TetraGen,
    up: Resampler,
    tmp: Vec<Complex32>,
    buf: Vec<Complex32>,
    at: usize,
}

impl AutoGen {
    pub fn new(segment_s: f64) -> AutoGen {
        AutoGen {
            segment: (segment_s.max(0.5) * RATE) as usize,
            pos: 0,
            dmr: DmrGen::new(crate::dmr::GenOptions::default()),
            p25: P25Gen::new(crate::p25::GenOptions::default()),
            tetra: TetraGen::new(crate::tetra::GenOptions::default()),
            up: Resampler::new(48_000.0, RATE),
            tmp: vec![Complex32::new(0.0, 0.0); 4800],
            buf: Vec::new(),
            at: 0,
        }
    }

    fn refill(&mut self, which: usize) {
        self.buf.clear();
        self.at = 0;
        if which == 2 {
            self.buf.resize(7200, Complex32::new(0.0, 0.0));
            self.tetra.generate(&mut self.buf);
            return;
        }
        if which == 0 {
            self.dmr.generate(&mut self.tmp);
        } else {
            self.p25.generate(&mut self.tmp);
        }
        self.up.process(&self.tmp, &mut self.buf);
    }
}

impl Generator for AutoGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let which = (self.pos / self.segment) % 3;
            if self.pos.is_multiple_of(self.segment) {
                self.buf.clear();
                self.up.reset();
            }
            while self.at >= self.buf.len() {
                self.refill(which);
            }
            *o = self.buf[self.at];
            self.at += 1;
            self.pos = (self.pos + 1) % (3 * self.segment);
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(AutoReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(AutoGen::new(8.0))
}
