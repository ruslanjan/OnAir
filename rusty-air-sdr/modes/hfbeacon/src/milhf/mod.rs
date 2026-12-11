// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF waveform ID: the upper-sideband audio of the channel goes through the military / government waveform
//! identifier (analyze.rs). IDENTIFICATION ONLY: nothing is decoded, no message content is read, no encryption is
//! touched; the candidates are estimates from measured physical-layer features. Port of core/src/milhf.

pub mod analyze;
pub mod signal;

#[cfg(test)]
mod tests;

use crate::common::clean;
use analyze::{AnalysisResult, analyze, psd_db};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut,
};
use signal::{MilGen, Wave};

pub const ID: ModeId = ModeId("hf_waveform_id");
/// The input: complex baseband with the dial at 0 Hz, the signal in the upper sideband.
pub const RATE: f64 = 12_000.0;
/// The Buzzer's channel (dial), a fixed public example.
pub const DEFAULT_HZ: f64 = 4.625e6;

pub const WF_ROWS: usize = 80;
pub const WF_COLS: usize = 153;
const KEEP: usize = 131_072;

/// The identifier as a stream processor: audio in, an analysis every 2 s of the latest 5.5 s.
pub struct MilhfEngine {
    fs: f64,
    aud: Vec<f32>,
    since_analysis: usize,
    since_row: usize,
    pub wf: Vec<u8>,
    pub rows: usize,
    pub res: AnalysisResult,
    pub analysed: bool,
    pub analyses: u64,
    pub level_db: f32,
}

impl MilhfEngine {
    pub fn new(fs: f64) -> MilhfEngine {
        MilhfEngine {
            fs,
            aud: Vec::new(),
            since_analysis: 0,
            since_row: 0,
            wf: Vec::new(),
            rows: 0,
            res: AnalysisResult::default(),
            analysed: false,
            analyses: 0,
            level_db: -200.0,
        }
    }
    pub fn audio_secs(&self) -> f64 {
        self.aud.len() as f64 / self.fs
    }

    fn row(&mut self) {
        const NEED: usize = 2048;
        if self.aud.len() < NEED {
            return;
        }
        let db = psd_db(&self.aud[self.aud.len() - NEED..], 512);
        if db.is_empty() {
            return;
        }
        if self.rows >= WF_ROWS {
            self.wf.drain(..WF_COLS);
            self.rows -= 1;
        }
        let bin = self.fs / 512.0;
        for c in 0..WF_COLS {
            let k = ((c as f64 * 3600.0 / (WF_COLS - 1) as f64 / bin).round() as usize)
                .min(db.len() - 1);
            self.wf
                .push(((db[k] as f64 + 120.0) * 1.5).clamp(0.0, 255.0) as u8);
        }
        self.rows += 1;
    }

    /// Feeds audio; true when a new analysis was made.
    pub fn push(&mut self, x: &[f32]) -> bool {
        let mut fresh = false;
        for &a in x {
            self.aud.push(if a.is_finite() { a } else { 0.0 });
            if self.aud.len() > KEEP {
                self.aud.drain(..self.aud.len() - 65_536);
            }
            self.since_row += 1;
            if self.since_row >= (0.2 * self.fs) as usize {
                self.since_row = 0;
                self.row();
            }
            self.since_analysis += 1;
            if self.since_analysis >= (2.0 * self.fs) as usize && self.aud.len() >= 16_384 {
                self.since_analysis = 0;
                let n = self.aud.len().min(65_536);
                self.res = analyze(&self.aud[self.aud.len() - n..], self.fs);
                self.analysed = true;
                self.analyses += 1;
                let m = self.aud.len().min(12_000);
                let e: f64 = self.aud[self.aud.len() - m..]
                    .iter()
                    .map(|&v| (v as f64).powi(2))
                    .sum();
                self.level_db = (10.0 * (e / m.max(1) as f64 + 1e-20).log10()) as f32;
                fresh = true;
            }
        }
        fresh
    }
}

/// The C++ front end at 12 kHz: a 63-tap Hamming windowed-sinc low pass at 5.16 kHz on the complex baseband, then
/// twice the real part as audio (the dial at 0 Hz; the upper sideband carries the signal).
pub struct Front {
    fir: Vec<f32>,
    hist: Vec<Complex32>,
    pos: usize,
}

impl Default for Front {
    fn default() -> Self {
        Self::new()
    }
}

impl Front {
    pub fn new() -> Front {
        let taps = 63;
        let fc = (5200.0f64).min(RATE * 0.43) / RATE;
        let mut fir: Vec<f64> = (0..taps)
            .map(|i| {
                let x = i as f64 - (taps - 1) as f64 / 2.0;
                let s = if x == 0.0 {
                    2.0 * fc
                } else {
                    (std::f64::consts::TAU * fc * x).sin() / (std::f64::consts::PI * x)
                };
                s * (0.54 - 0.46 * (std::f64::consts::TAU * i as f64 / (taps - 1) as f64).cos())
            })
            .collect();
        let sum: f64 = fir.iter().sum();
        fir.iter_mut().for_each(|v| *v /= sum);
        Front {
            fir: fir.into_iter().map(|v| v as f32).collect(),
            hist: vec![Complex32::default(); taps],
            pos: 0,
        }
    }
    pub fn reset(&mut self) {
        self.hist.iter_mut().for_each(|v| *v = Complex32::default());
        self.pos = 0;
    }
    pub fn process(&mut self, iq: &[Complex32], out: &mut Vec<f32>) {
        out.clear();
        let n = self.fir.len();
        for &x in iq {
            self.hist[self.pos] = clean(x);
            self.pos = (self.pos + 1) % n;
            // hist[pos] is now the oldest sample; the taps are symmetric
            let mut o = 0.0f32;
            for k in 0..n {
                o += self.hist[(self.pos + k) % n].re * self.fir[k];
            }
            out.push(2.0 * o);
        }
    }
}

pub struct MilhfReceiver {
    front: Front,
    eng: MilhfEngine,
    aud: Vec<f32>,
    last_top: String,
    decodes: u64,
}

impl Default for MilhfReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl MilhfReceiver {
    pub fn new() -> MilhfReceiver {
        MilhfReceiver {
            front: Front::new(),
            eng: MilhfEngine::new(RATE),
            aud: Vec::new(),
            last_top: String::new(),
            decodes: 0,
        }
    }
    pub fn result(&self) -> &AnalysisResult {
        &self.eng.res
    }
    pub fn engine(&self) -> &MilhfEngine {
        &self.eng
    }

    fn outputs(&mut self, out: &mut RxOutput) {
        let r = &self.eng.res;
        let f = &r.f;
        let top = r.cands.first().map(|c| c.name.clone()).unwrap_or_default();
        if top != self.last_top {
            if let Some(c) = r.cands.first() {
                let mut d = Decode::new(
                    ID,
                    format!("{} ({:.0} %, estimate)", c.name, 100.0 * c.conf),
                )
                .field("basis", &c.basis)
                .field("what it is", &c.note)
                .field("source", &c.url)
                .field("band Hz", format!("{:.0} - {:.0}", f.lo_hz, f.hi_hz))
                .field("SNR dB", format!("{:.1}", f.snr_db));
                for (i, o) in r.cands.iter().enumerate().skip(1) {
                    d = d.field(
                        format!("alternative {i}"),
                        format!("{} ({:.0} %)", o.name, 100.0 * o.conf),
                    );
                }
                out.decodes
                    .push(d.field("note", "identification only: nothing is decoded"));
                self.decodes += 1;
            }
            self.last_top = top;
        }
        out.tables.push(TableOut {
            key: "milhf-candidates".into(),
            title: "Candidate waveforms (estimates; identification only)".into(),
            columns: ["Waveform", "Confidence", "Basis", "What it is", "Source"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: r
                .cands
                .iter()
                .map(|c| {
                    vec![
                        c.name.clone(),
                        format!("{:.0} %", 100.0 * c.conf),
                        c.basis.clone(),
                        c.note.clone(),
                        c.url.clone(),
                    ]
                })
                .collect(),
        });
        let yes = |b: bool| if b { "yes" } else { "no" }.to_string();
        let rows = vec![
            vec![
                "Band".into(),
                format!(
                    "{:.0} - {:.0} Hz ({:.0} Hz wide)",
                    f.lo_hz, f.hi_hz, f.bw_hz
                ),
            ],
            vec!["SNR".into(), format!("{:.1} dB", f.snr_db)],
            vec![
                "Baud (envelope clock)".into(),
                if f.baud_hz > 0.0 {
                    format!("{:.1} Bd ({:.0} dB)", f.baud_hz, f.baud_db)
                } else {
                    "none".into()
                },
            ],
            vec![
                "Constellation order".into(),
                match f.order {
                    0 => "not tried".into(),
                    99 => "high / unclear".into(),
                    o => o.to_string(),
                },
            ],
            vec![
                "Repeat period".into(),
                if f.frame_lag_sym > 0 {
                    format!("{} symbols ({:.1} ms)", f.frame_lag_sym, f.frame_lag_ms)
                } else {
                    "none".into()
                },
            ],
            vec![
                "Tones".into(),
                format!(
                    "{} peaks, spacing {:.1} Hz (comb {:.2})",
                    f.n_tones, f.tone_spacing_hz, f.comb_score
                ),
            ],
            vec![
                "FSK shift".into(),
                if f.shift_hz > 0.0 {
                    format!("{:.0} Hz", f.shift_hz)
                } else {
                    "-".into()
                },
            ],
            vec![
                "605 Hz / 2915 Hz tones".into(),
                format!("{} / {}", yes(f.pilot605), yes(f.sync2915)),
            ],
            vec![
                "Carrier".into(),
                if f.carrier_db > 0.0 {
                    format!("{:.0} Hz ({:.0} dB)", f.carrier_hz, f.carrier_db)
                } else {
                    "none".into()
                },
            ],
            vec![
                "Envelope modulation".into(),
                if f.env_mod_db > 0.0 {
                    format!("{:.1} Hz ({:.0} dB)", f.env_mod_hz, f.env_mod_db)
                } else {
                    "none".into()
                },
            ],
            vec![
                "Bursts".into(),
                format!("{} (on {:.0} % of the time)", f.bursts, 100.0 * f.duty),
            ],
        ];
        out.tables.push(TableOut {
            key: "milhf-features".into(),
            title: "Measured features".into(),
            columns: vec!["Feature".into(), "Value".into()],
            rows,
        });
        if self.eng.rows > 0 {
            let (w, h) = (WF_COLS as u32, self.eng.rows as u32);
            let rgba = self
                .eng
                .wf
                .iter()
                .flat_map(|&v| {
                    let x = v as f32 / 255.0;
                    [
                        (255.0 * x.powf(0.8)) as u8,
                        (255.0 * x * x) as u8,
                        (255.0 * (0.3 + 0.7 * x) * (1.0 - x)) as u8,
                        255,
                    ]
                })
                .collect();
            out.images.push(ImageOut {
                key: "milhf-waterfall".into(),
                title: "Audio 0 - 3.6 kHz, 0.2 s rows (newest at the bottom)".into(),
                width: w,
                height: h,
                rgba,
                partial: false,
            });
        }
    }
}

impl Receiver for MilhfReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.front.process(iq, &mut self.aud);
        if self.eng.push(&self.aud) {
            self.outputs(out);
        }
    }
    fn status(&self) -> RxStatus {
        let e = &self.eng;
        let text = if e.aud.is_empty() {
            "HF ID: waiting for samples".to_string()
        } else if !e.analysed {
            "HF ID: collecting audio".to_string()
        } else if !e.res.f.signal {
            format!("HF ID: no signal ({:.0} dBFS)", e.level_db)
        } else if let Some(c) = e.res.cands.first() {
            format!("HF ID (estimate): {}, {:.0} %", c.name, 100.0 * c.conf)
        } else {
            "HF ID: signal, no estimate".to_string()
        };
        RxStatus {
            locked: e.res.f.signal,
            level_db: e.level_db,
            snr_db: e.res.f.signal.then_some(e.res.f.snr_db as f32),
            text,
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.front.reset();
        self.eng = MilhfEngine::new(RATE);
        self.last_top.clear();
    }
    fn params(&self) -> Vec<Param> {
        Vec::new()
    }
    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(Error::Unsupported(format!("no setting \"{key}\"")))
    }
}

/// The test signal: the identifier's synthetic waveforms in turn, 20 s each, at 15 dB in 3 kHz.
pub struct MilhfGen {
    g: MilGen,
    left: usize,
    idx: usize,
}

pub const CYCLE: [Wave; 6] = [
    Wave::STANAG4285,
    Wave::MIL110A,
    Wave::Link11,
    Wave::Mfsk12,
    Wave::Ale,
    Wave::Buzzer,
];

impl Default for MilhfGen {
    fn default() -> Self {
        Self::new()
    }
}

impl MilhfGen {
    pub fn new() -> MilhfGen {
        MilhfGen {
            g: MilGen::new(CYCLE[0], RATE, 15.0, 1),
            left: (20.0 * RATE) as usize,
            idx: 0,
        }
    }
}

impl Generator for MilhfGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.left == 0 {
                self.idx = (self.idx + 1) % CYCLE.len();
                self.g = MilGen::new(CYCLE[self.idx], RATE, 15.0, 1 + self.idx as u64);
                self.left = (20.0 * RATE) as usize;
            }
            let n = self.left.min(out.len() - i);
            self.g.fill(&mut out[i..i + n]);
            self.left -= n;
            i += n;
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(MilhfReceiver::new())
}
pub fn generator() -> Box<dyn Generator> {
    Box::new(MilhfGen::new())
}
