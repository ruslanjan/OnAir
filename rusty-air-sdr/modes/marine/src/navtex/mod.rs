// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! NAVTEX (ITU-R M.540): SITOR-B FEC broadcasts on 518 kHz, 490 kHz and 4209.5 kHz. The messages (ZCZC B1B2B3B4 ..
//! NNNN) with the station, the subject and the message number of the header, repeats of one message merged, the
//! positions and sea areas the text names, and the list of the messages heard. Port of the NAVTEX part of
//! core/src/marine (marine_rx.cpp, marine_navtex.cpp, marine_navtex_geo.cpp, marine_gen.cpp). The SITOR-B decoder
//! itself (CCIR 476, time diversity, the bit phase) and the FSK front end are those of the cw crate's SITOR mode,
//! used by path dependency.
//!
//! Input: 48 kHz complex centred on the assigned frequency; the FSK pair is searched in +-5 kHz.

pub mod geo;

#[cfg(test)]
mod tests;

use crate::util::{Rng, db, push_text, sigma_for};
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_dsp::FirDecimator;
use rusty_air_sdr_mode_cw::sitor::fsk::FskFront;
use rusty_air_sdr_mode_cw::sitor::navtex::{FecDecoder, NavtexMessage, subject_name};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("navtex");
pub const RATE: f64 = 48_000.0;
const FSK_RATE: f64 = 12_000.0;

/// The demo messages of the C++ test signal: a navigational warning, a gale warning and a forecast.
pub const DEMO: [&str; 3] = [
    "ZCZC AA01\r\n260630 UTC OCT 26\r\nNAVAREA I WARNING 331\r\nBRITISH ISLES. ENGLISH CHANNEL.\r\nOFF DOVER TRAFFIC SEPARATION SCHEME\r\n\
DERELICT FISHING VESSEL ADRIFT IN 50-52.3N 001-24.8E.\r\nMARINERS ARE REQUESTED TO KEEP A SHARP LOOKOUT.\r\nCANCEL THIS MESSAGE 270600 UTC OCT 26\r\nNNNN\r\n",
    "ZCZC AB02\r\n260700 UTC OCT 26\r\nGALE WARNING 118\r\nSHIPPING FORECAST AREAS DOVER WIGHT PORTLAND\r\nSOUTHWEST GALE FORCE 8 EXPECTED, SEVERE GALE FORCE 9\r\n\
LATER TODAY. WIND BACKING SOUTHEAST 7 TO 9 WITH\r\nRAIN AND POOR VISIBILITY.\r\nNNNN\r\n",
    "ZCZC AE03\r\n260900 UTC OCT 26\r\nINSHORE WATERS FORECAST FOR 24 HOURS\r\nDOVER STRAIT: SOUTHWEST 6 TO GALE 8, OCCASIONALLY SEVERE\r\n\
GALE 9. RAIN. MODERATE OR POOR. SEA STATE ROUGH OR VERY ROUGH.\r\nOUTLOOK: WEST 5 TO 7, VISIBILITY GOOD.\r\nNNNN\r\n",
];

/// A message as listed: the decoder's message and how often it was heard.
#[derive(Debug, Clone)]
struct Kept {
    msg: NavtexMessage,
    repeats: u32,
}

/// The message number of the header (B3 B4), when both digits were read.
pub fn number(header: &str) -> Option<u32> {
    let b: Vec<char> = header.chars().collect();
    if b.len() < 4 || !b[2].is_ascii_digit() || !b[3].is_ascii_digit() {
        return None;
    }
    Some(b[2].to_digit(10)? * 10 + b[3].to_digit(10)?)
}

/// The decode of one message: header fields, the text, the positions and sea areas it names (the first position is
/// the decode's position).
pub fn message_decode(m: &NavtexMessage) -> Decode {
    let first = m
        .text
        .lines()
        .find(|l| !l.trim().is_empty())
        .unwrap_or("")
        .trim();
    let chars = m.text.chars().filter(|c| !c.is_whitespace()).count();
    let mut d = Decode::new(
        ID,
        format!(
            "NAVTEX {}{}: {} - {}",
            m.header,
            if m.complete { "" } else { " (cut short)" },
            subject_name(m.subject()),
            first
        ),
    )
    .field("header", &m.header)
    .field("station", m.station())
    .field("subject", subject_name(m.subject()))
    .field(
        "number",
        number(&m.header)
            .map(|n| format!("{n:02}"))
            .unwrap_or_else(|| "?".into()),
    )
    .field("complete", m.complete)
    .field("chars", chars)
    .field("errors", m.errors)
    .field("text", &m.text);
    if number(&m.header) == Some(0) {
        d = d.field("priority", "vital (number 00: always printed)");
    }
    let pos = geo::positions(&m.text);
    if !pos.is_empty() {
        let s: Vec<String> = pos
            .iter()
            .map(|p| format!("{:.4} {:.4}", p.lat, p.lon))
            .collect();
        d = d.field("positions", s.join("; "));
    }
    let areas = geo::areas(&m.text);
    if !areas.is_empty() {
        let s: Vec<&str> = areas.iter().map(|a| a.name).collect();
        d = d.field("areas", s.join(", "));
    }
    if let Some(p) = pos.first() {
        d = d.at(p.lat, p.lon);
    }
    d
}

pub struct NavtexReceiver {
    dec4: FirDecimator<Complex32>,
    base: Vec<Complex32>,
    bits: Vec<f32>,
    front: FskFront,
    fec: [FecDecoder; 2],
    kept: Vec<Kept>,
    level: f32,
    count: u64,
    ok: u64,
    bad: u64,
}

impl Default for NavtexReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl NavtexReceiver {
    pub fn new() -> NavtexReceiver {
        NavtexReceiver {
            dec4: FirDecimator::new(4, 0.8),
            base: Vec::new(),
            bits: Vec::new(),
            front: FskFront::new(FSK_RATE, 170.0, 100.0),
            fec: [FecDecoder::new(false), FecDecoder::new(true)],
            kept: Vec::new(),
            level: -200.0,
            count: 0,
            ok: 0,
            bad: 0,
        }
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "navtex".into(),
            title: "NAVTEX messages".into(),
            columns: [
                "Header",
                "Station",
                "Subject",
                "Heard",
                "Errors",
                "First line",
            ]
            .iter()
            .map(|s| (*s).to_owned())
            .collect(),
            rows: self
                .kept
                .iter()
                .rev()
                .map(|k| {
                    vec![
                        format!(
                            "{}{}",
                            k.msg.header,
                            if k.msg.complete { "" } else { " (cut)" }
                        ),
                        k.msg.station().to_string(),
                        subject_name(k.msg.subject()).to_owned(),
                        k.repeats.to_string(),
                        k.msg.errors.to_string(),
                        k.msg
                            .text
                            .lines()
                            .find(|l| !l.trim().is_empty())
                            .unwrap_or("")
                            .trim()
                            .to_owned(),
                    ]
                })
                .collect(),
        }
    }

    fn take(&mut self, m: NavtexMessage, out: &mut RxOutput) {
        // the same message again (NAVTEX repeats every message on its schedule): counted, not shown again
        if let Some(k) = self.kept.iter_mut().find(|k| {
            k.msg.header == m.header && k.msg.text == m.text && k.msg.complete == m.complete
        }) {
            k.repeats += 1;
            out.tables.push(self.table());
            return;
        }
        if m.complete && m.errors == 0 {
            self.ok += 1;
        } else {
            self.bad += 1;
        }
        self.count += 1;
        out.decodes.push(message_decode(&m));
        self.kept.push(Kept { msg: m, repeats: 1 });
        if self.kept.len() > 100 {
            self.kept.remove(0);
        }
        out.tables.push(self.table());
    }
}

impl Receiver for NavtexReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let x: Vec<Complex32> = iq.iter().map(|v| crate::util::clean(*v)).collect();
        let p = x.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>() / x.len() as f64;
        self.level = db(p) as f32;
        self.base.clear();
        self.dec4.process(&x, &mut self.base);
        self.bits.clear();
        self.front.process(&self.base, &mut self.bits);
        for &b in &self.bits {
            for d in self.fec.iter_mut() {
                d.push_bit(b); // B = 1 = the higher tone
            }
        }
        for k in 0..2 {
            let chars = std::mem::take(&mut self.fec[k].chars);
            let s: String = chars
                .iter()
                .filter(|&&c| c != b'\r')
                .map(|&c| c as char)
                .collect();
            push_text(out, "NAVTEX", &s);
            for m in std::mem::take(&mut self.fec[k].messages) {
                self.take(m, out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let k = usize::from(self.fec[1].valid_chars > self.fec[0].valid_chars);
        let info = self.front.info;
        let text = if info.found {
            format!(
                "FSK at {:+.0} Hz; {} characters ({} bad){}; {} messages, {} with errors",
                info.centre_hz,
                self.fec[k].chars_out,
                self.fec[k].bad_chars,
                if k == 1 { ", inverted" } else { "" },
                self.count,
                self.bad
            )
        } else {
            format!("searching for 170 Hz FSK; {} messages", self.count)
        };
        RxStatus {
            locked: self.fec.iter().any(FecDecoder::locked),
            level_db: self.level,
            snr_db: info.found.then_some(info.snr_db as f32),
            text,
            decodes: self.count,
        }
    }

    fn reset(&mut self) {
        // after a retune: the signal is forgotten, the list of messages stays
        let kept = std::mem::take(&mut self.kept);
        let (count, ok, bad) = (self.count, self.ok, self.bad);
        *self = NavtexReceiver::new();
        self.kept = kept;
        self.count = count;
        self.ok = ok;
        self.bad = bad;
    }
}

// ---- test signal

/// The FEC bits of one message: `idle_sec` of phasing signals, the text, the end.
pub fn message_bits(text: &str, idle_sec: f64) -> Vec<u8> {
    rusty_air_sdr_mode_cw::sitor::fec_bits(text, idle_sec)
}

/// Settings of a rendered test signal.
#[derive(Debug, Clone, Copy)]
pub struct TxCfg {
    pub rate: f64,
    pub offset_hz: f64,
    /// Bit clock error, ppm.
    pub clock_ppm: f64,
    pub amp: f32,
}

impl Default for TxCfg {
    fn default() -> Self {
        TxCfg {
            rate: RATE,
            offset_hz: 0.0,
            clock_ppm: 0.0,
            amp: 0.2,
        }
    }
}

/// Continuous phase 100 Bd FSK, 170 Hz shift, B = 1 = the higher tone, centred on `offset_hz`.
pub fn modulate(bits: &[u8], cfg: &TxCfg) -> Vec<Complex32> {
    let spb = cfg.rate / (100.0 * (1.0 + cfg.clock_ppm * 1e-6));
    let n = (bits.len() as f64 * spb) as usize;
    let mut ph = 0f64;
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let k = ((i as f64 / spb) as usize).min(bits.len().saturating_sub(1));
        let f = cfg.offset_hz
            + if bits.get(k).copied().unwrap_or(0) == 1 {
                85.0
            } else {
                -85.0
            };
        ph = (ph + 2.0 * PI * f / cfg.rate) % (2.0 * PI);
        out.push(Complex32::new(
            cfg.amp * ph.cos() as f32,
            cfg.amp * ph.sin() as f32,
        ));
    }
    out
}

/// Two Rayleigh paths 1 ms apart, 0.5 Hz Doppler spread (the C++ test signal's fading option), at 48 kHz.
pub struct Fader {
    rng: Rng,
    g: [Complex32; 2],
    prev: [Complex32; 2],
    hist: Vec<Complex32>,
    hp: usize,
    cnt: usize,
}

impl Fader {
    const DELAY: usize = 48;
    const STEP: usize = 480;
    pub fn new(seed: u64) -> Fader {
        let mut rng = Rng::new(seed);
        let mut c = || {
            Complex32::new(
                (rng.gauss() * std::f64::consts::FRAC_1_SQRT_2) as f32,
                (rng.gauss() * std::f64::consts::FRAC_1_SQRT_2) as f32,
            )
        };
        let g = [c(), c()];
        Fader {
            rng,
            g,
            prev: g,
            hist: vec![Complex32::default(); Self::DELAY + 1],
            hp: 0,
            cnt: 0,
        }
    }
    pub fn process(&mut self, x: &mut [Complex32]) {
        for v in x.iter_mut() {
            if self.cnt == 0 {
                for p in 0..2 {
                    self.prev[p] = self.g[p];
                    let rho = 0.9695f32;
                    let s = (1.0 - rho * rho).sqrt();
                    let n = Complex32::new(
                        (self.rng.gauss() * std::f64::consts::FRAC_1_SQRT_2) as f32,
                        (self.rng.gauss() * std::f64::consts::FRAC_1_SQRT_2) as f32,
                    );
                    self.g[p] = self.g[p] * rho + n * s;
                }
            }
            let a = self.cnt as f32 / Self::STEP as f32;
            let g1 = self.prev[0] + (self.g[0] - self.prev[0]) * a;
            let g2 = self.prev[1] + (self.g[1] - self.prev[1]) * a;
            self.cnt = (self.cnt + 1) % Self::STEP;
            self.hist[self.hp] = *v;
            let d = self.hist[(self.hp + 1) % (Self::DELAY + 1)];
            self.hp = (self.hp + 1) % (Self::DELAY + 1);
            *v = (g1 * *v + g2 * d) * std::f32::consts::FRAC_1_SQRT_2;
        }
    }
}

/// The three demo messages one after another, each after `idle_sec` of phasing, with 1 s of silence between them.
pub fn render_demo(cfg: &TxCfg, idle_sec: f64) -> Vec<Complex32> {
    let mut v = Vec::new();
    for t in DEMO {
        v.extend(modulate(&message_bits(t, idle_sec), cfg));
        v.extend(vec![Complex32::default(); cfg.rate as usize]);
    }
    v
}

/// The test signal: the three demo messages, 120 Hz off the dial, 15 dB SNR in 3 kHz, repeated.
pub struct NavtexGen {
    loop_: Vec<Complex32>,
    pos: usize,
    rng: Rng,
    sigma: f32,
}

impl Default for NavtexGen {
    fn default() -> Self {
        Self::new()
    }
}

impl NavtexGen {
    pub fn new() -> NavtexGen {
        let cfg = TxCfg {
            offset_hz: 120.0,
            ..TxCfg::default()
        };
        let loop_ = render_demo(&cfg, 3.0);
        NavtexGen {
            loop_,
            pos: 0,
            rng: Rng::new(518),
            sigma: sigma_for(f64::from(cfg.amp * cfg.amp), 15.0, 3000.0, RATE),
        }
    }
}

impl Generator for NavtexGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.loop_[self.pos]
                + Complex32::new(
                    self.rng.gauss() as f32 * self.sigma,
                    self.rng.gauss() as f32 * self.sigma,
                );
            self.pos = (self.pos + 1) % self.loop_.len();
        }
    }
}
