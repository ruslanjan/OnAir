// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ATIS, the Automatic Transmitter Identification System of the European inland waterways (not AIS): a VHF radio
//! sends its ten digit identity by itself when the operator lets go of the push-to-talk key, 1200 Bd FSK with 1300
//! and 2100 Hz tones on the phase modulated carrier, in the DSC code. The voice of the channel plays as narrow FM;
//! the identity is decoded through the DSC VHF path (time diversity, check symbol), checked and listed with the
//! country and the call sign it spells. Port of core/src/atis (atis_rx.cpp, atis_proto.cpp, atis_gen.cpp).
//!
//! Input: 48 kHz complex centred on the channel. The tone slicer looks at exactly 1300 and 2100 Hz, so as in the
//! C++ the stream is also read shifted by +-500, +-1000 and +-1600 Hz for a radio that is off frequency.

pub mod proto;

#[cfg(test)]
mod tests;

use crate::dsc::proto::DscDecoder;
use crate::dsc::tone::{BASE_RATE, VhfSlicer};
use crate::util::{Rng, db};
use crate::voice::{NfmChannel, VoiceLike};
use onair_core::{
    AudioBlock, Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut,
};
use onair_dsp::FirDecimator;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("atis_inland_waterways");
pub const RATE: f64 = 48_000.0;

const BRANCH_HZ: [f64; 7] = [0.0, -500.0, 500.0, -1000.0, 1000.0, -1600.0, 1600.0];
/// The same burst found by several branches and polarities: within this time it is one message.
const DUP_SEC: f64 = 0.5;

struct Branch {
    hz: f64,
    phase: f64,
    slicer: VhfSlicer,
    dec: [DscDecoder; 2],
    mixed: Vec<Complex32>,
    bits: Vec<f32>,
}

#[derive(Debug, Clone)]
struct Station {
    digits: String,
    callsign: String,
    country: String,
    count: u32,
    first: f64,
    last: f64,
    best_db: f64,
}

pub struct AtisReceiver {
    dec2: FirDecimator<Complex32>,
    base: Vec<Complex32>,
    br: Vec<Branch>,
    voice: NfmChannel,
    audio_on: bool,
    audio: Vec<f32>,
    n_in: u64,
    level: f64,
    ok: u64,
    bad: u64,
    other: u64,
    recent: Vec<(String, f64)>,
    stations: Vec<Station>,
    last_cfo: f64,
}

impl Default for AtisReceiver {
    fn default() -> Self {
        Self::new()
    }
}

/// The decode of one identity.
pub fn id_decode(id: &proto::Id, voice_sec: Option<f64>, cfo: f64) -> Decode {
    let mut d = Decode::new(
        ID,
        format!(
            "ATIS {}: {}{}",
            id.digits,
            id.callsign,
            if id.country.is_empty() {
                String::new()
            } else {
                format!(" ({})", id.country)
            }
        ),
    )
    .field("identity", &id.digits)
    .field("callsign", &id.callsign)
    .field("first_letter", &id.first_letter_note)
    .field("mmsi_form", &id.mmsi)
    .field(
        "standard",
        if id.standard_z {
            "9 MID ..."
        } else {
            "not starting with 9"
        },
    )
    .field("carrier_offset_hz", format!("{cfo:+.0}"));
    if !id.country.is_empty() {
        d = d.field("country", &id.country);
    }
    if let Some(v) = voice_sec {
        d = d.field("voice_sec", format!("{v:.1}"));
    }
    d
}

impl AtisReceiver {
    pub fn new() -> AtisReceiver {
        AtisReceiver {
            dec2: FirDecimator::new(2, 0.8),
            base: Vec::new(),
            br: BRANCH_HZ
                .iter()
                .map(|&hz| Branch {
                    hz,
                    phase: 0.0,
                    slicer: VhfSlicer::new(),
                    dec: [DscDecoder::new(false, true), DscDecoder::new(true, true)],
                    mixed: Vec::new(),
                    bits: Vec::new(),
                })
                .collect(),
            voice: NfmChannel::new(),
            audio_on: true,
            audio: Vec::new(),
            n_in: 0,
            level: -200.0,
            ok: 0,
            bad: 0,
            other: 0,
            recent: Vec::new(),
            stations: Vec::new(),
            last_cfo: 0.0,
        }
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / RATE
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "atis_stations".into(),
            title: "ATIS stations heard".into(),
            columns: [
                "Identity",
                "Call sign",
                "Country",
                "Heard",
                "First (s)",
                "Last (s)",
                "Best level dB",
            ]
            .iter()
            .map(|s| (*s).to_owned())
            .collect(),
            rows: self
                .stations
                .iter()
                .map(|s| {
                    vec![
                        s.digits.clone(),
                        s.callsign.clone(),
                        s.country.clone(),
                        s.count.to_string(),
                        format!("{:.1}", s.first),
                        format!("{:.1}", s.last),
                        format!("{:.1}", s.best_db),
                    ]
                })
                .collect(),
        }
    }

    fn take_calls(&mut self, out: &mut RxOutput) {
        let t = self.now();
        for b in 0..self.br.len() {
            for p in 0..2 {
                let calls = std::mem::take(&mut self.br[b].dec[p].calls);
                for c in calls {
                    if c.format != proto::FORMAT_SPECIFIER {
                        if c.format >= 0 && c.ecc_ok {
                            self.other += 1;
                        }
                        continue;
                    }
                    let id = proto::id_from_symbols(&c.symbols);
                    if !id.valid {
                        continue;
                    }
                    // the same burst from several branches or polarities: one message
                    self.recent.retain(|(_, s)| t - *s < DUP_SEC);
                    if !c.ecc_ok || id.partial {
                        if self.recent.is_empty() {
                            self.bad += 1;
                        }
                        continue;
                    }
                    if self.recent.iter().any(|(d, _)| *d == id.digits) {
                        continue;
                    }
                    self.recent.push((id.digits.clone(), t));
                    self.ok += 1;
                    let cfo = -self.br[b].hz - self.br[b].slicer.afc_hz();
                    self.last_cfo = cfo;
                    let voice = self
                        .voice
                        .call_start()
                        .map(|s| (self.voice.time() - s).max(0.0));
                    out.decodes.push(id_decode(&id, voice, cfo));
                    if let Some(s) = self.stations.iter_mut().find(|s| s.digits == id.digits) {
                        s.count += 1;
                        s.last = t;
                        s.best_db = s.best_db.max(self.level);
                    } else {
                        self.stations.insert(
                            0,
                            Station {
                                digits: id.digits.clone(),
                                callsign: id.callsign.clone(),
                                country: id.country.clone(),
                                count: 1,
                                first: t,
                                last: t,
                                best_db: self.level,
                            },
                        );
                        self.stations.truncate(200);
                    }
                    out.tables.push(self.table());
                }
            }
        }
    }
}

impl Receiver for AtisReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let x: Vec<Complex32> = iq.iter().map(|v| crate::util::clean(*v)).collect();
        let p = x.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>() / x.len() as f64;
        self.level = db(p);
        self.n_in += x.len() as u64;
        self.audio.clear();
        self.voice.process(&x, &mut self.audio);
        if self.audio_on && !self.audio.is_empty() {
            out.audio = Some(AudioBlock {
                rate: RATE as u32,
                channels: 1,
                samples: self.audio.clone(),
            });
        }
        self.dec2.process(&x, &mut self.base);
        for b in self.br.iter_mut() {
            let w = -2.0 * PI * b.hz / BASE_RATE;
            b.mixed.clear();
            for v in &self.base {
                b.mixed
                    .push(*v * Complex32::new(b.phase.cos() as f32, b.phase.sin() as f32));
                b.phase = (b.phase + w) % (2.0 * PI);
            }
            b.bits.clear();
            b.slicer.process(&b.mixed, &mut b.bits);
            for &v in &b.bits {
                b.dec[0].push_bit(v); // 1300 Hz = Y = 1
                b.dec[1].push_bit(v);
            }
        }
        self.take_calls(out);
        self.voice.calls.clear();
    }

    fn status(&self) -> RxStatus {
        let locked = self.br.iter().any(|b| b.dec.iter().any(DscDecoder::locked));
        RxStatus {
            locked,
            level_db: self.level as f32,
            snr_db: None,
            text: format!(
                "{}{} identities, {} failed the check, {} other DSC calls; {} stations{}",
                if self.voice.is_open() { "voice; " } else { "" },
                self.ok,
                self.bad,
                self.other,
                self.stations.len(),
                if self.ok > 0 {
                    format!("; last carrier offset {:+.0} Hz", self.last_cfo)
                } else {
                    String::new()
                }
            ),
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        let (stations, ok, bad, other) = (
            std::mem::take(&mut self.stations),
            self.ok,
            self.bad,
            self.other,
        );
        let (sq, de, au) = (self.voice.squelch, self.voice.deemphasis, self.audio_on);
        *self = AtisReceiver::new();
        self.stations = stations;
        self.ok = ok;
        self.bad = bad;
        self.other = other;
        self.voice.squelch = sq;
        self.voice.deemphasis = de;
        self.audio_on = au;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::bool("audio", "Play the voice", self.audio_on),
            Param::int("squelch", "Squelch", i64::from(self.voice.squelch), 0, 100),
            Param::bool("deemphasis", "De-emphasis (750 us)", self.voice.deemphasis),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let flag = |v: &str| -> Result<bool> {
            match v {
                "true" | "1" | "on" => Ok(true),
                "false" | "0" | "off" => Ok(false),
                _ => Err(Error::Format(format!("\"{v}\": not true or false"))),
            }
        };
        match key {
            "audio" => self.audio_on = flag(value)?,
            "deemphasis" => self.voice.deemphasis = flag(value)?,
            "squelch" => {
                let v: i32 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\": not a number")))?;
                if !(0..=100).contains(&v) {
                    return Err(Error::Format("0 .. 100".into()));
                }
                self.voice.squelch = v;
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }
}

// ---- test signal

/// Settings of the test signal.
#[derive(Debug, Clone)]
pub struct GenCfg {
    pub rate: f64,
    pub cfo_hz: f64,
    /// Carrier to noise in 12.5 kHz; >= 99 no noise.
    pub snr_db: f64,
    pub amp: f64,
    /// Phase modulation (as on the air) or flat FM.
    pub phase_mod: bool,
    /// Radians of phase deviation for a full-scale tone, or (flat FM) deviation in units of 1.7 kHz.
    pub mod_index: f64,
    pub voice_sec: f64,
    pub gap_sec: f64,
    pub after_voice_sec: f64,
    pub dot_bits: usize,
    pub clock_ppm: f64,
    pub ids: Vec<String>,
    pub seed: u64,
}

impl Default for GenCfg {
    fn default() -> Self {
        GenCfg {
            rate: RATE,
            cfo_hz: 0.0,
            snr_db: 99.0,
            amp: 0.4,
            phase_mod: true,
            mod_index: 1.0,
            voice_sec: 1.2,
            gap_sec: 1.0,
            after_voice_sec: 0.04,
            dot_bits: 20,
            clock_ppm: 0.0,
            ids: proto::test_ids(),
            seed: 1,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum St {
    Gap,
    Voice,
    After,
    Data,
}

/// Voice, then the identity burst, then a gap without carrier; one identity of the list per transmission.
pub struct AtisGen {
    c: GenCfg,
    rng: Rng,
    sigma: f64,
    st: St,
    left: f64,
    bits: Vec<u8>,
    bit_pos: f64,
    idx: usize,
    carrier_ph: f64,
    aud_ph: f64,
    fm_ph: f64,
    voice: VoiceLike,
}

impl Default for AtisGen {
    fn default() -> Self {
        Self::new()
    }
}

impl AtisGen {
    /// The test signal: the five test identities, 1 kHz off, 15 dB carrier to noise in 12.5 kHz.
    pub fn new() -> AtisGen {
        AtisGen::with(GenCfg {
            cfo_hz: 1000.0,
            snr_db: 15.0,
            ..GenCfg::default()
        })
    }

    pub fn with(mut c: GenCfg) -> AtisGen {
        if c.ids.is_empty() {
            c.ids = proto::test_ids();
        }
        let sigma = if c.snr_db < 99.0 {
            (c.amp * c.amp / 10f64.powf(c.snr_db / 10.0) * (c.rate / 12.5e3) / 2.0).sqrt()
        } else {
            0.0
        };
        AtisGen {
            rng: Rng::new(c.seed),
            sigma,
            st: St::Gap,
            left: 0.05,
            bits: Vec::new(),
            bit_pos: 0.0,
            idx: 0,
            carrier_ph: 0.0,
            aud_ph: 0.0,
            fm_ph: 0.0,
            voice: VoiceLike::default(),
            c,
        }
    }

    /// Seconds of one whole transmission cycle (gap, voice, burst) of the longest identity.
    pub fn cycle_sec(&self) -> f64 {
        let bits = proto::frame_bits(&self.c.ids[0], self.c.dot_bits).len() as f64;
        self.c.gap_sec + self.c.voice_sec + self.c.after_voice_sec + bits / 1200.0 + 0.05
    }

    fn begin(&mut self) {
        self.st = if self.c.voice_sec > 0.0 {
            St::Voice
        } else {
            St::After
        };
        self.left = if self.c.voice_sec > 0.0 {
            self.c.voice_sec
        } else {
            self.c.after_voice_sec
        };
        self.bits = proto::frame_bits(&self.c.ids[self.idx % self.c.ids.len()], self.c.dot_bits);
        self.idx += 1;
        self.bit_pos = 0.0;
        self.aud_ph = 0.0;
    }

    fn step(&mut self) -> Option<f64> {
        let dt = 1.0 / self.c.rate;
        match self.st {
            St::Gap => {
                self.left -= dt;
                if self.left <= 0.0 {
                    self.begin();
                }
                None
            }
            St::Voice => {
                let a = self.voice.next(self.c.rate);
                self.left -= dt;
                if self.left <= 0.0 {
                    self.st = St::After;
                    self.left = self.c.after_voice_sec;
                }
                Some(a)
            }
            St::After => {
                self.left -= dt;
                if self.left <= 0.0 {
                    self.st = St::Data;
                }
                Some(0.0)
            }
            St::Data => {
                let bi = self.bit_pos as usize;
                if bi >= self.bits.len() {
                    self.st = St::Gap;
                    self.left = self.c.gap_sec;
                    return None;
                }
                let f = if self.bits[bi] == 1 { 1300.0 } else { 2100.0 };
                self.aud_ph = (self.aud_ph + 2.0 * PI * f * dt) % (2.0 * PI);
                self.bit_pos += 1200.0 * (1.0 + self.c.clock_ppm * 1e-6) * dt;
                Some(self.aud_ph.cos())
            }
        }
    }
}

impl Generator for AtisGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let on = self.step();
            self.carrier_ph =
                (self.carrier_ph + 2.0 * PI * self.c.cfo_hz / self.c.rate) % (2.0 * PI);
            let (mut re, mut im) = (0.0, 0.0);
            if let Some(a) = on {
                let th = if self.c.phase_mod {
                    self.carrier_ph + self.c.mod_index * a
                } else {
                    self.fm_ph = (self.fm_ph
                        + 2.0 * PI * self.c.mod_index * 1700.0 * a / self.c.rate)
                        % (2.0 * PI);
                    self.carrier_ph + self.fm_ph
                };
                re = self.c.amp * th.cos();
                im = self.c.amp * th.sin();
            }
            if self.sigma > 0.0 {
                re += self.sigma * self.rng.gauss();
                im += self.sigma * self.rng.gauss();
            }
            *o = Complex32::new(re as f32, im as f32);
        }
    }
}
