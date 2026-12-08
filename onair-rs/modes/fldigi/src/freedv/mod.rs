// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! FreeDV 1600 digital voice. The C++ (core/src/hfdig/hfdig_freedv.cpp) loads libcodec2 at run time; here the parts of codec2
//! 1.2.0 that FreeDV 1600 needs are in Rust: the FDMDV modem (`fdmdv`, port of fdmdv.c), the frame of freedv_1600.c (Golay
//! (23,12) over the most important 12 codec bits, the text channel in the spare voicing bit, golay23.c and varicode.c), and the
//! Codec 2 1300 vocoder from the `codec2` crate (pure Rust, LGPL-2.1).
//!
//! As in the C++, a signal counts as FreeDV only after the modem's sync held for 1.5 s with an SNR estimate of 3 dB or more
//! (the flag alone also fires on RTTY, SSTV and noise); speech and text are given only then.

pub mod fdmdv;
pub mod tables;

use crate::common::{AUDIO_RATE, AudioSource, UsbFront, UsbTx};
use codec2::{Codec2, Codec2Mode};
use fdmdv::{Fdmdv, M};
use onair_core::{
    AudioBlock, Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TextOut,
};
use onair_dsp::Resampler;
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const ID: ModeId = ModeId("freedv");

const NC: usize = 16;
const CODEC_BITS: usize = 52;
const SPEECH: usize = 320;
/// Index of the spare voicing bit of Codec 2 1300 that carries the text (codec2_get_spare_bit_index).
const SPARE_BIT: usize = 2;
const SQUELCH_DB: f32 = 2.0;
/// The C++ wrapper: sync held this long (8 kHz samples) with at least `MIN_SNR_DB`.
const CONFIRM_SAMPLES: u64 = 12000;
const MIN_SNR_DB: f32 = 3.0;
/// Input scale of freedv_rx (16-bit audio over FDMDV_SCALE).
const IN_SCALE: f32 = 12000.0 / 825.0;
const OUT_RATE: f64 = 48_000.0;

// ---------------------------------------------------------------- Golay (23,12), golay23.c

const GOLAY_POLY: u32 = 0xC75;

fn golay_syndrome(mut c: u32) -> u32 {
    for x in (0..=11).rev() {
        if c & ((1 << 11) << x) != 0 {
            c ^= GOLAY_POLY << x;
        }
    }
    c
}

pub fn golay_encode(d: u32) -> u32 {
    let c = (d & 0xFFF) << 11;
    golay_syndrome(c) | c
}

/// The corrected codeword (message in the top 12 bits).
pub fn golay_decode(c: u32) -> u32 {
    static T: OnceLock<Vec<u32>> = OnceLock::new();
    let t = T.get_or_init(|| {
        let mut t = vec![0u32; 2048];
        for x in 0..23 {
            t[golay_syndrome(1 << x) as usize] = 1 << x;
        }
        for x in 0..22 {
            for y in x + 1..23 {
                let d = (1 << x) | (1 << y);
                t[golay_syndrome(d) as usize] = d;
            }
        }
        for x in 0..21 {
            for y in x + 1..22 {
                for z in y + 1..23 {
                    let d = (1 << x) | (1 << y) | (1 << z);
                    t[golay_syndrome(d) as usize] = d;
                }
            }
        }
        t
    });
    let c = c & 0x7F_FFFF;
    c ^ t[golay_syndrome(c) as usize & 2047]
}

// ---------------------------------------------------------------- varicode (code 1: PSK31), varicode.c

const VARICODE_MAX_BITS: usize = 12;

fn varicode_encode(ch: u8) -> Vec<u8> {
    let c = if ch >= 128 { b' ' } else { ch } as usize;
    let mut packed = (tables::VARICODE[2 * c] as u16) << 8 | tables::VARICODE[2 * c + 1] as u16;
    let (mut out, mut zeros) = (Vec::new(), 0);
    while zeros < 2 && out.len() <= VARICODE_MAX_BITS {
        let b = (packed & 0x8000 != 0) as u8;
        zeros = if b == 1 { 0 } else { zeros + 1 };
        out.push(b);
        packed <<= 1;
    }
    out
}

#[derive(Default)]
struct VaricodeDec {
    state: bool,
    packed: u16,
    v_len: usize,
    n_zeros: usize,
}

impl VaricodeDec {
    fn bit(&mut self, b: u8) -> Option<u8> {
        if !self.state {
            if b == 0 {
                return None;
            }
            self.state = true;
        }
        let mut found = None;
        if b != 0 {
            self.packed |= 0x8000u16.checked_shr(self.v_len as u32).unwrap_or(0);
            self.n_zeros = 0;
        } else {
            self.n_zeros += 1;
        }
        self.v_len += 1;
        if self.n_zeros == 2 {
            let (b1, b2) = ((self.packed >> 8) as u8, self.packed as u8);
            found = (0..128u8).rev().find(|&i| {
                tables::VARICODE[2 * i as usize] == b1 && tables::VARICODE[2 * i as usize + 1] == b2
            });
            *self = VaricodeDec::default();
        }
        if self.v_len > VARICODE_MAX_BITS {
            *self = VaricodeDec::default();
        }
        found
    }
}

fn pack_bits(bits: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; bits.len().div_ceil(8)];
    for (i, &b) in bits.iter().enumerate() {
        out[i / 8] |= (b & 1) << (7 - i % 8);
    }
    out
}

fn unpack_bits(bytes: &[u8], n: usize) -> Vec<u8> {
    (0..n).map(|i| (bytes[i / 8] >> (7 - i % 8)) & 1).collect()
}

// ---------------------------------------------------------------- FreeDV 1600 transmitter

/// The FreeDV 1600 modulator with Codec 2 1300 and the text channel (freedv_comptx_fdmdv_1600).
pub struct Freedv1600Tx {
    modem: Fdmdv,
    codec: Codec2,
    text: Vec<u8>,
    text_pos: usize,
    var_bits: Vec<u8>,
    var_pos: usize,
}

impl Freedv1600Tx {
    pub fn new(text: &str) -> Self {
        Freedv1600Tx {
            modem: Fdmdv::new(NC),
            codec: Codec2::new(Codec2Mode::MODE_1300),
            text: text.bytes().collect(),
            text_pos: 0,
            var_bits: Vec::new(),
            var_pos: 0,
        }
    }

    /// 320 samples of 8 kHz speech (16-bit scale) to 320 modem samples (real, as freedv_tx, scale of the C library).
    pub fn frame(&mut self, speech: &[i16], out: &mut Vec<f32>) {
        let mut packed = [0u8; 7];
        self.codec.encode(&mut packed, speech);
        let mut payload = unpack_bits(&packed, CODEC_BITS);
        if self.var_pos < self.var_bits.len() {
            payload[SPARE_BIT] = self.var_bits[self.var_pos];
            self.var_pos += 1;
        }
        if self.var_pos >= self.var_bits.len() && !self.text.is_empty() {
            let c = self.text[self.text_pos % self.text.len()];
            self.text_pos += 1;
            self.var_bits = varicode_encode(c);
            self.var_pos = 0;
        }
        let mut data = 0u32;
        for &b in payload[..8].iter().chain(&payload[11..15]) {
            data = (data << 1) | b as u32;
        }
        let cw = golay_encode(data);
        let mut bits = payload.clone();
        bits.extend((0..11).map(|j| ((cw >> (10 - j)) & 1) as u8));
        bits.push(0);
        let mut fdm = vec![Complex32::default(); M];
        let n = self.modem.bits_per_frame();
        for half in 0..2 {
            self.modem.modulate(&bits[half * n..half * n + n], &mut fdm);
            out.extend(fdm.iter().map(|v| v.re * 825.0));
        }
    }
}

// ---------------------------------------------------------------- FreeDV 1600 receiver

/// What one modem frame gave.
#[derive(Default)]
pub struct RxFrame {
    pub speech: Option<Vec<i16>>,
    pub text: Option<u8>,
}

pub struct Freedv1600Rx {
    pub modem: Fdmdv,
    codec: Codec2,
    rx_bits: Vec<u8>,
    even: bool,
    var: VaricodeDec,
    pub bit_errors: u64,
    pub bits: u64,
}

impl Default for Freedv1600Rx {
    fn default() -> Self {
        Self::new()
    }
}

impl Freedv1600Rx {
    pub fn new() -> Self {
        Freedv1600Rx {
            modem: Fdmdv::new(NC),
            codec: Codec2::new(Codec2Mode::MODE_1300),
            rx_bits: vec![0; 2 * 2 * NC],
            even: false,
            var: VaricodeDec::default(),
            bit_errors: 0,
            bits: 0,
        }
    }

    pub fn nin(&self) -> usize {
        self.modem.nin
    }

    /// `rx`: `nin()` samples of real audio (scale of the C library's 16-bit input over FDMDV_SCALE).
    pub fn frame(&mut self, rx: &[Complex32]) -> RxFrame {
        let n = self.modem.bits_per_frame();
        let mut bits = vec![0u8; n];
        let reliable = self.modem.demod(rx, &mut bits);
        let mut out = RxFrame::default();
        if reliable {
            self.even = true;
        }
        if !self.modem.sync {
            return out;
        }
        if !self.even {
            self.rx_bits[..n].copy_from_slice(&bits);
        } else {
            self.rx_bits[n..].copy_from_slice(&bits);
            let b = &self.rx_bits;
            let mut recd = 0u32;
            for &x in b[..8]
                .iter()
                .chain(&b[11..15])
                .chain(&b[CODEC_BITS..CODEC_BITS + 11])
            {
                recd = (recd << 1) | (x & 1) as u32;
            }
            let cw = golay_decode(recd);
            self.bit_errors += (recd ^ cw).count_ones() as u64;
            self.bits += 23;
            let mut payload = b[..CODEC_BITS].to_vec();
            for i in 0..8 {
                payload[i] = ((cw >> (22 - i)) & 1) as u8;
            }
            for (i, j) in (8..12).zip(11..15) {
                payload[j] = ((cw >> (22 - i)) & 1) as u8;
            }
            out.text = self.var.bit(payload[SPARE_BIT]);
            payload[SPARE_BIT] = payload[1] | payload[3];
            if self.modem.snr_db() > SQUELCH_DB {
                let mut speech = vec![0i16; SPEECH];
                self.codec.decode(&mut speech, &pack_bits(&payload));
                out.speech = Some(speech);
            }
        }
        // freewheels if the reliable sync goes on bad channels
        self.even = !self.even;
        out
    }
}

// ---------------------------------------------------------------- test transmitter

/// Synthetic speech (voiced, gliding pitch, vowel-like formants, syllable rhythm) through FreeDV 1600 with the text
/// "ONAIR TEST", at an rms of 0.35 (FreedvTestAudio of the C++).
pub struct FreedvAudio {
    tx: Freedv1600Tx,
    t: f64,
    ph: f64,
    gain: f32,
    q: Vec<f32>,
    pos: usize,
    warm: Vec<f32>,
}

impl Default for FreedvAudio {
    fn default() -> Self {
        Self::new("ONAIR TEST\r")
    }
}

impl FreedvAudio {
    pub fn new(text: &str) -> Self {
        let mut a = FreedvAudio {
            tx: Freedv1600Tx::new(text),
            t: 0.0,
            ph: 0.0,
            gain: 1.0,
            q: Vec::new(),
            pos: 0,
            warm: Vec::new(),
        };
        let (mut p, mut cnt) = (0f64, 0usize);
        for fr in 0..8 {
            let mut v = Vec::new();
            a.block(&mut v);
            if fr >= 2 {
                p += v.iter().map(|&s| (s as f64) * (s as f64)).sum::<f64>();
                cnt += v.len();
            }
            a.warm.extend(v);
        }
        a.gain = if cnt > 0 && p > 0.0 {
            (0.35 / (p / cnt as f64).sqrt()) as f32
        } else {
            1.0 / 16384.0
        };
        let g = a.gain;
        a.warm.iter_mut().for_each(|s| *s *= g);
        a
    }

    fn block(&mut self, out: &mut Vec<f32>) {
        let mut speech = [0i16; SPEECH];
        for s in speech.iter_mut() {
            let t = self.t;
            self.t += 1.0 / 8000.0;
            let f0 = 115.0 + 30.0 * (2.0 * PI * 0.6 * t).sin();
            self.ph += 2.0 * PI * f0 / 8000.0;
            if self.ph > 2.0 * PI {
                self.ph -= 2.0 * PI;
            }
            let f1 = 500.0 + 300.0 * (2.0 * PI * 0.9 * t).sin();
            let f2 = 1500.0 + 500.0 * (2.0 * PI * 0.45 * t + 1.0).sin();
            let mut v = 0.0;
            let mut k = 1.0;
            while k * f0 < 3600.0 {
                let fk = k * f0;
                let w = (-((fk - f1) / 250.0).powi(2)).exp()
                    + 0.6 * (-((fk - f2) / 350.0).powi(2)).exp()
                    + 0.05;
                v += w * (k * self.ph).sin();
                k += 1.0;
            }
            let env = (0.5 + 0.6 * (2.0 * PI * 3.2 * t).sin()).max(0.0);
            *s = (v * env * 2500.0).clamp(-20000.0, 20000.0).round() as i16;
        }
        self.tx.frame(&speech, out);
    }
}

impl AudioSource for FreedvAudio {
    fn fill(&mut self, out: &mut [f32]) {
        for o in out {
            if self.pos >= self.q.len() {
                self.q.clear();
                self.pos = 0;
                if !self.warm.is_empty() {
                    std::mem::swap(&mut self.q, &mut self.warm);
                } else {
                    let mut v = Vec::new();
                    self.block(&mut v);
                    let g = self.gain;
                    self.q.extend(v.iter().map(|s| s * g));
                }
            }
            *o = self.q[self.pos].clamp(-1.0, 1.0);
            self.pos += 1;
        }
    }
}

pub struct FreedvGen(UsbTx);

impl Default for FreedvGen {
    fn default() -> Self {
        FreedvGen(UsbTx::new(Box::new(FreedvAudio::default())))
    }
}

impl Generator for FreedvGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}

// ---------------------------------------------------------------- receiver

pub struct FreedvReceiver {
    front: UsbFront,
    audio: Vec<f32>,
    acc: Vec<Complex32>,
    pub rx: Freedv1600Rx,
    up: Resampler<f32>,
    speech: Vec<f32>,
    out48: Vec<f32>,
    confirmed: bool,
    sync_run: u64,
    snr: f32,
    line: String,
    last_line: String,
    lines: u64,
    level: f32,
    speech_frames: u64,
}

impl Default for FreedvReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl FreedvReceiver {
    pub fn new() -> Self {
        FreedvReceiver {
            front: UsbFront::new(),
            audio: Vec::new(),
            acc: Vec::new(),
            rx: Freedv1600Rx::new(),
            up: Resampler::with_passband(AUDIO_RATE, OUT_RATE, 0.9),
            speech: Vec::new(),
            out48: Vec::new(),
            confirmed: false,
            sync_run: 0,
            snr: 0.0,
            line: String::new(),
            last_line: String::new(),
            lines: 0,
            level: -200.0,
            speech_frames: 0,
        }
    }

    fn end_line(&mut self, out: &mut RxOutput) {
        if self.line.is_empty() {
            return;
        }
        let l = std::mem::take(&mut self.line);
        if l != self.last_line {
            self.lines += 1;
            out.decodes.push(
                Decode::new(ID, format!("text: {l}"))
                    .field("text", &l)
                    .field("snr_db", format!("{:.0}", self.snr)),
            );
        }
        self.last_line = l;
    }
}

impl Receiver for FreedvReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.audio.clear();
        self.front.process(iq, &mut self.audio);
        self.level = self.front.level_peek();
        self.acc.extend(
            self.audio
                .iter()
                .map(|&v| Complex32::new(v.clamp(-1.0, 1.0) * IN_SCALE, 0.0)),
        );
        self.speech.clear();
        let mut head = 0;
        while self.acc.len() - head >= self.rx.nin() {
            let nin = self.rx.nin();
            let fr = self.rx.frame(&self.acc[head..head + nin]);
            head += nin;
            let snr = self.rx.modem.snr_db();
            self.snr = if snr.is_finite() { snr } else { 0.0 };
            if self.rx.modem.sync && self.snr >= MIN_SNR_DB {
                self.sync_run += nin as u64;
                if !self.confirmed && self.sync_run >= CONFIRM_SAMPLES {
                    // the text so far was noise
                    self.confirmed = true;
                    self.line.clear();
                }
            } else {
                if self.confirmed {
                    self.end_line(out);
                }
                self.sync_run = 0;
                self.confirmed = false;
                self.line.clear();
            }
            if !self.confirmed {
                continue;
            }
            if let Some(c) = fr.text {
                if c == b'\r' || c == b'\n' || c == 0 {
                    self.end_line(out);
                } else if (32..127).contains(&c) {
                    if self.line.len() >= 80 {
                        self.end_line(out);
                    }
                    self.line.push(c as char);
                    out.text.push(TextOut {
                        channel: "text".into(),
                        text: (c as char).to_string(),
                    });
                }
                if c == b'\r' || c == b'\n' {
                    out.text.push(TextOut {
                        channel: "text".into(),
                        text: "\n".into(),
                    });
                }
            }
            if let Some(s) = fr.speech {
                self.speech_frames += 1;
                self.speech.extend(s.iter().map(|&v| v as f32 / 32768.0));
            }
        }
        self.acc.drain(..head);
        if !self.speech.is_empty() {
            self.out48.clear();
            self.up.process(&self.speech, &mut self.out48);
            out.audio = Some(AudioBlock {
                rate: OUT_RATE as u32,
                channels: 1,
                samples: self.out48.clone(),
            });
        }
    }
    fn status(&self) -> RxStatus {
        let text = if self.confirmed {
            let t = if self.line.is_empty() {
                &self.last_line
            } else {
                &self.line
            };
            format!(
                "FreeDV 1600, SNR {:.0} dB, offset {:.0} Hz, Golay bit errors {} of {}{}",
                self.snr,
                self.rx.modem.foff,
                self.rx.bit_errors,
                self.rx.bits,
                if t.is_empty() {
                    String::new()
                } else {
                    format!(", text: {t}")
                }
            )
        } else if self.rx.modem.sync {
            "FreeDV 1600: checking the sync".into()
        } else {
            "searching for FreeDV 1600".into()
        };
        RxStatus {
            locked: self.confirmed,
            level_db: self.level,
            snr_db: self.confirmed.then_some(self.snr),
            text,
            decodes: self.lines,
        }
    }
    fn reset(&mut self) {
        self.front.reset();
        self.acc.clear();
        self.rx = Freedv1600Rx::new();
        self.up.reset();
        self.confirmed = false;
        self.sync_run = 0;
        self.line.clear();
        self.last_line.clear();
    }
    fn params(&self) -> Vec<Param> {
        Vec::new()
    }
    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(Error::Unsupported(format!("no setting \"{key}\"")))
    }
}

#[cfg(test)]
mod tests;
