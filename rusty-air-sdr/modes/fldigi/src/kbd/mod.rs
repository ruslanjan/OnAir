// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Keyboard-to-keyboard modes (core/src/hfdig/hfdig_kbd*.cpp): Olivia, Contestia, MFSK, THOR, DominoEX and Hellschreiber.
//! One receiver per family: the upper sideband front end, a search for the signal in the audio while none is locked, the
//! family's engine, the text (with the last callsign seen), MFSK pictures and the Hell picture. The parameters follow fldigi
//! (GPL, w1hkj/fldigi).

pub mod dsp;
pub mod hell;
pub mod ifk;
pub mod mfsk;
pub mod olivia;
pub mod tables;

use crate::common::{AUDIO_RATE, AudioSource, FftC, UsbFront, UsbTx, find_callsign, keep_tail};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TextOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const FS: f64 = AUDIO_RATE;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Family {
    Olivia,
    Contestia,
    Mfsk,
    Thor,
    Dominoex,
    Hell,
}

pub const OLIVIA_ID: ModeId = ModeId("olivia");
pub const CONTESTIA_ID: ModeId = ModeId("contestia");
pub const MFSK_ID: ModeId = ModeId("mfsk");
pub const THOR_ID: ModeId = ModeId("thor");
pub const DOMINOEX_ID: ModeId = ModeId("dominoex");
pub const HELL_ID: ModeId = ModeId("hellschreiber");

pub const MFSK_NAMES: [&str; 11] = [
    "MFSK4", "MFSK8", "MFSK11", "MFSK16", "MFSK22", "MFSK31", "MFSK32", "MFSK64", "MFSK128",
    "MFSK64L", "MFSK128L",
];
pub const THOR_NAMES: [&str; 10] = [
    "THOR 4",
    "THOR 5",
    "THOR 8",
    "THOR 11",
    "THOR 16",
    "THOR 22",
    "THOR 25x4",
    "THOR 50x1",
    "THOR 50x2",
    "THOR 100",
];
pub const DOM_NAMES: [&str; 6] = [
    "DominoEX 4",
    "DominoEX 5",
    "DominoEX 8",
    "DominoEX 11",
    "DominoEX 16",
    "DominoEX 22",
];
pub const HELL_NAMES: [&str; 7] = [
    "Feld Hell",
    "Slow Hell",
    "Hell 80",
    "HellX5",
    "HellX9",
    "FSK Hell 245",
    "FSK Hell 105",
];
pub const TONES_LIST: [&str; 8] = ["2", "4", "8", "16", "32", "64", "128", "256"];
pub const BW_LIST: [&str; 5] = ["125", "250", "500", "1000", "2000"];
pub const HELL_ROWS: usize = 14;

impl Family {
    pub fn id(self) -> ModeId {
        match self {
            Family::Olivia => OLIVIA_ID,
            Family::Contestia => CONTESTIA_ID,
            Family::Mfsk => MFSK_ID,
            Family::Thor => THOR_ID,
            Family::Dominoex => DOMINOEX_ID,
            Family::Hell => HELL_ID,
        }
    }
    pub fn name(self) -> &'static str {
        match self {
            Family::Olivia => "Olivia",
            Family::Contestia => "Contestia",
            Family::Mfsk => "MFSK",
            Family::Thor => "THOR",
            Family::Dominoex => "DominoEX",
            Family::Hell => "Hellschreiber",
        }
    }
    pub fn variants(self) -> &'static [&'static str] {
        match self {
            Family::Mfsk => &MFSK_NAMES,
            Family::Thor => &THOR_NAMES,
            Family::Dominoex => &DOM_NAMES,
            Family::Hell => &HELL_NAMES,
            _ => &[],
        }
    }
    /// MFSK16, THOR 16, DominoEX 11, Feld Hell.
    pub fn default_variant(self) -> usize {
        match self {
            Family::Mfsk => 3,
            Family::Thor => 4,
            Family::Dominoex => 3,
            _ => 0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct KbdConfig {
    pub family: Family,
    /// Olivia and Contestia.
    pub tones: usize,
    pub bandwidth: usize,
    /// The other families.
    pub variant: usize,
    /// Audio frequency of the middle of the signal.
    pub centre_hz: f64,
    /// Look for the signal in the audio while none is locked.
    pub auto_centre: bool,
}

impl KbdConfig {
    pub fn new(family: Family) -> Self {
        KbdConfig {
            family,
            tones: 32,
            bandwidth: 1000,
            variant: family.default_variant(),
            centre_hz: 1500.0,
            auto_centre: true,
        }
    }
}

/// A picture inside an MFSK stream (fldigi's picture mode).
#[derive(Clone, Debug, Default)]
pub struct KbdPicture {
    pub width: usize,
    pub height: usize,
    pub colour: bool,
    /// Samples per pixel at 8 kHz: 8, 4 or 2.
    pub spp: usize,
    pub samples_done: usize,
    pub samples_total: usize,
    pub done: bool,
    /// width * height * 3, row 0 on top.
    pub rgb: Vec<u8>,
}

/// What every engine reports.
#[derive(Default)]
pub struct EngineOut {
    /// New characters (bytes) since the caller took them.
    pub out: Vec<u8>,
    /// Hell: new pixel columns (14 bytes each, top row first).
    pub hell: Vec<u8>,
    pub locked: bool,
    pub snr_db: f32,
    pub offset_hz: f64,
    pub pic: Option<KbdPicture>,
    pub pic_dirty: bool,
    pub pic_done: bool,
    /// A picture is coming: leave the centre alone.
    pub busy: bool,
}

pub trait Engine: Send {
    fn feed(&mut self, x: &[f32]);
    /// The signal is forgotten.
    fn reset(&mut self);
    /// Audio frequency of the middle of the signal (resets the signal).
    fn set_centre(&mut self, hz: f64);
    fn bandwidth(&self) -> f64;
    fn st(&mut self) -> &mut EngineOut;
    fn st_ref(&self) -> &EngineOut;
}

/// Characters of the text: printable ASCII, tab and newline kept (13 is a newline unless a 10 follows), backspace erases.
#[derive(Default, Clone)]
pub struct TextFilter {
    last_cr: bool,
}

impl TextFilter {
    pub fn put(&mut self, o: &mut Vec<u8>, c: u32) {
        if c == 13 {
            o.push(b'\n');
            self.last_cr = true;
            return;
        }
        if c == 10 {
            if !self.last_cr {
                o.push(b'\n');
            }
            self.last_cr = false;
            return;
        }
        self.last_cr = false;
        if c == 8 {
            o.push(8);
            return;
        }
        if c == 9 || (32..127).contains(&c) || (128..256).contains(&c) {
            o.push(c as u8);
        }
    }
}

pub fn make_engine(c: &KbdConfig) -> Box<dyn Engine> {
    match c.family {
        Family::Olivia | Family::Contestia => Box::new(olivia::OliviaEngine::new(c)),
        Family::Mfsk => Box::new(mfsk::MfskEngine::new(c)),
        Family::Thor | Family::Dominoex => Box::new(ifk::IfkEngine::new(c)),
        Family::Hell => Box::new(hell::HellEngine::new(c)),
    }
}

/// Characters for a modulator: the text, repeated; `sent` counts what was taken.
pub struct TextSrc {
    pub text: Vec<u8>,
    pub pos: usize,
    pub sent: u64,
}

impl TextSrc {
    pub fn next_char(&mut self) -> u32 {
        if self.text.is_empty() {
            return 0;
        }
        let c = self.text[self.pos];
        self.pos = (self.pos + 1) % self.text.len();
        self.sent += 1;
        c as u32
    }
}

/// A modulator appends the audio of the text, a piece at a time, at about +-1.
pub trait Modulator: Send {
    fn next(&mut self, out: &mut Vec<f32>, src: &mut TextSrc);
}

pub const TEST_TEXT: &str =
    "CQ CQ CQ DE LY0AIR LY0AIR PSE K  THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 0123456789 ";

/// The transmitter: the text repeated, with a tuning error and a sample clock error (hfdig_kbd.cpp `Tx`).
pub struct KbdTx {
    amp: f64,
    step: f64,
    md: Box<dyn Modulator>,
    src: TextSrc,
    raw: Vec<f32>,
    pos: f64,
}

pub struct TxConfig {
    pub cfg: KbdConfig,
    pub text: String,
    pub offset_hz: f64,
    pub clock_ppm: f64,
    pub amp: f64,
    pub lead_sec: f64,
    pub picture: Option<KbdPicture>,
    pub picture_after_chars: u64,
}

impl TxConfig {
    pub fn new(cfg: KbdConfig) -> Self {
        TxConfig {
            cfg,
            text: TEST_TEXT.into(),
            offset_hz: 0.0,
            clock_ppm: 0.0,
            amp: 0.5,
            lead_sec: 0.3,
            picture: None,
            picture_after_chars: 40,
        }
    }
}

impl KbdTx {
    pub fn new(c: TxConfig) -> Self {
        let centre = c.cfg.centre_hz + c.offset_hz;
        let md: Box<dyn Modulator> = match c.cfg.family {
            Family::Olivia | Family::Contestia => Box::new(olivia::OliviaMod::new(&c.cfg, centre)),
            Family::Mfsk => Box::new(mfsk::MfskMod::new(
                &c.cfg,
                centre,
                c.picture.clone(),
                c.picture_after_chars,
            )),
            Family::Thor | Family::Dominoex => Box::new(ifk::IfkMod::new(&c.cfg, centre)),
            Family::Hell => Box::new(hell::HellMod::new(&c.cfg, centre)),
        };
        KbdTx {
            amp: c.amp,
            step: 1.0 + c.clock_ppm * 1e-6,
            md,
            src: TextSrc {
                text: c.text.into_bytes(),
                pos: 0,
                sent: 0,
            },
            raw: vec![0.0; (c.lead_sec * FS) as usize],
            pos: 0.0,
        }
    }
}

impl AudioSource for KbdTx {
    fn fill(&mut self, out: &mut [f32]) {
        for o in out {
            while self.pos as usize + 2 >= self.raw.len() {
                self.md.next(&mut self.raw, &mut self.src);
            }
            let k = self.pos as usize;
            let fr = self.pos - k as f64;
            *o =
                (self.amp * ((1.0 - fr) * self.raw[k] as f64 + fr * self.raw[k + 1] as f64)) as f32;
            self.pos += self.step;
            if self.pos > 16384.0 {
                let drop = self.pos as usize - 8;
                self.raw.drain(..drop);
                self.pos -= drop as f64;
            }
        }
    }
}

/// The test signal of a family on the upper sideband.
pub struct KbdGen {
    id: ModeId,
    tx: UsbTx,
}

impl KbdGen {
    pub fn new(c: TxConfig) -> Self {
        KbdGen {
            id: c.cfg.family.id(),
            tx: UsbTx::new(Box::new(KbdTx::new(c))),
        }
    }
    pub fn family(f: Family) -> Self {
        let mut c = TxConfig::new(KbdConfig::new(f));
        if f == Family::Mfsk {
            // MFSK16 carries a small picture in its test signal, after the first characters
            c.picture = Some(test_picture(32, 24, true));
            c.picture_after_chars = 40;
        }
        KbdGen::new(c)
    }
}

/// A small test picture: colour bars over a grey ramp.
pub fn test_picture(w: usize, h: usize, colour: bool) -> KbdPicture {
    let mut rgb = vec![0u8; w * h * 3];
    for y in 0..h {
        for x in 0..w {
            let p = &mut rgb[(y * w + x) * 3..(y * w + x) * 3 + 3];
            if y < h / 2 {
                let bar = x * 4 / w.max(1);
                let c = [[255, 255, 255], [255, 0, 0], [0, 255, 0], [0, 0, 255]][bar.min(3)];
                p.copy_from_slice(&c);
            } else {
                let v = (x * 255 / (w - 1).max(1)) as u8;
                p.copy_from_slice(&[v, v, v]);
            }
        }
    }
    KbdPicture {
        width: w,
        height: h,
        colour,
        spp: 8,
        rgb,
        ..KbdPicture::default()
    }
}

impl Generator for KbdGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.tx.generate(out);
    }
}

/// Columns of the Hell picture laid out as lines of text.
const HELL_LINE_COLS: usize = 300;
const HELL_LINES: usize = 8;

/// The receiver of one family.
pub struct KbdReceiver {
    cfg: KbdConfig,
    cfg_new: bool,
    front: UsbFront,
    audio: Vec<f32>,
    eng: Box<dyn Engine>,
    centre: f64,
    samples: u64,
    win: Vec<f32>,
    pow: Vec<f32>,
    win_n: usize,
    evals: u32,
    cand: f64,
    stable: u32,
    fft: FftC,
    fb: Vec<Complex32>,
    hann: Vec<f32>,
    recent: String,
    text: String,
    chars: u64,
    last_call: String,
    hell_cols: VecDeque<u8>,
    hell_total: u64,
    hell_dirty: bool,
    hell_emit_at: u64,
    pics: u64,
    pic_emit_at: u64,
    decodes: u64,
    level: f32,
}

#[cfg(test)]
mod tests;

mod receiver;
