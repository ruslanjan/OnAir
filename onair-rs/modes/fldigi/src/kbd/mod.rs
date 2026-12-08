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
use onair_core::{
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

impl KbdReceiver {
    pub fn new(family: Family) -> Self {
        let cfg = KbdConfig::new(family);
        let hann = (0..4096)
            .map(|k| (0.5 - 0.5 * (2.0 * PI * k as f64 / 4096.0).cos()) as f32)
            .collect();
        KbdReceiver {
            cfg,
            cfg_new: true,
            front: UsbFront::new(),
            audio: Vec::new(),
            eng: make_engine(&cfg),
            centre: cfg.centre_hz,
            samples: 0,
            win: vec![0.0; 4096],
            pow: vec![0.0; 2048],
            win_n: 0,
            evals: 0,
            cand: 0.0,
            stable: 0,
            fft: FftC::new(4096),
            fb: vec![Complex32::default(); 4096],
            hann,
            recent: String::new(),
            text: String::new(),
            chars: 0,
            last_call: String::new(),
            hell_cols: VecDeque::new(),
            hell_total: 0,
            hell_dirty: false,
            hell_emit_at: 0,
            pics: 0,
            pic_emit_at: 0,
            decodes: 0,
            level: -200.0,
        }
    }

    pub fn config(&self) -> KbdConfig {
        self.cfg
    }

    fn build(&mut self) {
        let mut c = self.cfg;
        let nv = c.family.variants().len();
        if nv > 0 && c.variant >= nv {
            c.variant = c.family.default_variant();
        }
        self.eng = make_engine(&c);
        self.centre = c.centre_hz;
        self.eng.set_centre(self.centre);
        self.win_n = 0;
        self.evals = 0;
        self.stable = 0;
        self.cand = 0.0;
        self.recent.clear();
        self.pow.iter_mut().for_each(|v| *v = 0.0);
        self.cfg_new = false;
    }

    /// The strongest stretch of the audio spectrum as wide as the signal: its middle.
    fn search(&mut self) {
        let bw = self.eng.bandwidth().max(60.0);
        let bin = FS / 4096.0;
        let w = ((bw / bin) as usize).max(4);
        let lo = (250.0 / bin) as usize;
        let hi = (3450.0 / bin) as usize;
        if hi - lo <= w + 4 {
            return;
        }
        let mut run: f64 = self.pow[lo..lo + w].iter().map(|&v| v as f64).sum();
        let mut sums = Vec::with_capacity(hi - lo);
        let (mut best_i, mut best) = (lo, -1.0);
        let mut i = lo;
        while i + w <= hi {
            if i > lo {
                run += self.pow[i + w - 1] as f64 - self.pow[i - 1] as f64;
            }
            sums.push(run);
            if run > best {
                best = run;
                best_i = i;
            }
            i += 1;
        }
        let m = sums.len() / 2;
        sums.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
        let med = sums[m];
        if best.partial_cmp(&(med * 1.15)) != Some(std::cmp::Ordering::Greater) {
            self.stable = 0;
            return;
        }
        let c = (best_i as f64 + w as f64 / 2.0) * bin;
        if (c - self.cand).abs() < (bw / 16.0).max(8.0) {
            self.stable += 1;
        } else {
            self.cand = c;
            self.stable = 1;
        }
        if self.stable >= 3 && (self.cand - self.centre).abs() > (bw / 12.0).max(10.0) {
            self.centre = self.cand;
            self.eng.set_centre(self.centre);
            self.stable = 0;
        }
    }

    /// The text of a real signal is letters, digits, spaces and a little punctuation.
    fn plausible(&self) -> bool {
        if self.recent.len() < 12 {
            return false;
        }
        let good = self
            .recent
            .bytes()
            .filter(|&c| c.is_ascii_alphanumeric() || b" .,\n/-?':".contains(&c))
            .count();
        good * 10 >= self.recent.len() * 9
    }

    fn feed_audio(&mut self, x: &[f32], out: &mut RxOutput) {
        if self.cfg_new {
            self.build();
        }
        let hell_fam = self.cfg.family == Family::Hell;
        self.samples += x.len() as u64;
        let mut i = 0;
        while i < x.len() {
            let m = (x.len() - i).min(4096 - self.win_n);
            self.win[self.win_n..self.win_n + m].copy_from_slice(&x[i..i + m]);
            self.win_n += m;
            i += m;
            if self.win_n == 4096 {
                self.win_n = 0;
                for k in 0..4096 {
                    self.fb[k] = Complex32::new(self.win[k] * self.hann[k], 0.0);
                }
                self.fft.forward(&mut self.fb);
                for k in 0..2048 {
                    let p = self.fb[k].norm_sqr();
                    let p = if p.is_finite() { p } else { 0.0 };
                    self.pow[k] += (p - self.pow[k]) * 0.15;
                }
                let st = self.eng.st_ref();
                let hold = st.busy || (st.locked && (hell_fam || self.plausible()));
                if self.cfg.auto_centre && !hold {
                    self.evals += 1;
                    if self.evals >= 2 {
                        self.evals = 0;
                        self.search();
                    }
                }
            }
        }
        self.eng.feed(x);
        let fam = self.cfg.family;
        let st = self.eng.st();
        // pictures
        if st.pic_dirty || st.pic_done {
            let done = st.pic_done;
            st.pic_dirty = false;
            st.pic_done = false;
            if let Some(p) = st.pic.as_ref() {
                if done {
                    self.pics += 1;
                }
                if done || self.samples >= self.pic_emit_at {
                    self.pic_emit_at = self.samples + FS as u64 / 2;
                    out.images.push(pic_image(p, self.pics + u64::from(!done)));
                    if done {
                        self.decodes += 1;
                        out.decodes.push(
                            Decode::new(
                                fam.id(),
                                format!(
                                    "picture {}x{} {}",
                                    p.width,
                                    p.height,
                                    if p.colour { "colour" } else { "grey" }
                                ),
                            )
                            .field("width", p.width)
                            .field("height", p.height),
                        );
                    }
                }
            }
        }
        let add = std::mem::take(&mut st.out);
        let cols = std::mem::take(&mut st.hell);
        if !add.is_empty() {
            let mut s = String::new();
            for &c in &add {
                if c == 8 {
                    self.text.pop();
                    continue;
                }
                let ch = c as char;
                self.text.push(ch);
                s.push(ch);
            }
            self.chars += add.len() as u64;
            self.recent.push_str(&s);
            keep_tail(&mut self.recent, 40);
            keep_tail(&mut self.text, 8000);
            let tail_start = self.text.len().saturating_sub(160);
            let mut ts = tail_start;
            while !self.text.is_char_boundary(ts) {
                ts += 1;
            }
            let call = find_callsign(&self.text[ts..]);
            if !call.is_empty() && call != self.last_call {
                self.last_call = call.clone();
                self.decodes += 1;
                out.decodes.push(
                    Decode::new(fam.id(), format!("callsign {call}")).field("callsign", call),
                );
            }
            if !s.is_empty() {
                out.text.push(TextOut {
                    channel: "rx".into(),
                    text: s,
                });
            }
        }
        if !cols.is_empty() {
            self.hell_cols.extend(cols.iter());
            self.hell_total += (cols.len() / HELL_ROWS) as u64;
            let cap = HELL_LINE_COLS * HELL_LINES * HELL_ROWS;
            while self.hell_cols.len() > cap {
                for _ in 0..HELL_LINE_COLS * HELL_ROWS {
                    self.hell_cols.pop_front();
                }
            }
            self.hell_dirty = true;
        }
        if self.hell_dirty && self.samples >= self.hell_emit_at {
            self.hell_dirty = false;
            self.hell_emit_at = self.samples + FS as u64 / 2;
            out.images.push(self.hell_image());
        }
    }

    /// The Hell columns as lines of 300 columns, 16 pixel rows per line (14 + 2 blank), oldest line on top.
    fn hell_image(&self) -> ImageOut {
        let ncols = self.hell_cols.len() / HELL_ROWS;
        let first_line = ((self.hell_total - ncols as u64) / HELL_LINE_COLS as u64) as usize;
        let lines = (self.hell_total as usize).div_ceil(HELL_LINE_COLS).max(1) - first_line;
        let lines = lines.clamp(1, HELL_LINES + 1);
        let (w, h) = (HELL_LINE_COLS, lines * (HELL_ROWS + 2));
        let mut rgba = vec![255u8; w * h * 4];
        let start_col = self.hell_total - ncols as u64;
        for c in 0..ncols {
            let abs = start_col + c as u64;
            let line = (abs / HELL_LINE_COLS as u64) as usize;
            if line < first_line || line - first_line >= lines {
                continue;
            }
            let x = (abs % HELL_LINE_COLS as u64) as usize;
            for r in 0..HELL_ROWS {
                let v = 255 - self.hell_cols[c * HELL_ROWS + r];
                let y = (line - first_line) * (HELL_ROWS + 2) + 1 + r;
                let p = (y * w + x) * 4;
                rgba[p..p + 3].copy_from_slice(&[v, v, v]);
            }
        }
        ImageOut {
            key: "hell".into(),
            title: format!("Hellschreiber ({})", HELL_NAMES[self.cfg.variant.min(6)]),
            width: w as u32,
            height: h as u32,
            rgba,
            partial: true,
        }
    }

    pub fn text(&self) -> &str {
        &self.text
    }
}

fn pic_image(p: &KbdPicture, n: u64) -> ImageOut {
    let mut rgba = Vec::with_capacity(p.width * p.height * 4);
    for px in p.rgb.chunks_exact(3) {
        rgba.extend_from_slice(&[px[0], px[1], px[2], 255]);
    }
    ImageOut {
        key: format!("mfsk-pic-{n}"),
        title: format!("MFSK picture {} ({}x{})", n, p.width, p.height),
        width: p.width as u32,
        height: p.height as u32,
        rgba,
        partial: !p.done,
    }
}

impl Receiver for KbdReceiver {
    fn mode(&self) -> ModeId {
        self.cfg.family.id()
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut audio = std::mem::take(&mut self.audio);
        audio.clear();
        self.front.process(iq, &mut audio);
        self.level = self.front.level_peek();
        // the engines work in pieces of at most 4096 samples
        for chunk in audio.chunks(4096) {
            self.feed_audio(chunk, out);
        }
        self.audio = audio;
    }
    fn status(&self) -> RxStatus {
        let st = self.eng.st_ref();
        RxStatus {
            locked: st.locked,
            level_db: self.level,
            snr_db: Some(st.snr_db),
            text: format!(
                "{} at {:.0} Hz{}, {} chars{}",
                self.cfg.family.name(),
                self.centre,
                if st.offset_hz != 0.0 {
                    format!(" ({:+.1} Hz)", st.offset_hz)
                } else {
                    String::new()
                },
                self.chars,
                if self.last_call.is_empty() {
                    String::new()
                } else {
                    format!(", last callsign {}", self.last_call)
                }
            ),
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.front.reset();
        self.cfg_new = true;
    }
    fn params(&self) -> Vec<Param> {
        let mut v = Vec::new();
        match self.cfg.family {
            Family::Olivia | Family::Contestia => {
                v.push(Param::choice(
                    "tones",
                    "Tones",
                    &self.cfg.tones.to_string(),
                    &TONES_LIST,
                ));
                v.push(Param::choice(
                    "bandwidth",
                    "Bandwidth (Hz)",
                    &self.cfg.bandwidth.to_string(),
                    &BW_LIST,
                ));
            }
            f => v.push(Param::choice(
                "variant",
                "Mode",
                f.variants()[self.cfg.variant.min(f.variants().len() - 1)],
                f.variants(),
            )),
        }
        v.push(Param::float(
            "centre",
            "Centre (Hz)",
            self.cfg.centre_hz,
            300.0,
            3400.0,
        ));
        v.push(Param::bool(
            "auto_centre",
            "Find the signal",
            self.cfg.auto_centre,
        ));
        v
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Format(format!("\"{value}\" for {key}"));
        let fam = self.cfg.family;
        match key {
            "tones" if matches!(fam, Family::Olivia | Family::Contestia) => {
                if !TONES_LIST.contains(&value) {
                    return Err(bad());
                }
                self.cfg.tones = value.parse().map_err(|_| bad())?;
            }
            "bandwidth" if matches!(fam, Family::Olivia | Family::Contestia) => {
                if !BW_LIST.contains(&value) {
                    return Err(bad());
                }
                self.cfg.bandwidth = value.parse().map_err(|_| bad())?;
            }
            "variant" if !fam.variants().is_empty() => {
                self.cfg.variant = fam
                    .variants()
                    .iter()
                    .position(|v| *v == value)
                    .ok_or_else(bad)?;
            }
            "centre" => {
                let f: f64 = value.trim().parse().map_err(|_| bad())?;
                if !(300.0..=3400.0).contains(&f) {
                    return Err(bad());
                }
                self.cfg.centre_hz = f;
            }
            "auto_centre" => self.cfg.auto_centre = value.parse().map_err(|_| bad())?,
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        self.cfg_new = true;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
