// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! CP16, the Chinese Radio Amateurs Club picture text: 16 carriers 10 to 20 Hz apart keyed by 16 x 16 dot
//! characters, read on a waterfall (1 to 4 s a character). Finds the carriers and the rows by itself on either
//! sideband, shows the picture (ImageOut) and reads the characters against the built-in Latin glyphs. Port of
//! core/src/cp16. Input: 12 kHz complex centred on the dial (upper sideband carriers above 0 Hz, lower below).

pub mod font;
pub mod proto;
pub mod rx;

#[cfg(test)]
mod tests;

use crate::common::{RATE, Rng, add_noise, clean, db, push_text};
use rusty_air_sdr_core::{Complex32, Decode, Generator, ImageOut, ModeId, Receiver, RxOutput, RxStatus};
use rusty_air_sdr_dsp::Resampler;
use proto::{CARRIERS, Modulator, Params};

pub const ID: ModeId = ModeId("cp16");
const CHANNEL: &str = "CP16";
const PICTURE_ROWS: usize = 17 * 48;

pub struct Cp16Receiver {
    rs: Resampler,
    y8: Vec<Complex32>,
    rx: rx::Cp16Rx,
    picture: Vec<[u8; CARRIERS]>,
    words: String,
    sure: usize,
    last_char_t: f64,
    level: f32,
    decodes: u64,
    chars: u64,
}

impl Default for Cp16Receiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Cp16Receiver {
    pub fn new() -> Cp16Receiver {
        Cp16Receiver {
            rs: Resampler::with_passband(RATE, rx::FS, 0.95),
            y8: Vec::new(),
            rx: rx::Cp16Rx::new(),
            picture: Vec::new(),
            words: String::new(),
            sure: 0,
            last_char_t: 0.0,
            level: -200.0,
            decodes: 0,
            chars: 0,
        }
    }

    fn flush_words(&mut self, out: &mut RxOutput) {
        let w = std::mem::take(&mut self.words);
        let t = w.trim();
        // a message goes out when most of its characters were read surely (the glyph match is the only check CP16 has)
        if t.chars().filter(|c| *c != ' ').count() >= 2
            && self.sure * 2 >= t.chars().filter(|c| *c != ' ').count()
        {
            out.decodes.push(
                Decode::new(ID, t.to_string())
                    .field("spacing_hz", format!("{:.2}", self.rx.comb_d))
                    .field("base_hz", format!("{:.1}", self.rx.base_hz()))
                    .field(
                        "char_sec",
                        format!("{:.2}", proto::CELL_ROWS as f64 * self.rx.period / rx::FS),
                    )
                    .field("sideband", if self.rx.lsb { "lower" } else { "upper" }),
            );
            self.decodes += 1;
        }
        self.sure = 0;
    }

    fn image(&self) -> ImageOut {
        let h = self.picture.len();
        let mut rgba = Vec::with_capacity(16 * h * 4);
        for r in &self.picture {
            for &v in r {
                let g = 255 - v;
                rgba.extend_from_slice(&[g, g, g, 255]);
            }
        }
        ImageOut {
            key: "cp16-picture".into(),
            title: "CP16 picture".into(),
            width: CARRIERS as u32,
            height: h as u32,
            rgba,
            partial: true,
        }
    }
}

impl Receiver for Cp16Receiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let x: Vec<Complex32> = iq.iter().map(|v| clean(*v)).collect();
        let p = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len() as f64;
        self.level = db(p) as f32;
        self.y8.clear();
        self.rs.process(&x, &mut self.y8);
        for v in self.y8.iter_mut() {
            *v = clean(*v);
        }
        let y8 = std::mem::take(&mut self.y8);
        // the receiver measures at fixed sample counts, so what it reads does not depend on the block size
        for c in y8.chunks(1) {
            self.rx.process(c);
            if !self.rx.picture.is_empty() {
                self.picture.append(&mut self.rx.picture);
                if self.picture.len() > PICTURE_ROWS {
                    let d = self.picture.len() - PICTURE_ROWS;
                    self.picture.drain(..d);
                }
                out.images.push(self.image());
            }
            for ch in std::mem::take(&mut self.rx.chars) {
                if ch.time_sec - self.last_char_t
                    > 3.5 * proto::CELL_ROWS as f64 * self.rx.period / rx::FS
                    && !self.words.is_empty()
                {
                    self.flush_words(out);
                    push_text(out, CHANNEL, "\n");
                } else if ch.space_before {
                    self.words.push(' ');
                    push_text(out, CHANNEL, " ");
                }
                self.last_char_t = ch.time_sec;
                self.words.push(ch.ch);
                self.sure += ch.sure as usize;
                self.chars += 1;
                push_text(out, CHANNEL, &ch.ch.to_string());
            }
            self.rx.events.clear();
        }
        self.y8 = y8;
    }
    fn status(&self) -> RxStatus {
        let r = &self.rx;
        RxStatus {
            locked: r.time_ok,
            level_db: self.level,
            snr_db: r.time_ok.then_some(r.snr_db),
            text: if r.time_ok {
                format!(
                    "CP16: 16 carriers from {:.1} Hz, {:.2} Hz apart, {:.2} s a character, {} characters",
                    r.base_hz(),
                    r.comb_d,
                    proto::CELL_ROWS as f64 * r.period / rx::FS,
                    self.chars
                )
            } else if r.comb_ok {
                format!(
                    "CP16: carriers {:.2} Hz apart, looking for the rows",
                    r.comb_d
                )
            } else {
                "searching for 16 carriers".into()
            },
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        *self = Cp16Receiver::new();
    }
}

/// CP16 test signal at 12 kHz: a text, a pause of four cells, again. SNR of one carrier in 2.5 kHz.
pub struct Cp16Gen {
    text: String,
    p: Params,
    amp: f64,
    m: Modulator,
    pause: usize,
    gap_left: usize,
    sigma: f32,
    noise: Rng,
    pub clock_ppm: f64,
}

impl Cp16Gen {
    pub fn new(text: &str, p: Params, snr_db: f64, seed: u64) -> Cp16Gen {
        let sigma = 0.05f64;
        let amp = (10f64.powf(snr_db / 10.0) * 2.0 * sigma * sigma * 2500.0 / RATE).sqrt();
        let mut g = Cp16Gen {
            text: text.to_string(),
            p,
            amp,
            m: Modulator::new(p, RATE, amp, seed as u32),
            pause: (4.0 * p.char_sec * RATE) as usize,
            gap_left: (1.0 * RATE) as usize,
            sigma: sigma as f32,
            noise: Rng::new(seed),
            clock_ppm: 0.0,
        };
        g.refill();
        g
    }
    fn refill(&mut self) {
        let mut p = self.p;
        p.char_sec *= 1.0 + self.clock_ppm * 1e-6;
        if self.m.pending() == 0 {
            self.m = Modulator::new(p, RATE, self.amp, 7);
        }
        for r in proto::message_rows(&proto::text_cells(&self.text)) {
            self.m.push(r);
        }
    }
}

impl Generator for Cp16Gen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut k = 0;
        while k < out.len() {
            if self.gap_left > 0 {
                let n = self.gap_left.min(out.len() - k);
                out[k..k + n]
                    .iter_mut()
                    .for_each(|v| *v = Complex32::default());
                self.gap_left -= n;
                k += n;
                continue;
            }
            let made = self.m.generate(&mut out[k..]);
            k += made;
            if self.m.pending() == 0 {
                self.gap_left = self.pause;
                self.refill();
            }
        }
        add_noise(out, self.sigma, &mut self.noise);
    }
}

pub const TEST_TEXT: &str = "CQ CQ DE BG1ABC";

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(Cp16Receiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(Cp16Gen::new(TEST_TEXT, Params::default(), 10.0, 1))
}
