// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What a transmission sends: a [`Payload`] makes complex baseband at its own rate. The payloads here are a
//! mode's test-signal generator ([`ModePayload`], from `ModeDef::generator`), an unmodulated carrier
//! ([`Carrier`], for setting the drive), silence, and the CW station identification ([`CwId`]).
//! [`Placed`] brings a payload to the sink's rate and puts it at a frequency offset.
//! Voice and DTMF are in [`crate::voice`].

use rusty_air_sdr_core::{Complex32, Generator, ModeDef, ModeInfo};
use rusty_air_sdr_dsp::{Mixer, Resampler};
use std::f64::consts::PI;

/// A source of transmit samples.
pub trait Payload: Send {
    /// The rate of the samples that [`Payload::fill`] makes, Hz.
    fn sample_rate(&self) -> f64;
    /// Fill `out` from the start; return the count made. Fewer than `out.len()` means the payload ended
    /// (it gives 0 after that).
    fn fill(&mut self, out: &mut [Complex32]) -> usize;
    /// One line for the log and the panel.
    fn describe(&self) -> String;
}

/// The test signal of a mode, from its `ModeDef::generator`. Endless; the session or the time limit ends it.
/// The generator makes the mode's demonstration content: the matching receiver decodes it.
pub struct ModePayload {
    info: ModeInfo,
    generator: Box<dyn Generator>,
    level: f32,
}

impl ModePayload {
    /// None when the mode has no generator.
    pub fn new(def: &ModeDef) -> Option<ModePayload> {
        let g = def.generator?;
        Some(ModePayload {
            info: def.info,
            generator: g(),
            level: 1.0,
        })
    }

    /// Scale the samples (1 = as the generator makes them).
    pub fn with_level(mut self, level: f32) -> Self {
        self.level = if level.is_finite() {
            level.clamp(0.0, 4.0)
        } else {
            1.0
        };
        self
    }

    pub fn info(&self) -> &ModeInfo {
        &self.info
    }
}

impl Payload for ModePayload {
    fn sample_rate(&self) -> f64 {
        self.info.sample_rate
    }
    fn fill(&mut self, out: &mut [Complex32]) -> usize {
        self.generator.generate(out);
        if self.level != 1.0 {
            out.iter_mut().for_each(|x| *x *= self.level);
        }
        out.len()
    }
    fn describe(&self) -> String {
        format!("{} test signal", self.info.name)
    }
}

/// An unmodulated carrier at the centre (amplitude 0 ..= 1): for setting drive and SWR into a dummy load.
pub struct Carrier {
    pub rate: f64,
    pub level: f32,
}

impl Payload for Carrier {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn fill(&mut self, out: &mut [Complex32]) -> usize {
        let v = Complex32::new(
            if self.level.is_finite() {
                self.level.clamp(0.0, 1.0)
            } else {
                0.0
            },
            0.0,
        );
        out.fill(v);
        out.len()
    }
    fn describe(&self) -> String {
        "carrier".into()
    }
}

/// Silence of a set length (None: endless).
pub struct Silence {
    pub rate: f64,
    pub left: Option<u64>,
}

impl Payload for Silence {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn fill(&mut self, out: &mut [Complex32]) -> usize {
        let n = match &mut self.left {
            Some(l) => {
                let n = (*l).min(out.len() as u64) as usize;
                *l -= n as u64;
                n
            }
            None => out.len(),
        };
        out[..n].fill(Complex32::default());
        n
    }
    fn describe(&self) -> String {
        "silence".into()
    }
}

// ---- placement --------------------------------------------------------------------------------------------------

/// A payload brought to `rate` and moved by `offset_hz` (the signal sits at the sink's centre + offset).
pub struct Placed {
    src: Box<dyn Payload>,
    rate: f64,
    resampler: Option<Resampler>,
    mixer: Mixer,
    inbuf: Vec<Complex32>,
    tmp: Vec<Complex32>,
    pending: Vec<Complex32>,
    head: usize,
    src_done: bool,
    flushed: bool,
}

impl Placed {
    pub fn new(src: Box<dyn Payload>, rate: f64, offset_hz: f64) -> Placed {
        let in_rate = src.sample_rate();
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            in_rate
        };
        let resampler = ((in_rate - rate).abs() > 1e-6).then(|| Resampler::new(in_rate, rate));
        let offset = if offset_hz.is_finite() {
            offset_hz
        } else {
            0.0
        };
        Placed {
            src,
            rate,
            resampler,
            mixer: Mixer::new(rate, offset),
            inbuf: Vec::new(),
            tmp: Vec::new(),
            pending: Vec::new(),
            head: 0,
            src_done: false,
            flushed: false,
        }
    }

    /// Move the signal (phase continuous).
    pub fn set_offset(&mut self, offset_hz: f64) {
        if offset_hz.is_finite() {
            self.mixer.set_shift(offset_hz);
        }
    }

    fn refill(&mut self, want: usize) {
        let in_rate = self.src.sample_rate();
        let ratio = in_rate / self.rate;
        let n_in = ((want as f64 * ratio).ceil() as usize + 16).clamp(16, 1 << 16);
        self.inbuf.resize(n_in, Complex32::default());
        let got = if self.src_done {
            0
        } else {
            self.src.fill(&mut self.inbuf)
        };
        if got < n_in {
            self.src_done = true;
        }
        match &mut self.resampler {
            None => self.pending.extend_from_slice(&self.inbuf[..got]),
            Some(r) => {
                r.process(&self.inbuf[..got], &mut self.tmp);
                self.pending.extend_from_slice(&self.tmp);
                if self.src_done && !self.flushed {
                    // push the filter's delay out with zeros: the end of the payload is sent too
                    self.flushed = true;
                    let z = vec![Complex32::default(); (in_rate * 0.004) as usize + 512];
                    r.process(&z, &mut self.tmp);
                    self.pending.extend_from_slice(&self.tmp);
                }
            }
        }
    }
}

impl Payload for Placed {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn fill(&mut self, out: &mut [Complex32]) -> usize {
        let mut done = 0;
        while done < out.len() {
            if self.head >= self.pending.len() {
                self.pending.clear();
                self.head = 0;
                if self.src_done {
                    break;
                }
                self.refill(out.len() - done);
                continue;
            }
            let k = (self.pending.len() - self.head).min(out.len() - done);
            out[done..done + k].copy_from_slice(&self.pending[self.head..self.head + k]);
            self.head += k;
            done += k;
        }
        self.mixer.process_in_place(&mut out[..done]);
        done
    }
    fn describe(&self) -> String {
        self.src.describe()
    }
}

// ---- CW identification ------------------------------------------------------------------------------------------

/// The Morse code of a character ('.' and '-'), for the characters of a call sign and a few more.
pub fn morse(c: char) -> Option<&'static str> {
    const T: &[(char, &str)] = &[
        ('A', ".-"),
        ('B', "-..."),
        ('C', "-.-."),
        ('D', "-.."),
        ('E', "."),
        ('F', "..-."),
        ('G', "--."),
        ('H', "...."),
        ('I', ".."),
        ('J', ".---"),
        ('K', "-.-"),
        ('L', ".-.."),
        ('M', "--"),
        ('N', "-."),
        ('O', "---"),
        ('P', ".--."),
        ('Q', "--.-"),
        ('R', ".-."),
        ('S', "..."),
        ('T', "-"),
        ('U', "..-"),
        ('V', "...-"),
        ('W', ".--"),
        ('X', "-..-"),
        ('Y', "-.--"),
        ('Z', "--.."),
        ('0', "-----"),
        ('1', ".----"),
        ('2', "..---"),
        ('3', "...--"),
        ('4', "....-"),
        ('5', "....."),
        ('6', "-...."),
        ('7', "--..."),
        ('8', "---.."),
        ('9', "----."),
        ('/', "-..-."),
        ('?', "..--.."),
        ('=', "-...-"),
        ('.', ".-.-.-"),
        (',', "--..--"),
    ];
    let u = c.to_ascii_uppercase();
    T.iter().find(|p| p.0 == u).map(|p| p.1)
}

/// The keying of a text in Morse units (true = key down), with the standard spacing (1 unit inside a
/// character, 3 between characters, 7 between words). Unknown characters are left out.
pub fn morse_units(text: &str) -> Vec<bool> {
    let mut v = Vec::new();
    for (wi, word) in text.split_whitespace().enumerate() {
        if wi > 0 {
            v.extend([false; 4]); // 3 already follow the last character: 7 in all
        }
        for code in word.chars().filter_map(morse) {
            for (i, s) in code.chars().enumerate() {
                if i > 0 {
                    v.push(false);
                }
                v.extend(std::iter::repeat_n(true, if s == '-' { 3 } else { 1 }));
            }
            v.extend([false; 3]);
        }
    }
    v
}

/// The station identification in CW: "DE <call>" keyed as a carrier `tone_hz` from the centre, raised-cosine
/// edges of 5 ms, at `wpm` words per minute (PARIS: one unit is 1.2 / wpm seconds).
pub struct CwId {
    rate: f64,
    units: Vec<bool>,
    unit_len: usize,
    ramp: usize,
    pos: usize,
    total: usize,
    w: f64,
    phase: f64,
    level: f32,
    text: String,
}

impl CwId {
    pub fn new(callsign: &str, wpm: f64, rate: f64, tone_hz: f64, level: f32) -> CwId {
        let text = format!("DE {}", callsign.trim().to_ascii_uppercase());
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            48_000.0
        };
        let wpm = if wpm.is_finite() {
            wpm.clamp(5.0, 40.0)
        } else {
            20.0
        };
        let unit_len = ((1.2 / wpm) * rate).round().max(1.0) as usize;
        let mut units = morse_units(&text);
        units.extend([false; 4]);
        let total = units.len() * unit_len;
        CwId {
            rate,
            ramp: ((0.005 * rate) as usize).clamp(1, unit_len / 2 + 1),
            units,
            unit_len,
            pos: 0,
            total,
            w: 2.0 * PI * if tone_hz.is_finite() { tone_hz } else { 0.0 } / rate,
            phase: 0.0,
            level: if level.is_finite() {
                level.clamp(0.0, 1.0)
            } else {
                0.5
            },
            text,
        }
    }

    /// The length, samples.
    pub fn len(&self) -> usize {
        self.total
    }

    pub fn is_empty(&self) -> bool {
        self.total == 0
    }

    /// Start again from the beginning.
    pub fn rewind(&mut self) {
        self.pos = 0;
    }

    fn key(&self, u: isize) -> bool {
        u >= 0 && (u as usize) < self.units.len() && self.units[u as usize]
    }

    fn envelope(&self, i: usize) -> f64 {
        let u = (i / self.unit_len) as isize;
        let at = i % self.unit_len;
        let on = self.key(u);
        let r = self.ramp;
        // a rise at the start of a key-down after a key-up, a fall at the end before a key-up
        if on && !self.key(u - 1) && at < r {
            0.5 - 0.5 * (PI * (at as f64 + 0.5) / r as f64).cos()
        } else if on && !self.key(u + 1) && self.unit_len - at <= r {
            0.5 - 0.5 * (PI * ((self.unit_len - at) as f64 - 0.5) / r as f64).cos()
        } else if on {
            1.0
        } else {
            0.0
        }
    }
}

impl Payload for CwId {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn fill(&mut self, out: &mut [Complex32]) -> usize {
        let n = (self.total - self.pos).min(out.len());
        for o in out[..n].iter_mut() {
            let e = self.envelope(self.pos) as f32 * self.level;
            *o = Complex32::new(self.phase.cos() as f32 * e, self.phase.sin() as f32 * e);
            self.phase = (self.phase + self.w) % (2.0 * PI);
            self.pos += 1;
        }
        n
    }
    fn describe(&self) -> String {
        format!("CW identification \"{}\"", self.text)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn morse_timing() {
        // E = dit + 3 gap; "EE" = 1+3+1+3
        assert_eq!(morse_units("E").len(), 4);
        assert_eq!(morse_units("EE").len(), 8);
        assert_eq!(morse_units("E E").len(), 1 + 7 + 1 + 3);
        // PARIS is 50 units with the word space
        assert_eq!(morse_units("PARIS").len() + 4, 50);
        assert!(morse_units("@@").is_empty());
    }

    #[test]
    fn cw_id_length_and_level() {
        let mut id = CwId::new("ly1abc", 20.0, 8000.0, 0.0, 0.5);
        assert_eq!(id.unit_len, 480);
        let mut v = vec![Complex32::default(); id.len() + 100];
        let n = id.fill(&mut v);
        assert_eq!(n, id.len());
        assert_eq!(id.fill(&mut v), 0);
        let peak = v.iter().map(|c| c.norm()).fold(0.0f32, f32::max);
        assert!((peak - 0.5).abs() < 1e-3);
        // first element of D is a dah: key down for 3 units
        assert!(v[480 + 10].norm() > 0.49 && v[3 * 480 + 10].norm() < 1e-6);
        id.rewind();
        assert_eq!(id.fill(&mut v[..10]), 10);
    }

    #[test]
    fn placed_resamples_and_shifts() {
        struct Tone(f64, f64);
        impl Payload for Tone {
            fn sample_rate(&self) -> f64 {
                48_000.0
            }
            fn fill(&mut self, out: &mut [Complex32]) -> usize {
                let n = out.len().min(self.1 as usize);
                for o in out[..n].iter_mut() {
                    *o = Complex32::new(self.0.cos() as f32, self.0.sin() as f32);
                    self.0 += 2.0 * PI * 1000.0 / 48_000.0;
                }
                self.1 -= n as f64;
                n
            }
            fn describe(&self) -> String {
                "tone".into()
            }
        }
        let mut p = Placed::new(Box::new(Tone(0.0, 48_000.0)), 240_000.0, 50_000.0);
        let mut all = Vec::new();
        let mut buf = vec![Complex32::default(); 4096];
        loop {
            let n = p.fill(&mut buf);
            all.extend_from_slice(&buf[..n]);
            if n < buf.len() {
                break;
            }
        }
        // one second in, about one second out (plus the flushed filter tail)
        assert!(all.len() >= 240_000 && all.len() < 250_000, "{}", all.len());
        // the tone is at 51 kHz: the phase step in the middle
        let a = all[100_000];
        let b = all[100_001];
        let f = (b * a.conj()).arg() as f64 * 240_000.0 / (2.0 * PI);
        assert!((f - 51_000.0).abs() < 50.0, "{f}");
    }
}
