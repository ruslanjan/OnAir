// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The IFKP station (port of the IFKP side of core/src/fsq/kbd33_station.cpp) and its test signal (kbd33_gen.cpp,
//! ifkp_gen.cpp). Running text goes to the `IFKP` text channel; each finished line goes out as one `Decode` with the
//! callsigns it holds. IFKP has no check of its own (no CRC), so a line is what the modem read.

use crate::kbd33::{self, CHUNK, Rx};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};
use rusty_air_sdr_dsp::Resampler;
use rusty_air_sdr_mode_cw::common::{Rng, add_noise, clean, db, keep_tail, push_text, sigma_for};
use rusty_air_sdr_mode_cw::cw::morse::callsigns;

pub const ID: ModeId = ModeId("ifkp");
/// Input rate: 12 kHz complex baseband (the dial at 0 Hz).
pub const RATE: f64 = 12_000.0;
const CHANNEL: &str = "IFKP";
const LINE_MAX: usize = 2000;

pub struct IfkpReceiver {
    rs: Resampler,
    y8: Vec<Complex32>,
    buf: Vec<Complex32>,
    rx: Rx,
    cur: String,
    last_ch: i32,
    chars: u64,
    level: f32,
    decodes: u64,
    calls: Vec<String>,
    text: String,
}

impl Default for IfkpReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl IfkpReceiver {
    pub fn new() -> IfkpReceiver {
        IfkpReceiver {
            rs: Resampler::with_passband(RATE, kbd33::FS, 0.95),
            y8: Vec::new(),
            buf: Vec::with_capacity(CHUNK),
            rx: Rx::new(),
            cur: String::new(),
            last_ch: 0,
            chars: 0,
            level: -200.0,
            decodes: 0,
            calls: Vec::new(),
            text: String::new(),
        }
    }

    fn speed_name(&self) -> &'static str {
        kbd33::SPEED_NAMES[self.rx.speed.clamp(0, kbd33::SPEEDS as i32 - 1) as usize]
    }

    fn close_line(&mut self, out: &mut RxOutput) {
        let line = std::mem::take(&mut self.cur);
        let line = line.trim();
        if line.is_empty() {
            return;
        }
        let calls = callsigns(line);
        for c in &calls {
            if !self.calls.contains(c) {
                self.calls.push(c.clone());
                if self.calls.len() > 50 {
                    self.calls.remove(0);
                }
            }
        }
        let mut d = Decode::new(ID, line.to_string())
            .field("text", line)
            .field("speed", self.speed_name())
            .field("tones_from_hz", format!("{:.1}", self.rx.grid_hz()))
            .field("snr_db", format!("{:.0}", self.rx.snr.max(-5.0)));
        if !calls.is_empty() {
            d = d.field("callsigns", calls.join(" "));
        }
        out.decodes.push(d);
        self.decodes += 1;
    }

    fn put_char(&mut self, ch: i32, out: &mut RxOutput) {
        self.chars += 1;
        if ch == 10 && self.last_ch == 13 {
            self.last_ch = ch;
            return;
        }
        self.last_ch = ch;
        if ch == 13 || ch == 10 || ch == 8 {
            self.close_line(out);
            if !self.text.is_empty() && !self.text.ends_with('\n') {
                self.text.push('\n');
                push_text(out, CHANNEL, "\n");
            }
            return;
        }
        let ch = if ch == 9 { 32 } else { ch };
        let u = match ch {
            32..=126 | 163 | 176 | 177 | 215 | 247 => match char::from_u32(ch as u32) {
                Some(c) => c,
                None => return,
            },
            _ => return,
        };
        self.cur.push(u);
        keep_tail(&mut self.cur, LINE_MAX);
        self.text.push(u);
        keep_tail(&mut self.text, 4000);
        push_text(out, CHANNEL, u.encode_utf8(&mut [0; 4]));
    }
}

impl Receiver for IfkpReceiver {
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
        let y8 = std::mem::take(&mut self.y8);
        for v in &y8 {
            self.buf.push(clean(*v));
            if self.buf.len() == CHUNK {
                self.rx.process(&self.buf);
                self.buf.clear();
                for (c, _) in std::mem::take(&mut self.rx.chars) {
                    self.put_char(c, out);
                }
            }
        }
        self.y8 = y8;
    }
    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.rx.locked,
            level_db: self.level,
            snr_db: self.rx.locked.then_some(self.rx.snr.max(-5.0) as f32),
            text: if self.rx.locked {
                format!(
                    "IFKP {}: {:.2} baud, tones from {:.0} Hz, AFC {:+.1} Hz, quality {:.2}, {} chars{}",
                    self.speed_name(),
                    1.0 / kbd33::sym_sec(self.rx.speed.max(0) as usize),
                    self.rx.grid_hz(),
                    self.rx.afc,
                    self.rx.ema_pf,
                    self.chars,
                    if self.calls.is_empty() {
                        String::new()
                    } else {
                        format!(", calls {}", self.calls.join(" "))
                    }
                )
            } else {
                "searching for IFKP".into()
            },
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        let req = self.rx.speed_req;
        *self = IfkpReceiver::new();
        self.rx.speed_req = req;
    }
    fn params(&self) -> Vec<Param> {
        let mut names = vec!["auto"];
        names.extend(kbd33::SPEED_NAMES);
        let cur = if self.rx.speed_req < 0 {
            "auto"
        } else {
            kbd33::SPEED_NAMES[self.rx.speed_req as usize]
        };
        vec![Param::choice("speed", "Speed", cur, &names)]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        self.rx.speed_req = kbd33::SPEED_NAMES
            .iter()
            .position(|s| *s == value)
            .map(|i| i as i32)
            .unwrap_or(-1);
        Ok(())
    }
}

/// IFKP test signal at 12 kHz: the 33 tones centred at `centre` Hz above the dial, the text repeated after a pause,
/// in white noise. Port of kbd33_gen.cpp (one signal, no fading or echo).
pub struct IfkpGen {
    pub tones: Vec<i32>,
    pub speed: usize,
    pub centre: f64,
    pub start_sec: f64,
    pub pause_sec: f64,
    pub clock_ppm: f64,
    pub drift_hz_min: f64,
    amp: f64,
    sigma: f32,
    noise: Rng,
    n: u64,
    ph: f64,
    env: f64,
}

impl IfkpGen {
    /// SNR in the 387 Hz band of the 33 tones.
    pub fn new(text: &str, speed: usize, centre: f64, snr_db: f64, seed: u64) -> IfkpGen {
        let amp = 0.1;
        IfkpGen {
            tones: kbd33::tone_sequence(text, 5, 2),
            speed,
            centre,
            start_sec: 1.0,
            pause_sec: 2.0,
            clock_ppm: 0.0,
            drift_hz_min: 0.0,
            amp,
            sigma: sigma_for(amp * amp, snr_db, kbd33::band_hz(), RATE),
            noise: Rng::new(seed),
            n: 0,
            ph: 0.0,
            env: 0.0,
        }
    }

    fn sample(&mut self) -> Complex32 {
        let t = self.n as f64 / RATE;
        self.n += 1;
        let ts = kbd33::sym_sec(self.speed) * (1.0 + self.clock_ppm * 1e-6);
        let period = self.tones.len() as f64 * ts + self.pause_sec;
        let (active, tone) = if t < self.start_sec || self.tones.is_empty() {
            (false, 0)
        } else {
            let k = (((t - self.start_sec) % period) / ts) as usize;
            match self.tones.get(k) {
                Some(&tone) => (true, tone),
                None => (false, 0),
            }
        };
        let f = self.centre + (tone - 16) as f64 * kbd33::SPACING + self.drift_hz_min * t / 60.0;
        self.ph = (self.ph + std::f64::consts::TAU * f / RATE) % std::f64::consts::TAU;
        // the transmitter ramps on and off over 5 ms instead of clicking
        let ramp = 60.0;
        self.env = if active {
            (self.env + 1.0 / ramp).min(1.0)
        } else {
            (self.env - 1.0 / ramp).max(0.0)
        };
        let g = self.amp * (0.5 - 0.5 * (std::f64::consts::PI * self.env).cos());
        Complex32::new((g * self.ph.cos()) as f32, (g * self.ph.sin()) as f32)
    }
}

impl Generator for IfkpGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.sample();
        }
        add_noise(out, self.sigma, &mut self.noise);
    }
}

/// The C++ test station (ifkp_gen.cpp): speed 1.0 at 1500 Hz, 8 dB in the band.
pub const TEST_TEXT: &str = "cq cq de LY2ABC ifkp test k\n";

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(IfkpReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(IfkpGen::new(TEST_TEXT, 1, 1500.0, 8.0, 1))
}
