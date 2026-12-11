// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF weather fax (radiofax, ITU-T T.3 / WMO No. 386): charts sent as frequency modulated audio on upper sideband,
//! black 1500 Hz, white 2300 Hz. Start tone (300 Hz for IOC 576, 675 Hz for IOC 288), phasing lines lock the line
//! start, the line rate (60 .. 240 lpm) and the slant; the picture is drawn line by line; the stop tone (450 Hz) ends
//! it. A picture joined without start tone and phasing is found by its line structure. Port of the weather fax part
//! of core/src/marine (marine_fax.cpp, marine_dsp.cpp FaxAudio, marine_rx.cpp, marine_wefax_stations.cpp).
//!
//! Input: 48 kHz complex; the tuned frequency is the USB dial (the assigned carrier minus 1.9 kHz), so the fax
//! tones lie at +300 .. +2300 Hz.

pub mod fax;
pub mod stations;

#[cfg(test)]
mod tests;

use crate::util::{Rng, db, sigma_for};
use fax::{FaxAudioSource, FaxDecoder};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, Hz, ImageOut, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus,
};
use rusty_air_sdr_dsp::{ComplexTapFir, FirDecimator};

pub const ID: ModeId = ModeId("weather_fax");
pub const RATE: f64 = 48_000.0;
const AUDIO_RATE: f64 = 12_000.0;
const LPMS: &[&str] = &["auto", "60", "90", "100", "120", "180", "240"];
const IOCS: &[&str] = &["auto", "576", "288"];
/// Seconds of signal between two pictures sent while one is being received.
const IMAGE_EVERY: f64 = 2.0;

const STATE_NAMES: [&str; 4] = [
    "waiting for the start tone",
    "phasing",
    "receiving",
    "stopped",
];

pub struct WefaxReceiver {
    dec4: FirDecimator<Complex32>,
    usb: ComplexTapFir,
    base: Vec<Complex32>,
    audio: Vec<f32>,
    env: f32,
    fax: FaxDecoder,
    dial: Hz,
    level: f32,
    samples: u64,
    last_image: u64,
    sent_seq: u64,
    prev_state: i32,
    pictures: u64,
    // the settings as text, for params()
    lpm: usize,
    ioc: usize,
}

impl Default for WefaxReceiver {
    fn default() -> Self {
        Self::new()
    }
}

/// Grey (0 black .. 255 white) to RGBA.
pub fn grey_rgba(pix: &[u8]) -> Vec<u8> {
    let mut v = Vec::with_capacity(pix.len() * 4);
    for &p in pix {
        v.extend_from_slice(&[p, p, p, 255]);
    }
    v
}

impl WefaxReceiver {
    pub fn new() -> WefaxReceiver {
        // the upper sideband 50 .. 3950 Hz (the 300 Hz start tone and the 450 Hz stop tone must pass)
        let taps = rusty_air_sdr_dsp::fir::complex_bandpass_taps(
            50.0 / AUDIO_RATE as f32,
            3950.0 / AUDIO_RATE as f32,
            0.02,
        );
        WefaxReceiver {
            dec4: FirDecimator::new(4, 0.8),
            usb: ComplexTapFir::new(taps),
            base: Vec::new(),
            audio: Vec::new(),
            env: 0.0,
            fax: FaxDecoder::new(AUDIO_RATE),
            dial: 0.0,
            level: -200.0,
            samples: 0,
            last_image: 0,
            sent_seq: 0,
            prev_state: 0,
            pictures: 0,
            lpm: 0,
            ioc: 0,
        }
    }

    /// The decoder (for tests and the UI: status, the picture).
    pub fn decoder(&self) -> &FaxDecoder {
        &self.fax
    }

    fn image(&self, partial: bool) -> ImageOut {
        let f = &self.fax;
        ImageOut {
            key: "wefax".into(),
            title: format!(
                "Weather fax, IOC {}, {} lpm, {} lines{}",
                f.st.ioc,
                f.st.lpm,
                f.height,
                if partial { " (receiving)" } else { "" }
            ),
            width: f.width as u32,
            height: f.height as u32,
            rgba: grey_rgba(&f.pix[..(f.width * f.height).min(f.pix.len())]),
            partial,
        }
    }

    fn picture_done(&mut self, out: &mut RxOutput) {
        let f = &self.fax;
        if f.height == 0 {
            return;
        }
        self.pictures += 1;
        let mut d = Decode::new(
            ID,
            format!(
                "Weather fax chart: {} lines, IOC {}, {} lpm",
                f.height, f.st.ioc, f.st.lpm
            ),
        )
        .field("lines", f.height)
        .field("width", f.width)
        .field("ioc", f.st.ioc)
        .field("lpm", f.st.lpm)
        .field("slant_ppm", format!("{:.1}", f.st.slant_ppm))
        .field("phasing_lines", f.st.phasing_lines)
        .field("black_hz", format!("{:.0}", f.st.black_hz))
        .field("snr_db", format!("{:.1}", f.st.snr_db));
        if let Some((s, c)) = stations::station_at(self.dial) {
            d = d.field(
                "station",
                format!("{} {} ({}), {} kHz", s.callsign, s.name, s.country, c),
            );
        }
        out.decodes.push(d);
        out.images.push(self.image(false));
        self.sent_seq = self.fax.seq;
    }

    fn set_lpm(&mut self, i: usize) {
        self.lpm = i;
        self.fax.lpm_set = if i == 0 {
            0
        } else {
            LPMS[i].parse().unwrap_or(0)
        };
    }
    fn set_ioc(&mut self, i: usize) {
        self.ioc = i;
        self.fax.ioc_set = if i == 0 {
            0
        } else {
            IOCS[i].parse().unwrap_or(0)
        };
    }
}

fn pick(list: &[&str], value: &str) -> Result<usize> {
    list.iter()
        .position(|b| *b == value)
        .ok_or_else(|| Error::Format(format!("\"{value}\": not one of the choices")))
}

impl Receiver for WefaxReceiver {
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
        self.samples += x.len() as u64;
        self.dec4.process(&x, &mut self.base);
        self.usb.process_in_place(&mut self.base);
        // real USB audio with a slow AGC (fast attack, slow release), as the C++ FaxAudio
        self.audio.clear();
        for v in &self.base {
            let mag = v.norm();
            self.env += if mag > self.env { 0.01 } else { 0.00005 } * (mag - self.env);
            let a = v.re * 0.5 / (self.env + 1e-9);
            self.audio.push(if a.is_finite() { a } else { 0.0 });
        }
        // feed in pieces so a picture that ends inside this block is seen before the next one starts
        let audio = std::mem::take(&mut self.audio);
        for chunk in audio.chunks(600) {
            self.fax.push(chunk);
            let s = self.fax.st.state;
            if self.prev_state == 2 && s != 2 {
                self.picture_done(out);
            }
            self.prev_state = s;
        }
        self.audio = audio;
        let every = (IMAGE_EVERY * RATE) as u64;
        if self.fax.st.state == 2
            && self.fax.seq != self.sent_seq
            && self.fax.height > 0
            && self.samples - self.last_image >= every
        {
            self.last_image = self.samples;
            self.sent_seq = self.fax.seq;
            out.images.push(self.image(true));
        }
    }

    fn status(&self) -> RxStatus {
        let st = &self.fax.st;
        let state = STATE_NAMES.get(st.state as usize).copied().unwrap_or("?");
        let mut text = format!("{state}; IOC {}, {} lpm", st.ioc, st.lpm);
        if st.state == 1 {
            text += &format!(", {} phasing lines", st.phasing_lines);
        }
        if st.state >= 2 {
            text += &format!(", {} lines, slant {:+.1} ppm", st.lines, st.slant_ppm);
        }
        if st.state >= 1 {
            text += &format!(", black at {:.0} Hz", st.black_hz);
        }
        text += &format!("; {} charts", self.pictures);
        RxStatus {
            locked: st.state == 1 || st.state == 2,
            level_db: self.level,
            snr_db: (st.snr_db != 0.0).then_some(st.snr_db as f32),
            text,
            decodes: self.pictures,
        }
    }

    fn reset(&mut self) {
        let (lpm, ioc, dial) = (self.lpm, self.ioc, self.dial);
        let (slant, auto, nf) = (
            self.fax.slant_ppm(),
            self.fax.auto_slant,
            self.fax.noise_filter,
        );
        let pictures = self.pictures;
        *self = WefaxReceiver::new();
        self.set_lpm(lpm);
        self.set_ioc(ioc);
        self.dial = dial;
        self.fax.set_slant_ppm(slant);
        self.fax.auto_slant = auto;
        self.fax.noise_filter = nf;
        self.fax.reset();
        self.pictures = pictures;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice("lpm", "Lines per minute", LPMS[self.lpm], LPMS),
            Param::choice("ioc", "Index of cooperation", IOCS[self.ioc], IOCS),
            Param::float(
                "slant",
                "Slant trim, ppm",
                self.fax.slant_ppm(),
                -2000.0,
                2000.0,
            ),
            Param::bool("auto_slant", "Slant from the phasing", self.fax.auto_slant),
            Param::bool(
                "noise_filter",
                "Noise filter for weak signals",
                self.fax.noise_filter,
            ),
            Param::bool("start_now", "Start a picture now", false),
            Param::bool("stop_now", "End the picture now", false),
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
            "lpm" => {
                let i = pick(LPMS, value)?;
                self.set_lpm(i);
            }
            "ioc" => {
                let i = pick(IOCS, value)?;
                self.set_ioc(i);
            }
            "slant" => {
                let v: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\": not a number")))?;
                if !v.is_finite() {
                    return Err(Error::Format("not a finite number".into()));
                }
                self.fax.set_slant_ppm(v);
            }
            "auto_slant" => self.fax.auto_slant = flag(value)?,
            "noise_filter" => self.fax.noise_filter = flag(value)?,
            "start_now" => {
                if flag(value)? {
                    self.fax.start_now();
                    self.prev_state = self.fax.st.state;
                }
            }
            "stop_now" => {
                if flag(value)? {
                    self.fax.stop_now();
                }
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        if f.is_finite() {
            self.dial = f;
        }
    }
}

// ---- test signal

/// One test transmission as complex USB baseband at 48 kHz: start tone, phasing, chart, stop tone, black.
pub fn render(ioc: i32, lpm: i32, lines: usize, timing: [f64; 4], amp: f32) -> Vec<Complex32> {
    let mut src = FaxAudioSource::new(RATE, ioc, lpm, lines, 5, timing);
    let mut v = vec![Complex32::default(); src.total_len()];
    src.generate_iq(&mut v, amp);
    v
}

/// The test signal: IOC 576, 120 lpm, a 200 line chart after 5 s of start tone and 10 s of phasing, stop tone and
/// black, 25 dB SNR in 3 kHz, repeated.
pub struct WefaxGen {
    src: FaxAudioSource,
    rng: Rng,
    sigma: f32,
    amp: f32,
}

impl Default for WefaxGen {
    fn default() -> Self {
        Self::new()
    }
}

impl WefaxGen {
    pub fn new() -> WefaxGen {
        let amp = 0.2f32;
        WefaxGen {
            src: FaxAudioSource::new(RATE, 576, 120, 200, 5, [5.0, 10.0, 5.0, 5.0]),
            rng: Rng::new(1900),
            sigma: sigma_for(f64::from(amp * amp), 25.0, 3000.0, RATE),
            amp,
        }
    }
}

impl Generator for WefaxGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.src.generate_iq(out, self.amp);
        for o in out.iter_mut() {
            *o += Complex32::new(
                self.rng.gauss() as f32 * self.sigma,
                self.rng.gauss() as f32 * self.sigma,
            );
        }
    }
}
