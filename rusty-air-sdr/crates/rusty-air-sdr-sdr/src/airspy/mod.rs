// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Airspy R2 / Mini over USB without libairspy (replaces
//! `core/src/source/source_airspy.cpp`, which loaded libairspy).
//!
//! The vendor requests and the gain tables are those of the open-source
//! Airspy firmware and host library (`airspy_commands.h`, `airspy.c`,
//! BSD-3-Clause, Benjamin Vernoux and Youssef Touil); no code is copied.
//! The radio sends real 12-bit samples in 16-bit words at twice the IQ rate,
//! with the signal at a quarter of that rate; [`RealToIq`] makes IQ of them.
//!
//! Arguments: `serial=`, `index=`, `gain=` (0..21, a step of the linearity
//! table), `gainmode=sensitivity`, `lna=`, `mixer=`, `vga=` (0..15, a stage
//! by hand), `bias=on`, `ppm=`.

use crate::args::Args;
use crate::feed::{self, Feed, Reader, lock};
use crate::realiq::RealToIq;
use crate::usb::{Control, UsbDev};
use rusty_air_sdr_core::{Complex32, Error, GainStage, Hz, Result, Source};
use std::sync::{Arc, Mutex};
use std::time::Duration;

pub const IDS: [(u16, u16); 1] = [(0x1d50, 0x60a1)];

pub mod req {
    pub const RECEIVER_MODE: u8 = 1;
    pub const BOARD_ID_READ: u8 = 9;
    pub const VERSION_STRING_READ: u8 = 10;
    pub const BOARD_PARTID_SERIALNO_READ: u8 = 11;
    pub const SET_SAMPLERATE: u8 = 12;
    pub const SET_FREQ: u8 = 13;
    pub const SET_LNA_GAIN: u8 = 14;
    pub const SET_MIXER_GAIN: u8 = 15;
    pub const SET_VGA_GAIN: u8 = 16;
    pub const SET_LNA_AGC: u8 = 17;
    pub const SET_MIXER_AGC: u8 = 18;
    pub const GPIO_WRITE: u8 = 21;
    pub const GET_SAMPLERATES: u8 = 25;
    pub const SET_PACKING: u8 = 26;
}

/// GPIO port 1 pin 13 switches the antenna power.
pub const BIAS_GPIO: u16 = (1 << 5) | 13;

pub const RX_ENDPOINT: u8 = 0x81;

const GAIN_STEPS: usize = 22;
/// libairspy's linearity table (index = 21 - gain step).
const LIN_VGA: [u8; GAIN_STEPS] = [
    13, 12, 11, 11, 11, 11, 11, 10, 10, 10, 10, 10, 10, 10, 10, 10, 9, 8, 7, 6, 5, 4,
];
const LIN_MIXER: [u8; GAIN_STEPS] = [
    12, 12, 11, 9, 8, 7, 6, 6, 5, 0, 0, 1, 0, 0, 2, 2, 1, 1, 1, 1, 0, 0,
];
const LIN_LNA: [u8; GAIN_STEPS] = [
    14, 14, 14, 13, 12, 10, 9, 9, 8, 9, 8, 6, 5, 3, 1, 0, 0, 0, 0, 0, 0, 0,
];
/// libairspy's sensitivity table.
const SENS_VGA: [u8; GAIN_STEPS] = [
    13, 12, 11, 10, 9, 8, 7, 6, 5, 5, 5, 5, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4,
];
const SENS_MIXER: [u8; GAIN_STEPS] = [
    12, 12, 12, 12, 11, 10, 10, 9, 9, 8, 7, 4, 4, 4, 3, 2, 2, 1, 0, 0, 0, 0,
];
const SENS_LNA: [u8; GAIN_STEPS] = [
    14, 14, 14, 14, 14, 14, 14, 14, 14, 13, 12, 12, 9, 9, 8, 7, 6, 5, 3, 2, 1, 0,
];

/// The three stages for a gain step 0..21 (21 = most gain): (lna, mixer, vga).
pub fn stages_for(step: i32, sensitivity: bool) -> (u8, u8, u8) {
    let i = GAIN_STEPS - 1 - step.clamp(0, 21) as usize;
    if sensitivity {
        (SENS_LNA[i], SENS_MIXER[i], SENS_VGA[i])
    } else {
        (LIN_LNA[i], LIN_MIXER[i], LIN_VGA[i])
    }
}

/// The smallest listed rate that is fast enough, else the fastest; with its
/// index in the list as the radio gave it.
pub fn pick_rate(rates: &[u32], want: f64) -> Option<(usize, u32)> {
    let mut sorted: Vec<(usize, u32)> = rates
        .iter()
        .copied()
        .enumerate()
        .filter(|r| r.1 > 0)
        .collect();
    sorted.sort_by_key(|r| r.1);
    sorted
        .iter()
        .copied()
        .find(|r| f64::from(r.1) >= want * 0.999)
        .or_else(|| sorted.last().copied())
}

fn dev_err(what: &str, e: String) -> Error {
    Error::Device(format!("Airspy: {what}: {e}"))
}

/// The protocol requests.
pub mod proto {
    use super::*;

    fn one(c: &mut dyn Control, what: &str, r: u8, index: u16) -> Result<()> {
        c.vendor_in(r, 0, index, 1)
            .map(|_| ())
            .map_err(|e| dev_err(what, e))
    }

    pub fn set_receiver(c: &mut dyn Control, on: bool) -> Result<()> {
        c.vendor_out(req::RECEIVER_MODE, u16::from(on), 0, &[])
            .map_err(|e| dev_err("receiver mode", e))
    }

    pub fn version(c: &mut dyn Control) -> String {
        c.vendor_in(req::VERSION_STRING_READ, 0, 0, 127)
            .map(|v| {
                String::from_utf8_lossy(&v)
                    .trim_end_matches('\0')
                    .to_owned()
            })
            .unwrap_or_default()
    }

    pub fn samplerates(c: &mut dyn Control) -> Result<Vec<u32>> {
        let n = c
            .vendor_in(req::GET_SAMPLERATES, 0, 0, 4)
            .map_err(|e| dev_err("sample rate list", e))?;
        if n.len() < 4 {
            return Err(Error::Device("Airspy: short sample rate count".into()));
        }
        let count = u32::from_le_bytes([n[0], n[1], n[2], n[3]]).min(16) as usize;
        let v = c
            .vendor_in(req::GET_SAMPLERATES, 0, count as u16, count * 4)
            .map_err(|e| dev_err("sample rate list", e))?;
        Ok(v.chunks_exact(4)
            .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
            .collect())
    }

    pub fn set_samplerate_index(c: &mut dyn Control, index: u16) -> Result<()> {
        one(c, "set sample rate", req::SET_SAMPLERATE, index)
    }

    pub fn set_freq(c: &mut dyn Control, hz: u32) -> Result<()> {
        c.vendor_out(req::SET_FREQ, 0, 0, &hz.to_le_bytes())
            .map_err(|e| dev_err("set frequency", e))
    }

    pub fn set_stages(c: &mut dyn Control, lna: u8, mixer: u8, vga: u8) -> Result<()> {
        one(c, "mixer AGC", req::SET_MIXER_AGC, 0)?;
        one(c, "LNA AGC", req::SET_LNA_AGC, 0)?;
        one(c, "VGA gain", req::SET_VGA_GAIN, u16::from(vga.min(15)))?;
        one(
            c,
            "mixer gain",
            req::SET_MIXER_GAIN,
            u16::from(mixer.min(15)),
        )?;
        one(c, "LNA gain", req::SET_LNA_GAIN, u16::from(lna.min(14)))
    }

    /// The radio's own AGC on the LNA and the mixer.
    pub fn set_agc(c: &mut dyn Control, vga: u8) -> Result<()> {
        one(c, "VGA gain", req::SET_VGA_GAIN, u16::from(vga.min(15)))?;
        one(c, "LNA AGC", req::SET_LNA_AGC, 1)?;
        one(c, "mixer AGC", req::SET_MIXER_AGC, 1)
    }

    pub fn set_bias(c: &mut dyn Control, on: bool) -> Result<()> {
        c.vendor_out(req::GPIO_WRITE, u16::from(on), BIAS_GPIO, &[])
            .map_err(|e| dev_err("antenna power", e))
    }

    pub fn set_packing(c: &mut dyn Control, on: bool) -> Result<()> {
        one(c, "packing", req::SET_PACKING, u16::from(on))
    }
}

/// Gain of the Airspy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AirspyGain {
    /// The radio's AGC (LNA and mixer), VGA 5.
    Auto,
    /// A step 0..21 of a table.
    Step { step: i32, sensitivity: bool },
    /// The stages by hand.
    Stages { lna: u8, mixer: u8, vga: u8 },
}

fn apply_gain(c: &mut dyn Control, g: AirspyGain) -> Result<()> {
    match g {
        AirspyGain::Auto => proto::set_agc(c, 5),
        AirspyGain::Step { step, sensitivity } => {
            let (l, m, v) = stages_for(step, sensitivity);
            proto::set_stages(c, l, m, v)
        }
        AirspyGain::Stages { lna, mixer, vga } => proto::set_stages(c, lna, mixer, vga),
    }
}

/// Settings read from the arguments.
#[derive(Debug, Clone, PartialEq)]
pub struct AirspyConfig {
    pub rate: f64,
    pub center: Hz,
    pub gain: AirspyGain,
    pub bias: bool,
    pub ppm: f64,
}

impl AirspyConfig {
    pub fn from_args(a: &Args, rate: f64) -> Result<AirspyConfig> {
        let sensitivity = a
            .str_or("gainmode", "linearity")
            .eq_ignore_ascii_case("sensitivity");
        let stage =
            |k: &str| -> Result<Option<u8>> { Ok(a.num(k)?.map(|v| v.clamp(0.0, 15.0) as u8)) };
        let gain = match (
            a.num("gain")?,
            stage("lna")?,
            stage("mixer")?,
            stage("vga")?,
        ) {
            (_, l @ Some(_), m, v) | (_, l, m @ Some(_), v) | (_, l, m, v @ Some(_)) => {
                AirspyGain::Stages {
                    lna: l.unwrap_or(8),
                    mixer: m.unwrap_or(8),
                    vga: v.unwrap_or(8),
                }
            }
            (Some(g), None, None, None) => AirspyGain::Step {
                step: g.round() as i32,
                sensitivity,
            },
            (None, None, None, None) => AirspyGain::Auto,
        };
        Ok(AirspyConfig {
            rate: a.num_or("rate", rate)?,
            center: a.num_or("freq", 100e6)?,
            gain,
            bias: a.flag_or("bias", false)?,
            ppm: a.num_or("ppm", 0.0)?,
        })
    }
}

fn freq_word(hz: f64, ppm: f64) -> u32 {
    let f = crate::hackrf::ppm_corrected(hz, ppm);
    if f.is_finite() {
        f.round().clamp(0.0, 4.29e9) as u32
    } else {
        0
    }
}

/// 12-bit real samples in little-endian 16-bit words to IQ at half the rate.
pub fn real12_converter() -> feed::Converter {
    let mut conv = RealToIq::new();
    let mut carry: Option<u8> = None;
    let mut real = Vec::new();
    Box::new(move |b: &[u8], out: &mut Vec<Complex32>| {
        real.clear();
        let mut b = b;
        if let Some(c) = carry.take() {
            match b.split_first() {
                Some((&h, rest)) => {
                    real.push((f32::from(u16::from_le_bytes([c, h]) & 0x0fff) - 2048.0) / 2048.0);
                    b = rest;
                }
                None => {
                    carry = Some(c);
                    return;
                }
            }
        }
        let even = b.len() & !1;
        real.extend(
            b[..even]
                .chunks_exact(2)
                .map(|p| (f32::from(u16::from_le_bytes([p[0], p[1]]) & 0x0fff) - 2048.0) / 2048.0),
        );
        if even < b.len() {
            carry = Some(b[even]);
        }
        conv.process(&real, out);
    })
}

type SharedCtl = Arc<Mutex<Box<dyn Control>>>;

/// An Airspy R2 or Mini receiving.
pub struct AirspySource {
    ctl: SharedCtl,
    reader: Reader,
    cfg: AirspyConfig,
    rate: f64,
    center: Hz,
    model: String,
    bias_on: bool,
}

impl AirspySource {
    pub fn open(args: &Args, rate: f64) -> Result<AirspySource> {
        let cfg = AirspyConfig::from_args(args, rate)?;
        let found = crate::usb::find(&IDS);
        let f = crate::usb::pick(
            &found,
            args.get("serial"),
            args.num_or("index", 0.0)? as usize,
            "Airspy",
        )?;
        let sn = f.serial.trim_start_matches("AIRSPY SN:");
        let name = format!("Airspy {}", &sn[sn.len().saturating_sub(4)..]);
        let dev = UsbDev::open(f, 0, &name)?;
        let stream = dev.bulk_in(RX_ENDPOINT, 8, 262_144)?;
        Self::start(Box::new(dev), stream, name, cfg)
    }

    pub fn start(
        mut ctl: Box<dyn Control>,
        stream: Box<dyn feed::ByteStream>,
        name: String,
        cfg: AirspyConfig,
    ) -> Result<AirspySource> {
        let c = ctl.as_mut();
        let version = proto::version(c);
        let model = if version.to_ascii_uppercase().contains("MINI") {
            "Mini"
        } else {
            "R2"
        };
        let rates = proto::samplerates(c)?;
        // the radio lists the IQ rates (10 / 2.5 Msps on an R2, 6 / 3 Msps on a Mini)
        let (idx, r) = pick_rate(&rates, cfg.rate)
            .ok_or_else(|| Error::Device("Airspy: the radio lists no sample rates".into()))?;
        let _ = proto::set_receiver(c, false);
        proto::set_samplerate_index(c, idx as u16)?;
        // unpacked transfers (packing is a quarter less USB traffic but not ported)
        let _ = proto::set_packing(c, false);
        proto::set_freq(c, freq_word(cfg.center, cfg.ppm))?;
        apply_gain(c, cfg.gain)?;
        if cfg.bias {
            proto::set_bias(c, true)?;
        }
        if let Err(e) = proto::set_receiver(c, true) {
            if cfg.bias {
                let _ = proto::set_bias(c, false);
            }
            return Err(e);
        }
        let name = name.replacen("Airspy", &format!("Airspy {model}"), 1);
        let feed = Feed::new(name, feed::DEFAULT_QUEUE);
        let reader = Reader::bytes(
            feed,
            "rusty-air-sdr-airspy",
            stream,
            real12_converter(),
            Duration::from_secs(3),
        )?;
        Ok(AirspySource {
            ctl: Arc::new(Mutex::new(ctl)),
            reader,
            rate: f64::from(r),
            center: cfg.center,
            bias_on: cfg.bias,
            cfg,
            model: model.to_owned(),
        })
    }

    /// "R2" or "Mini".
    pub fn model(&self) -> &str {
        &self.model
    }

    pub fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        proto::set_bias(lock(&self.ctl).as_mut(), on)?;
        self.bias_on = on;
        Ok(())
    }

    pub fn set_airspy_gain(&mut self, g: AirspyGain) -> Result<()> {
        apply_gain(lock(&self.ctl).as_mut(), g)?;
        self.cfg.gain = g;
        Ok(())
    }

    pub fn dropped_samples(&self) -> u64 {
        self.reader.feed.queue.dropped()
    }
}

impl Source for AirspySource {
    fn sample_rate(&self) -> f64 {
        self.rate
    }

    fn center_frequency(&self) -> Hz {
        self.center
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        proto::set_freq(lock(&self.ctl).as_mut(), freq_word(f, self.cfg.ppm))?;
        self.center = if self.cfg.ppm == 0.0 {
            f64::from(freq_word(f, 0.0))
        } else {
            f
        };
        Ok(self.center)
    }

    /// `db` is a step 0..21 of the linearity table; None = the radio's AGC.
    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        let g = match db {
            None => AirspyGain::Auto,
            Some(d) => AirspyGain::Step {
                step: if d.is_finite() { d.round() as i32 } else { 0 },
                sensitivity: false,
            },
        };
        self.set_airspy_gain(g)
    }

    fn gain_stages(&self) -> Vec<GainStage> {
        self.stages()
    }

    fn set_gain_stage(&mut self, key: &str, value: f32) -> Result<()> {
        self.set_stage(key, value)
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        self.reader.feed.read(out)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn describe(&self) -> String {
        let g = match self.cfg.gain {
            AirspyGain::Auto => "AGC".to_owned(),
            AirspyGain::Step { step, sensitivity } => {
                format!(
                    "gain {step} ({})",
                    if sensitivity {
                        "sensitivity"
                    } else {
                        "linearity"
                    }
                )
            }
            AirspyGain::Stages { lna, mixer, vga } => format!("LNA {lna} mixer {mixer} VGA {vga}"),
        };
        self.reader
            .feed
            .describe(&format!("{} Msps, {g}", self.rate / 1e6))
    }
}

impl Drop for AirspySource {
    fn drop(&mut self) {
        self.reader.stop();
        let mut c = lock(&self.ctl);
        let _ = proto::set_receiver(c.as_mut(), false);
        if self.bias_on {
            let _ = proto::set_bias(c.as_mut(), false);
        }
    }
}

mod stages;

#[cfg(test)]
mod tests;
