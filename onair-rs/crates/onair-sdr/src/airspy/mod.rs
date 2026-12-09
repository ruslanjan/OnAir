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
use onair_core::{Complex32, Error, Hz, Result, Source};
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
            "onair-airspy",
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::usb::fake::{ChanStream, Log, Req, log_of};
    use std::sync::mpsc;
    use std::time::Instant;

    struct FakeAirspy {
        log: Log,
        rates: Vec<u32>,
        version: &'static str,
    }

    impl Control for FakeAirspy {
        fn vendor_in(
            &mut self,
            request: u8,
            value: u16,
            index: u16,
            len: usize,
        ) -> std::result::Result<Vec<u8>, String> {
            lock(&self.log).push(Req {
                dir_in: true,
                request,
                value,
                index,
                data: vec![],
            });
            Ok(match request {
                req::VERSION_STRING_READ => self.version.as_bytes().to_vec(),
                req::GET_SAMPLERATES if index == 0 => {
                    (self.rates.len() as u32).to_le_bytes().to_vec()
                }
                req::GET_SAMPLERATES => self
                    .rates
                    .iter()
                    .take(index as usize)
                    .flat_map(|r| r.to_le_bytes())
                    .collect(),
                _ => vec![1; len.min(1)],
            })
        }
        fn vendor_out(
            &mut self,
            request: u8,
            value: u16,
            index: u16,
            data: &[u8],
        ) -> std::result::Result<(), String> {
            lock(&self.log).push(Req {
                dir_in: false,
                request,
                value,
                index,
                data: data.to_vec(),
            });
            Ok(())
        }
    }

    fn reqs(l: &[Req], r: u8) -> Vec<&Req> {
        l.iter().filter(|x| x.request == r).collect()
    }

    #[test]
    fn tables_and_rates() {
        assert_eq!(stages_for(21, false), (14, 12, 13));
        assert_eq!(stages_for(0, false), (0, 0, 4));
        assert_eq!(stages_for(99, true), (14, 12, 13));
        assert_eq!(stages_for(10, true), (12, 4, 5));
        assert_eq!(
            pick_rate(&[10_000_000, 2_500_000], 2.4e6),
            Some((1, 2_500_000))
        );
        assert_eq!(
            pick_rate(&[10_000_000, 2_500_000], 3e6),
            Some((0, 10_000_000))
        );
        assert_eq!(
            pick_rate(&[6_000_000, 3_000_000], 20e6),
            Some((0, 6_000_000))
        );
        assert_eq!(pick_rate(&[], 1e6), None);
        let c = AirspyConfig::from_args(&Args::parse("gain=12,gainmode=sensitivity"), 1e6).unwrap();
        assert_eq!(
            c.gain,
            AirspyGain::Step {
                step: 12,
                sensitivity: true
            }
        );
        let c = AirspyConfig::from_args(&Args::parse("lna=20,vga=3"), 1e6).unwrap();
        assert_eq!(
            c.gain,
            AirspyGain::Stages {
                lna: 15,
                mixer: 8,
                vga: 3
            }
        );
        assert_eq!(
            AirspyConfig::from_args(&Args::parse(""), 1e6).unwrap().gain,
            AirspyGain::Auto
        );
    }

    #[test]
    fn mini_setup_stream_and_shutdown() {
        let log = Log::default();
        let dev = Box::new(FakeAirspy {
            log: log.clone(),
            rates: vec![6_000_000, 3_000_000],
            version: "AirSpy MINI v1.0.0-rc10",
        });
        let (tx, rx) = mpsc::channel();
        let cfg =
            AirspyConfig::from_args(&Args::parse("gain=21,bias=on,freq=1090M"), 2.4e6).unwrap();
        let mut s =
            AirspySource::start(dev, Box::new(ChanStream(rx)), "Airspy 1234".into(), cfg).unwrap();
        assert_eq!(s.model(), "Mini");
        assert_eq!(s.sample_rate(), 3e6);
        assert!(
            s.describe()
                .starts_with("Airspy Mini 1234 (3 Msps, gain 21"),
            "{}",
            s.describe()
        );
        let l = log_of(&log);
        assert_eq!(reqs(&l, req::SET_SAMPLERATE)[0].index, 1);
        assert_eq!(
            reqs(&l, req::SET_FREQ)[0].data,
            1_090_000_000u32.to_le_bytes()
        );
        assert_eq!(reqs(&l, req::SET_LNA_GAIN)[0].index, 14);
        assert_eq!(reqs(&l, req::SET_MIXER_GAIN)[0].index, 12);
        assert_eq!(reqs(&l, req::SET_VGA_GAIN)[0].index, 13);
        let g = reqs(&l, req::GPIO_WRITE);
        assert_eq!((g[0].value, g[0].index), (1, 0x2d));
        assert_eq!(reqs(&l, req::RECEIVER_MODE).last().unwrap().value, 1);

        // a real tone at fs/4 - d of the 6 MHz ADC rate comes out at +2d of the IQ rate
        let n = 8000;
        let bytes: Vec<u8> = (0..n)
            .flat_map(|k| {
                let v = 2048.0 + 1000.0 * (2.0 * std::f64::consts::PI * 0.2 * k as f64).cos();
                (v.round() as u16).to_le_bytes()
            })
            .collect();
        for ch in bytes.chunks(1001) {
            tx.send(ch.to_vec()).unwrap();
        }
        let mut got = Vec::new();
        let mut buf = vec![Complex32::default(); 1024];
        let until = Instant::now() + Duration::from_secs(5);
        while got.len() < n / 2 && Instant::now() < until {
            let k = s.read(&mut buf).unwrap();
            got.extend_from_slice(&buf[..k]);
        }
        assert_eq!(got.len(), n / 2);
        let mut acc = Complex32::default();
        for w in got[500..].windows(2) {
            acc += w[1] * w[0].conj();
        }
        let f = acc.im.atan2(acc.re) / (2.0 * std::f32::consts::PI);
        assert!((f - 0.1).abs() < 1e-3, "{f}");

        s.set_center_frequency(137.5e6).unwrap();
        s.set_gain(None).unwrap();
        assert!(s.describe().contains("AGC"));
        drop(s);
        let l = log_of(&log);
        assert_eq!(reqs(&l, req::SET_LNA_AGC).last().unwrap().index, 1);
        assert_eq!(reqs(&l, req::RECEIVER_MODE).last().unwrap().value, 0);
        assert_eq!(reqs(&l, req::GPIO_WRITE).last().unwrap().value, 0);
    }

    #[test]
    fn r2_picks_ten_msps() {
        let log = Log::default();
        let dev = Box::new(FakeAirspy {
            log: log.clone(),
            rates: vec![10_000_000, 2_500_000],
            version: "AirSpy NOS v1.0.0",
        });
        let (_tx, rx) = mpsc::channel();
        let cfg = AirspyConfig::from_args(&Args::parse(""), 8e6).unwrap();
        let s = AirspySource::start(dev, Box::new(ChanStream(rx)), "Airspy".into(), cfg).unwrap();
        assert_eq!((s.model(), s.sample_rate()), ("R2", 10e6));
        assert_eq!(reqs(&log_of(&log), req::SET_SAMPLERATE)[0].index, 0);
        let empty = Box::new(FakeAirspy {
            log,
            rates: vec![],
            version: "",
        });
        let (_tx, rx) = mpsc::channel();
        let cfg = AirspyConfig::from_args(&Args::parse(""), 8e6).unwrap();
        assert!(
            AirspySource::start(empty, Box::new(ChanStream(rx)), "Airspy".into(), cfg).is_err()
        );
    }
}
