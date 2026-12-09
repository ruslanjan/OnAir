// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Airspy HF+ and HF+ Discovery over USB without libairspyhf (replaces
//! `core/src/source/source_airspyhf.cpp`, which loaded libairspyhf).
//!
//! The vendor requests are those of the open-source host library
//! (`airspyhf_commands.h`, `airspyhf.c`, BSD-3-Clause, Youssef Touil and
//! Ian Gilmour); no code is copied. The radio tunes in whole kHz; some rates
//! run with a low IF (the LO a quarter of the rate above the centre). The
//! driver moves the rest (the kHz rounding, the low IF, the calibration) in
//! software with a mixer on the reader thread. Samples are signed 16-bit I/Q.
//!
//! Arguments: `serial=`, `index=`, `gain=` (0..48 dB: the attenuator in 6 dB
//! steps, the preamp in the top 6 dB), `preamp=on|off`, `agc=off|low|high`,
//! `bias=on`, `ppm=`.

use crate::args::Args;
use crate::feed::{self, Feed, Reader, lock};
use crate::usb::{Control, UsbDev};
use onair_core::{Complex32, Error, Hz, Result, Source};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

pub const IDS: [(u16, u16); 1] = [(0x03eb, 0x800c)];

pub mod req {
    pub const RECEIVER_MODE: u8 = 1;
    pub const SET_FREQ: u8 = 2;
    pub const GET_SAMPLERATES: u8 = 3;
    pub const SET_SAMPLERATE: u8 = 4;
    pub const CONFIG_READ: u8 = 5;
    pub const GET_SERIALNO_BOARDID: u8 = 7;
    pub const GET_VERSION_STRING: u8 = 9;
    pub const SET_AGC: u8 = 10;
    pub const SET_AGC_THRESHOLD: u8 = 11;
    pub const SET_ATT: u8 = 12;
    pub const SET_LNA: u8 = 13;
    pub const GET_SAMPLERATE_ARCHITECTURES: u8 = 14;
    pub const GET_BIAS_TEE_COUNT: u8 = 20;
    pub const SET_BIAS_TEE: u8 = 22;
}

/// The flash configuration holds a calibration when it starts with this word.
pub const CALIBRATION_MAGIC: u32 = 0xa5ca_71b0;
pub const RX_ENDPOINT: u8 = 0x81;
pub const GAIN_MAX_DB: f32 = 48.0;
pub const ATT_STEP_DB: f32 = 6.0;

/// The attenuator step and the preamp for a gain of `db` (0..48).
pub fn att_for(db: f32, preamp: Option<bool>) -> (u8, bool) {
    let g = if db.is_finite() {
        db.clamp(0.0, GAIN_MAX_DB)
    } else {
        0.0
    };
    let att = ((GAIN_MAX_DB - g) / ATT_STEP_DB).round() as u8;
    (att, preamp.unwrap_or(g > GAIN_MAX_DB - ATT_STEP_DB))
}

/// The tuning word in kHz and the offset (Hz) that the mixer must remove.
pub fn tuning(center: f64, ppb: i32, rate: f64, low_if: bool) -> (u32, f64) {
    let adj = center * (1.0 + f64::from(ppb) * 1e-9);
    let lo = adj + if low_if { rate / 4.0 } else { 0.0 };
    let khz = if lo.is_finite() {
        (lo / 1000.0).round().clamp(0.0, 4e6) as u32
    } else {
        0
    };
    (khz, adj - f64::from(khz) * 1000.0)
}

fn dev_err(what: &str, e: String) -> Error {
    Error::Device(format!("Airspy HF+: {what}: {e}"))
}

/// The protocol requests.
pub mod proto {
    use super::*;

    fn out(c: &mut dyn Control, what: &str, r: u8, value: u16) -> Result<()> {
        c.vendor_out(r, value, 0, &[]).map_err(|e| dev_err(what, e))
    }

    pub fn set_receiver(c: &mut dyn Control, on: bool) -> Result<()> {
        out(c, "receiver mode", req::RECEIVER_MODE, u16::from(on))
    }

    fn u32s(c: &mut dyn Control, r: u8, what: &str) -> Result<Vec<u32>> {
        let n = c.vendor_in(r, 0, 0, 4).map_err(|e| dev_err(what, e))?;
        if n.len() < 4 {
            return Err(dev_err(what, "short answer".into()));
        }
        let count = u32::from_le_bytes([n[0], n[1], n[2], n[3]]).min(32) as u16;
        let v = c
            .vendor_in(r, 0, count, usize::from(count) * 4)
            .map_err(|e| dev_err(what, e))?;
        Ok(v.chunks_exact(4)
            .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
            .collect())
    }

    pub fn samplerates(c: &mut dyn Control) -> Result<Vec<u32>> {
        u32s(c, req::GET_SAMPLERATES, "sample rate list")
    }

    /// Per rate: true for a low-IF rate. Old firmware: all zero IF.
    pub fn architectures(c: &mut dyn Control, count: usize) -> Vec<bool> {
        match c.vendor_in(req::GET_SAMPLERATE_ARCHITECTURES, 0, count as u16, count) {
            Ok(v) if v.len() == count => v.iter().map(|&b| b != 0).collect(),
            _ => vec![false; count],
        }
    }

    pub fn set_samplerate_index(c: &mut dyn Control, index: u16) -> Result<()> {
        c.vendor_in(req::SET_SAMPLERATE, 0, index, 1)
            .map(|_| ())
            .map_err(|e| dev_err("set sample rate", e))
    }

    /// The calibration in ppb stored in the radio (0 when none).
    pub fn calibration(c: &mut dyn Control) -> i32 {
        match c.vendor_in(req::CONFIG_READ, 0, 0, 256) {
            Ok(v)
                if v.len() >= 8
                    && u32::from_le_bytes([v[0], v[1], v[2], v[3]]) == CALIBRATION_MAGIC =>
            {
                i32::from_le_bytes([v[4], v[5], v[6], v[7]])
            }
            _ => 0,
        }
    }

    pub fn set_freq_khz(c: &mut dyn Control, khz: u32) -> Result<()> {
        c.vendor_out(req::SET_FREQ, 0, 0, &khz.to_be_bytes())
            .map_err(|e| dev_err("set frequency", e))
    }

    pub fn set_agc(c: &mut dyn Control, on: bool, high: bool) -> Result<()> {
        out(c, "AGC", req::SET_AGC, u16::from(on))?;
        if on {
            out(c, "AGC threshold", req::SET_AGC_THRESHOLD, u16::from(high))?;
        }
        Ok(())
    }

    pub fn set_att(c: &mut dyn Control, step: u8) -> Result<()> {
        out(c, "attenuator", req::SET_ATT, u16::from(step.min(8)))
    }

    pub fn set_lna(c: &mut dyn Control, on: bool) -> Result<()> {
        out(c, "preamp", req::SET_LNA, u16::from(on))
    }

    pub fn bias_tee_count(c: &mut dyn Control) -> i32 {
        match c.vendor_in(req::GET_BIAS_TEE_COUNT, 0, 0, 4) {
            Ok(v) if v.len() == 4 => i32::from_le_bytes([v[0], v[1], v[2], v[3]]),
            _ => 0,
        }
    }

    pub fn set_bias_tee(c: &mut dyn Control, on: bool) -> Result<()> {
        out(c, "antenna power", req::SET_BIAS_TEE, u16::from(on))
    }
}

/// Settings read from the arguments.
#[derive(Debug, Clone, PartialEq)]
pub struct HfConfig {
    pub rate: f64,
    pub center: Hz,
    pub gain: f32,
    pub preamp: Option<bool>,
    /// None: off; Some(high threshold).
    pub agc: Option<bool>,
    pub bias: bool,
    pub ppm: f64,
}

impl HfConfig {
    pub fn from_args(a: &Args, rate: f64) -> Result<HfConfig> {
        let agc = match a.str_or("agc", "off").to_ascii_lowercase().as_str() {
            "off" | "0" => None,
            "high" => Some(true),
            "low" | "on" | "1" => Some(false),
            v => return Err(Error::Format(format!("agc={v}: use off, low or high"))),
        };
        Ok(HfConfig {
            rate: a.num_or("rate", rate)?,
            center: a.num_or("freq", 7.1e6)?,
            gain: a.num_or("gain", f64::from(GAIN_MAX_DB))? as f32,
            preamp: a.flag("preamp")?,
            agc,
            bias: a.flag_or("bias", false)?,
            ppm: a.num_or("ppm", 0.0)?,
        })
    }
}

/// Signed 16-bit I/Q, then a mixer by the offset in `offset` (f64 bits, Hz).
fn mixing_converter(rate: f64, offset: Arc<AtomicU64>) -> feed::Converter {
    let mut raw = feed::cs16_converter(32768.0);
    let mut phase = 0f64;
    let mut tmp = Vec::new();
    Box::new(move |b: &[u8], out: &mut Vec<Complex32>| {
        tmp.clear();
        raw(b, &mut tmp);
        let off = f64::from_bits(offset.load(Ordering::Relaxed));
        // the signal at the wanted centre is at `off` Hz: move it to 0
        let step = -2.0 * std::f64::consts::PI * off / rate;
        out.extend(tmp.iter().map(|&s| {
            let r = s * Complex32::new(phase.cos() as f32, phase.sin() as f32);
            phase = (phase + step) % (2.0 * std::f64::consts::PI);
            r
        }));
    })
}

/// An Airspy HF+ receiving.
pub struct AirspyHfSource {
    ctl: Arc<Mutex<Box<dyn Control>>>,
    reader: Reader,
    cfg: HfConfig,
    rate: f64,
    low_if: bool,
    ppb: i32,
    center: Hz,
    offset: Arc<AtomicU64>,
    has_bias: bool,
    bias_on: bool,
}

impl AirspyHfSource {
    pub fn open(args: &Args, rate: f64) -> Result<AirspyHfSource> {
        let cfg = HfConfig::from_args(args, rate)?;
        let found = crate::usb::find(&IDS);
        let f = crate::usb::pick(
            &found,
            args.get("serial"),
            args.num_or("index", 0.0)? as usize,
            "Airspy HF+",
        )?;
        let name = format!(
            "Airspy HF+ {}",
            &f.serial[f.serial.len().saturating_sub(4)..]
        );
        let dev = UsbDev::open(f, 0, &name)?;
        let stream = dev.bulk_in(RX_ENDPOINT, 8, 65_536)?;
        Self::start(Box::new(dev), stream, name, cfg)
    }

    pub fn start(
        mut ctl: Box<dyn Control>,
        stream: Box<dyn feed::ByteStream>,
        name: String,
        cfg: HfConfig,
    ) -> Result<AirspyHfSource> {
        let c = ctl.as_mut();
        let _ = proto::set_receiver(c, false);
        let rates = proto::samplerates(c)?;
        let arch = proto::architectures(c, rates.len());
        let (idx, r) = crate::airspy::pick_rate(&rates, cfg.rate)
            .ok_or_else(|| Error::Device("Airspy HF+: the radio lists no sample rates".into()))?;
        proto::set_samplerate_index(c, idx as u16)?;
        let rate = f64::from(r);
        let low_if = arch.get(idx).copied().unwrap_or(false);
        let ppb = proto::calibration(c) - (cfg.ppm * 1000.0).round() as i32;
        let (khz, off) = tuning(cfg.center, ppb, rate, low_if);
        proto::set_freq_khz(c, khz)?;
        match cfg.agc {
            Some(high) => proto::set_agc(c, true, high)?,
            None => {
                proto::set_agc(c, false, false)?;
                let (att, pre) = att_for(cfg.gain, cfg.preamp);
                proto::set_att(c, att)?;
                proto::set_lna(c, pre)?;
            }
        }
        let has_bias = proto::bias_tee_count(c) > 0;
        let bias_on = cfg.bias && has_bias;
        if bias_on {
            proto::set_bias_tee(c, true)?;
        }
        proto::set_receiver(c, true)?;
        let offset = Arc::new(AtomicU64::new(off.to_bits()));
        let feed = Feed::new(name, feed::DEFAULT_QUEUE);
        let reader = Reader::bytes(
            feed,
            "onair-airspyhf",
            stream,
            mixing_converter(rate, Arc::clone(&offset)),
            Duration::from_secs(3),
        )?;
        Ok(AirspyHfSource {
            ctl: Arc::new(Mutex::new(ctl)),
            reader,
            center: cfg.center,
            cfg,
            rate,
            low_if,
            ppb,
            offset,
            has_bias,
            bias_on,
        })
    }

    /// True when the rate in use runs with a low IF.
    pub fn low_if(&self) -> bool {
        self.low_if
    }

    pub fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        if !self.has_bias {
            return Err(Error::Unsupported(
                "this Airspy HF+ has no antenna power".into(),
            ));
        }
        proto::set_bias_tee(lock(&self.ctl).as_mut(), on)?;
        self.bias_on = on;
        Ok(())
    }
}

impl Source for AirspyHfSource {
    fn sample_rate(&self) -> f64 {
        self.rate
    }

    fn center_frequency(&self) -> Hz {
        self.center
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        let (khz, off) = tuning(f, self.ppb, self.rate, self.low_if);
        proto::set_freq_khz(lock(&self.ctl).as_mut(), khz)?;
        self.offset.store(off.to_bits(), Ordering::Relaxed);
        self.center = f;
        Ok(f)
    }

    /// `db`: 0..48 (the attenuator); None = the radio's AGC.
    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        let mut c = lock(&self.ctl);
        match db {
            None => {
                proto::set_agc(c.as_mut(), true, false)?;
                self.cfg.agc = Some(false);
            }
            Some(db) => {
                proto::set_agc(c.as_mut(), false, false)?;
                let (att, pre) = att_for(db, self.cfg.preamp);
                proto::set_att(c.as_mut(), att)?;
                proto::set_lna(c.as_mut(), pre)?;
                self.cfg.agc = None;
                self.cfg.gain = db;
            }
        }
        Ok(())
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        self.reader.feed.read(out)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn controls(&self) -> onair_core::SourceControls {
        onair_core::SourceControls {
            bias_tee: self.has_bias,
            ppm: false,
        }
    }

    fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        AirspyHfSource::set_bias_tee(self, on)
    }

    fn describe(&self) -> String {
        let g = match self.cfg.agc {
            Some(h) => format!("AGC {}", if h { "high" } else { "low" }),
            None => format!("gain {} dB", self.cfg.gain),
        };
        self.reader.feed.describe(&format!(
            "{} kHz{}, {g}",
            self.rate / 1e3,
            if self.low_if { " low IF" } else { "" }
        ))
    }
}

impl Drop for AirspyHfSource {
    fn drop(&mut self) {
        self.reader.stop();
        let mut c = lock(&self.ctl);
        let _ = proto::set_receiver(c.as_mut(), false);
        if self.bias_on {
            let _ = proto::set_bias_tee(c.as_mut(), false);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::usb::fake::{ChanStream, Log, Req, log_of};
    use std::sync::mpsc;
    use std::time::Instant;

    struct FakeHf {
        log: Log,
        cal: i32,
    }

    const RATES: [u32; 4] = [912_000, 768_000, 384_000, 192_000];

    impl Control for FakeHf {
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
                req::GET_SAMPLERATES if index == 0 => 4u32.to_le_bytes().to_vec(),
                req::GET_SAMPLERATES => RATES.iter().flat_map(|r| r.to_le_bytes()).collect(),
                req::GET_SAMPLERATE_ARCHITECTURES => vec![0, 1, 1, 1],
                req::CONFIG_READ => {
                    let mut v = CALIBRATION_MAGIC.to_le_bytes().to_vec();
                    v.extend_from_slice(&self.cal.to_le_bytes());
                    v.resize(len, 0xff);
                    v
                }
                req::GET_BIAS_TEE_COUNT => 1i32.to_le_bytes().to_vec(),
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
    fn gain_and_tuning_words() {
        assert_eq!(att_for(48.0, None), (0, true));
        assert_eq!(att_for(42.0, None), (1, false));
        assert_eq!(att_for(0.0, Some(true)), (8, true));
        assert_eq!(att_for(f32::NAN, None), (8, false));
        assert_eq!(tuning(7_100_000.0, 0, 768e3, false), (7100, 0.0));
        let (k, off) = tuning(7_100_300.0, 0, 768e3, true);
        assert_eq!(k, 7292);
        assert!((off - (7_100_300.0 - 7_292_000.0)).abs() < 1e-6);
        let (k, _) = tuning(10e6, 1000, 192e3, false);
        assert_eq!(k, 10_000);
        assert!(HfConfig::from_args(&Args::parse("agc=sometimes"), 1e6).is_err());
    }

    #[test]
    fn setup_mixes_the_offset_and_shuts_down() {
        let log = Log::default();
        let (tx, rx) = mpsc::channel();
        let cfg = HfConfig::from_args(&Args::parse("freq=7.1003M,gain=30,bias=on"), 700e3).unwrap();
        let mut s = AirspyHfSource::start(
            Box::new(FakeHf {
                log: log.clone(),
                cal: 0,
            }),
            Box::new(ChanStream(rx)),
            "Airspy HF+ 1".into(),
            cfg,
        )
        .unwrap();
        assert_eq!(s.sample_rate(), 768e3);
        assert!(s.low_if());
        let l = log_of(&log);
        assert_eq!(reqs(&l, req::SET_SAMPLERATE)[0].index, 1);
        assert_eq!(reqs(&l, req::SET_FREQ)[0].data, 7292u32.to_be_bytes());
        assert_eq!(reqs(&l, req::SET_ATT)[0].value, 3);
        assert_eq!(reqs(&l, req::SET_LNA)[0].value, 0);
        assert_eq!(reqs(&l, req::SET_BIAS_TEE)[0].value, 1);
        // a carrier at the wanted centre: in the raw stream it is at the
        // offset; after the mixer at 0 Hz (constant phase)
        let off = 7_100_300.0 - 7_292_000.0;
        let bytes: Vec<u8> = (0..4000)
            .flat_map(|n| {
                let p = 2.0 * std::f64::consts::PI * off * n as f64 / 768e3;
                let i = (16000.0 * p.cos()) as i16;
                let q = (16000.0 * p.sin()) as i16;
                [i.to_le_bytes(), q.to_le_bytes()].concat()
            })
            .collect();
        tx.send(bytes).unwrap();
        let mut got = Vec::new();
        let mut buf = vec![Complex32::default(); 4096];
        let until = Instant::now() + Duration::from_secs(5);
        while got.len() < 4000 && Instant::now() < until {
            let k = s.read(&mut buf).unwrap();
            got.extend_from_slice(&buf[..k]);
        }
        assert_eq!(got.len(), 4000);
        for z in &got {
            assert!(
                (z.re - 16000.0 / 32768.0).abs() < 2e-3 && z.im.abs() < 2e-3,
                "{z}"
            );
        }
        s.set_center_frequency(14.074e6).unwrap();
        s.set_gain(None).unwrap();
        assert!(s.describe().contains("AGC low"));
        drop(s);
        let l = log_of(&log);
        assert_eq!(
            reqs(&l, req::SET_FREQ).last().unwrap().data,
            (14_074u32 + 192).to_be_bytes()
        );
        assert_eq!(reqs(&l, req::SET_AGC).last().unwrap().value, 1);
        assert_eq!(reqs(&l, req::RECEIVER_MODE).last().unwrap().value, 0);
        assert_eq!(reqs(&l, req::SET_BIAS_TEE).last().unwrap().value, 0);
    }

    #[test]
    fn stored_calibration_is_used() {
        let log = Log::default();
        let (_tx, rx) = mpsc::channel();
        let cfg = HfConfig::from_args(&Args::parse("freq=10M"), 912e3).unwrap();
        let s = AirspyHfSource::start(
            Box::new(FakeHf {
                log: log.clone(),
                cal: 50_000,
            }),
            Box::new(ChanStream(rx)),
            "x".into(),
            cfg,
        )
        .unwrap();
        assert!(!s.low_if());
        // 10 MHz * (1 + 50 ppm) = 10.0005 MHz -> 10001 kHz (rounded)
        assert_eq!(
            reqs(&log_of(&log), req::SET_FREQ)[0].data,
            10_001u32.to_be_bytes()
        );
    }
}
