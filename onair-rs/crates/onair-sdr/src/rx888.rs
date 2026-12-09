// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RX888 MkII over USB (port of `core/src/source/source_rx888.cpp` and
//! `rx888_usb.h`). The radio is a Cypress FX3 with the SDDC firmware; the
//! protocol is that of the MIT-licensed SDDC_Driver (ik1xpv's ExtIO_sddc /
//! libsddc). NOT tested on a real radio: the tests use a fake FX3.
//!
//! - The FX3 has no firmware of its own. It shows as 04b4:00f3 (boot
//!   loader) until the SDDC image (`SDDC_FX3.img`) is written to its RAM;
//!   then it comes back as 04b4:00f1 "RX888mk2". OnAir does not ship the
//!   image: give its path with `firmware=` (or `ONAIR_RX888_FIRMWARE`).
//! - The converter sends REAL 16-bit samples at the ADC clock (64 Msps
//!   usual, 128 Msps for wide rates). HF: [`RealDdc`] shifts the wanted
//!   frequency to zero, filters and decimates. VHF (the R828D tuner): the
//!   tuner puts the channel on an IF of 4.57 MHz with the spectrum
//!   inverted, so the DDC is centred on the IF and its output conjugated.
//!
//! Arguments: `serial=`, `index=`, `firmware=` (path), `rate=`,
//! `adc=auto|64|128|exact`, `input=auto|hf|vhf`, `hfatt=` (dB),
//! `gain=` (dB), `dither=on`, `rand=on`, `pga=on`, `bias=on`, `ppm=`.

use crate::args::Args;
use crate::feed::{self, Feed, Reader, lock};
use crate::realiq::RealDdc;
use crate::usb::{Control, Found, UsbDev};
use onair_core::{Complex32, Error, Hz, Result, Source};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub const VID: u16 = 0x04b4;
pub const PID_APP: u16 = 0x00f1;
pub const PID_BOOT: u16 = 0x00f3;
pub const IDS: [(u16, u16); 2] = [(VID, PID_APP), (VID, PID_BOOT)];

/// The vendor requests of the SDDC firmware (`Interface.h`: FX3Command).
pub mod req {
    pub const START_FX3: u8 = 0xAA;
    pub const STOP_FX3: u8 = 0xAB;
    pub const TEST_FX3: u8 = 0xAC;
    pub const GPIO_FX3: u8 = 0xAD;
    pub const START_ADC: u8 = 0xB2;
    pub const TUNER_INIT: u8 = 0xB4;
    pub const TUNER_TUNE: u8 = 0xB5;
    pub const SET_ARG: u8 = 0xB6;
    pub const TUNER_STANDBY: u8 = 0xB8;
    /// The FX3 boot loader: write / read RAM, jump to the entry point.
    pub const EZUSB_RW: u8 = 0xA0;
}

/// The arguments of `SET_ARG` (wIndex).
pub mod arg {
    pub const R82XX_LNA: u16 = 1;
    pub const R82XX_VGA: u16 = 2;
    pub const DAT31: u16 = 10;
    pub const AD8340: u16 = 11;
}

pub const GPIO_DITHER: u32 = 1 << 6;
pub const GPIO_RAND: u32 = 1 << 7;
pub const GPIO_BIAS_HF: u32 = 1 << 8;
pub const GPIO_BIAS_VHF: u32 = 1 << 9;
pub const GPIO_VHF_EN: u32 = 1 << 15;
pub const GPIO_PGA_EN: u32 = 1 << 16;
/// What TEST_FX3 answers in byte 0 for an RX888 MkII.
pub const MODEL_MK2: u8 = 4;

const ADC_LOW: f64 = 64e6;
const ADC_HIGH: f64 = 128e6;
pub const ADC_RATED: f64 = 130e6;
pub const ADC_MAX: f64 = 140e6;
pub const MIN_OUT: f64 = 0.25e6;
const MAX_DECIM: usize = 4096;
const IF_HZ: f64 = 4.57e6;
const R828D_REF: u32 = 16_000_000;
const BULK_EP: u8 = 0x81;
const TRANSFER_BYTES: usize = 131_072;
const HF_MIN: f64 = 10e3;
pub const GAIN_MAX_DB: f64 = 90.0;

/// The product name of the application firmware. 04b4:00f1 is also a
/// LimeSDR-USB, so this name decides.
pub fn product_is_mk2(product: &str) -> bool {
    product.contains("RX888mk2")
}

fn word(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// None when the image has the format the FX3 boot loader takes ("CY"
/// header, normal image, sections within the file, checksum correct);
/// else what is wrong.
pub fn firmware_problem(im: &[u8]) -> Option<String> {
    if im.len() < 16 {
        return Some("the file is too short to be a firmware image".into());
    }
    if &im[..2] != b"CY" {
        return Some("it has no Cypress \"CY\" signature".into());
    }
    match im[3] {
        0xB0 => {}
        0xB1 => return Some("security binary images are not supported".into()),
        0xB2 => return Some("VID:PID images are not supported".into()),
        t => {
            return Some(format!(
                "it is not a normal firmware binary image (type {t})"
            ));
        }
    }
    let mut at = 4;
    let mut sum = 0u32;
    loop {
        if at + 8 > im.len() {
            return Some("the section list ends inside the file".into());
        }
        let len = word(im, at) as usize;
        at += 8;
        if len == 0 {
            break;
        }
        if len * 4 > im.len() - at {
            return Some("a section runs past the end of the file".into());
        }
        for i in 0..len {
            sum = sum.wrapping_add(word(im, at + i * 4));
        }
        at += len * 4;
    }
    if at + 4 > im.len() {
        return Some("the checksum is missing".into());
    }
    (word(im, at) != sum).then(|| "the checksum does not match (damaged download?)".into())
}

/// Writes the image to the RAM of an FX3 in boot loader mode (each 4 KiB
/// read back and compared) and jumps to it. The radio then leaves the bus
/// and comes back as 04b4:00f1.
pub fn load_firmware(ctl: &mut dyn Control, im: &[u8]) -> Result<()> {
    if let Some(bad) = firmware_problem(im) {
        return Err(Error::Format(format!(
            "the firmware image is not usable: {bad}"
        )));
    }
    let mut at = 4;
    let entry = loop {
        let len = word(im, at) as usize;
        let mut addr = word(im, at + 4);
        at += 8;
        if len == 0 {
            break addr;
        }
        for chunk in im[at..at + len * 4].chunks(4096) {
            let (lo, hi) = ((addr & 0xffff) as u16, (addr >> 16) as u16);
            ctl.vendor_out(req::EZUSB_RW, lo, hi, chunk).map_err(|e| {
                Error::Device(format!(
                    "the firmware could not be written to the FX3's RAM: {e}"
                ))
            })?;
            let back = ctl
                .vendor_in(req::EZUSB_RW, lo, hi, chunk.len())
                .map_err(|e| Error::Device(format!("the FX3's RAM could not be read back: {e}")))?;
            if back != chunk {
                return Err(Error::Device(
                    "the firmware read back from the FX3's RAM differs from what was written"
                        .into(),
                ));
            }
            addr = addr.wrapping_add(chunk.len() as u32);
        }
        at += len * 4;
    };
    // the radio leaves the bus as it starts: an error here is the normal case
    let _ = ctl.vendor_out(
        req::EZUSB_RW,
        (entry & 0xffff) as u16,
        (entry >> 16) as u16,
        &[],
    );
    Ok(())
}

/// The clock and the decimation for a rate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RatePlan {
    pub adc_hz: u32,
    pub decim: usize,
    pub out_hz: f64,
}

/// `want`: the rate asked for (0: 8 Msps); `mode`: "auto", "64", "128" or
/// "exact".
pub fn rate_plan(want: f64, mode: &str) -> RatePlan {
    let want = (if want > 0.0 { want } else { 8e6 }).max(MIN_OUT);
    let floor_decim =
        |adc: f64, lo: f64| (adc / want * 1.001).floor().clamp(lo, MAX_DECIM as f64) as usize;
    let (adc, decim) = match mode {
        "exact" => {
            let mut d = ((ADC_LOW / want * (1.0 - 1e-9)).ceil() as usize).max(1);
            while want * d as f64 > ADC_MAX && d > 1 {
                d -= 1;
            }
            let d = d.min(MAX_DECIM);
            (want * d as f64, d)
        }
        "64" => (ADC_LOW, floor_decim(ADC_LOW, 1.0)),
        "128" => (ADC_HIGH, floor_decim(ADC_HIGH, 1.0)),
        _ if want <= 32e6 * 1.001 => (ADC_LOW, floor_decim(ADC_LOW, 2.0)),
        _ if want <= 64e6 * 1.001 => (ADC_HIGH, floor_decim(ADC_HIGH, 2.0)),
        _ if want <= ADC_RATED / 2.0 => (want * 2.0, 2),
        _ if want <= ADC_HIGH => (ADC_HIGH, 1),
        _ => (want, 1),
    };
    let adc_hz = adc.min(ADC_MAX).round() as u32;
    RatePlan {
        adc_hz,
        decim,
        out_hz: f64::from(adc_hz) / decim as f64,
    }
}

const VHF_RF_DB: [f64; 29] = [
    0.0, 0.9, 1.4, 2.7, 3.7, 7.7, 8.7, 12.5, 14.4, 15.7, 16.6, 19.7, 20.7, 22.9, 25.4, 28.0, 29.7,
    32.8, 33.8, 36.4, 37.2, 38.6, 40.2, 42.1, 43.4, 43.9, 44.5, 48.0, 49.6,
];
const VHF_IF_DB: [f64; 16] = [
    -4.7, -2.1, 0.5, 3.5, 7.7, 11.2, 13.6, 14.9, 16.3, 19.5, 23.1, 26.5, 30.0, 33.7, 37.2, 40.8,
];
const AD8340_STEPS: i32 = 127;
const SWEET: i32 = 18;

/// The HF IF gain (AD8340) of table position `index` in dB.
pub fn hf_if_gain_db(index: i32) -> f64 {
    let i = index.clamp(0, AD8340_STEPS - 1);
    if i > SWEET {
        20.0 * (0.409 * f64::from(i - SWEET + 3)).log10()
    } else {
        20.0 * (0.059 * f64::from(i + 1)).log10()
    }
}

/// The radio settings for a gain slider value.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Gains {
    /// HF attenuator, half dB steps 0..63.
    pub dat31: u16,
    /// HF IF gain as sent: 1..19, or 0x80 | 3..111.
    pub ad8340: u16,
    pub if_index: i32,
    /// VHF R828D LNA + mixer step 0..28, VGA step 0..15.
    pub lna: u16,
    pub vga: u16,
}

fn nearest(t: &[f64], want: f64) -> usize {
    (0..t.len())
        .min_by(|&a, &b| (t[a] - want).abs().total_cmp(&(t[b] - want).abs()))
        .unwrap_or(0)
}

/// Slider (dB; below 0 the HF attenuator takes over) and the attenuator
/// setting (the least it uses) to the radio settings.
pub fn gains(slider: f64, hf_att: f64) -> Gains {
    let att = hf_att.max(if slider < 0.0 { -slider } else { 0.0 });
    let att = ((att * 2.0).round() / 2.0).clamp(0.0, 31.5);
    let s = slider.clamp(0.0, GAIN_MAX_DB);
    let target = hf_if_gain_db(0) + s;
    let if_index = (0..AD8340_STEPS)
        .min_by(|&a, &b| {
            (hf_if_gain_db(a) - target)
                .abs()
                .total_cmp(&(hf_if_gain_db(b) - target).abs())
        })
        .unwrap_or(0);
    let ad8340 = if if_index > SWEET {
        0x80 | (if_index - SWEET + 3)
    } else {
        if_index + 1
    } as u16;
    let lna = nearest(&VHF_RF_DB, s.min(VHF_RF_DB[28]));
    let vga = nearest(&VHF_IF_DB, VHF_IF_DB[0] + (s - VHF_RF_DB[28]).max(0.0));
    Gains {
        dat31: (att * 2.0).round() as u16,
        ad8340,
        if_index,
        lna: lna as u16,
        vga: vga as u16,
    }
}

/// Which input.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Input {
    Auto,
    Hf,
    Vhf,
}

/// The settings from the arguments.
#[derive(Debug, Clone)]
pub struct Config {
    pub plan: RatePlan,
    pub input: Input,
    pub hf_att: f64,
    pub gain: f64,
    pub dither: bool,
    pub rand: bool,
    pub pga: bool,
    pub bias: bool,
    pub ppm: f64,
    pub center: f64,
}

impl Config {
    pub fn from_args(a: &Args, rate: f64) -> Result<Config> {
        let input = match a.str_or("input", "auto") {
            "auto" => Input::Auto,
            "hf" => Input::Hf,
            "vhf" => Input::Vhf,
            o => return Err(Error::Format(format!("input={o}: use auto, hf or vhf"))),
        };
        Ok(Config {
            plan: rate_plan(a.num_or("rate", rate)?, a.str_or("adc", "auto")),
            input,
            hf_att: a.num_or("hfatt", 0.0)?,
            gain: a.num_or("gain", 30.0)?,
            dither: a.flag_or("dither", false)?,
            rand: a.flag_or("rand", false)?,
            pga: a.flag_or("pga", false)?,
            bias: a.flag_or("bias", false)?,
            ppm: a.num_or("ppm", 0.0)?,
            center: a.num_or("freq", 7.1e6)?,
        })
    }

    fn vhf_for(&self, f: f64) -> bool {
        match self.input {
            Input::Hf => false,
            Input::Vhf => true,
            Input::Auto => f > f64::from(self.plan.adc_hz) / 2.0,
        }
    }

    fn gpio(&self, vhf: bool) -> u32 {
        let mut w = 0;
        if self.dither {
            w |= GPIO_DITHER;
        }
        if self.rand {
            w |= GPIO_RAND;
        }
        if self.pga {
            w |= GPIO_PGA_EN;
        }
        if self.bias {
            w |= if vhf { GPIO_BIAS_VHF } else { GPIO_BIAS_HF };
        }
        if vhf {
            w |= GPIO_VHF_EN;
        }
        w
    }
}

/// The conversion state shared by the reader and the control calls.
struct Ddc {
    ddc: RealDdc,
    conj: bool,
    rand: bool,
    carry: Option<u8>,
    buf: Vec<i16>,
}

/// What the radio is set to (None: not yet).
#[derive(Default)]
struct Set {
    gpio: Option<u32>,
    vhf: Option<bool>,
    dat31: Option<u16>,
    ad8340: Option<u16>,
    lna: Option<u16>,
    vga: Option<u16>,
    tune: Option<u64>,
}

fn out(
    c: &mut dyn Control,
    request: u8,
    value: u16,
    index: u16,
    data: &[u8],
    what: &str,
) -> Result<()> {
    c.vendor_out(request, value, index, data)
        .map_err(|e| Error::Device(format!("RX888 MkII: {what} ({e})")))
}

/// The RX888 MkII as a source.
pub struct Rx888Source {
    ctl: Box<dyn Control>,
    reader: Reader,
    ddc: Arc<Mutex<Ddc>>,
    cfg: Config,
    set: Set,
    center: Hz,
    firmware: (u8, u8),
}

impl Rx888Source {
    pub fn open(args: &Args, rate: f64) -> Result<Rx888Source> {
        let cfg = Config::from_args(args, rate)?;
        let serial = args.get("serial");
        let index = args.num_or("index", 0.0)? as usize;
        let found = list();
        let mut f = crate::usb::pick(&found, serial, index, "RX888 MkII")?.clone();
        if f.pid == PID_BOOT {
            f = upload(&f, args)?;
        }
        let name = format!(
            "RX888 MkII {}",
            &f.serial[f.serial.len().saturating_sub(4)..]
        );
        let dev = UsbDev::open(&f, 0, &name)?;
        let stream = dev.bulk_in(BULK_EP, 32, TRANSFER_BYTES)?;
        Self::start(Box::new(dev), stream, name, cfg)
    }

    /// Sets up the radio behind `ctl` and starts the reader on `stream`.
    pub fn start(
        mut ctl: Box<dyn Control>,
        stream: Box<dyn feed::ByteStream>,
        name: String,
        cfg: Config,
    ) -> Result<Rx888Source> {
        let c = ctl.as_mut();
        // a stream left running by another program is stopped
        let _ = c.vendor_out(req::STOP_FX3, 0, 0, &[0]);
        let info = c
            .vendor_in(req::TEST_FX3, 0, 0, 4)
            .map_err(|e| Error::Device(format!("RX888 MkII: the radio did not answer ({e})")))?;
        let model = info.first().copied().unwrap_or(0);
        if model != MODEL_MK2 {
            return Err(Error::Unsupported(format!(
                "RX888: the radio reports SDDC model {model} (an RX888 MkII is 4): OnAir drives the RX888 MkII only"
            )));
        }
        let firmware = (
            info.get(1).copied().unwrap_or(0),
            info.get(2).copied().unwrap_or(0),
        );
        let ddc = Arc::new(Mutex::new(Ddc {
            ddc: RealDdc::default(),
            conj: false,
            rand: cfg.rand,
            carry: None,
            buf: Vec::new(),
        }));
        let p = cfg.plan;
        lock(&ddc).ddc.design(p.decim);
        let mut set = Set::default();
        // SDDC RadioHandler::Open: the HF path before START_ADC
        switch_input(c, &cfg, &mut set, false)?;
        out(
            c,
            req::START_ADC,
            0,
            0,
            &p.adc_hz.to_le_bytes(),
            "the ADC clock was refused",
        )?;
        let feed = Feed::new(name, (p.out_hz / 4.0).max(65536.0) as usize);
        let d2 = Arc::clone(&ddc);
        let conv: feed::Converter = Box::new(move |b: &[u8], o: &mut Vec<Complex32>| {
            let mut g = lock(&d2);
            let Ddc {
                ddc,
                conj,
                rand,
                carry,
                buf,
            } = &mut *g;
            buf.clear();
            let mut b = b;
            if let Some(lo) = carry.take() {
                if let Some((&hi, rest)) = b.split_first() {
                    buf.push(i16::from_le_bytes([lo, hi]));
                    b = rest;
                } else {
                    *carry = Some(lo);
                }
            }
            let pairs = b.chunks_exact(2);
            if let [lo] = pairs.remainder() {
                *carry = Some(*lo);
            }
            buf.extend(pairs.map(|p| i16::from_le_bytes([p[0], p[1]])));
            ddc.process_s16(buf, *rand, o);
            if *conj {
                o.iter_mut().for_each(|c| *c = c.conj());
            }
        });
        let reader = Reader::bytes(feed, "onair-rx888", stream, conv, Duration::from_secs(3))?;
        let mut s = Rx888Source {
            ctl,
            reader,
            ddc,
            center: cfg.center,
            cfg,
            set,
            firmware,
        };
        s.apply()?;
        out(
            s.ctl.as_mut(),
            req::START_FX3,
            0,
            0,
            &[0],
            "the stream did not start",
        )?;
        Ok(s)
    }

    /// The SDDC firmware version (major, minor).
    pub fn firmware(&self) -> (u8, u8) {
        self.firmware
    }

    /// The input, the switches, the tuning and the gains for `self.center`.
    fn apply(&mut self) -> Result<()> {
        let f = self.center.max(0.0);
        let vhf = self.cfg.vhf_for(f);
        let c = self.ctl.as_mut();
        if self.set.vhf != Some(vhf) {
            switch_input(c, &self.cfg, &mut self.set, vhf)?;
        }
        let w = self.cfg.gpio(vhf);
        if self.set.gpio != Some(w) {
            out(
                c,
                req::GPIO_FX3,
                0,
                0,
                &w.to_le_bytes(),
                "the switches could not be set",
            )?;
            self.set.gpio = Some(w);
        }
        let tune = crate::hackrf::ppm_corrected(f, self.cfg.ppm).max(0.0);
        {
            let mut d = lock(&self.ddc);
            let adc = f64::from(self.cfg.plan.adc_hz);
            d.conj = vhf;
            d.ddc
                .tune(adc, if vhf { IF_HZ } else { tune }, 1.0 / 32768.0);
        }
        if vhf {
            let hz = tune.round() as u64;
            if self.set.tune != Some(hz) {
                out(
                    c,
                    req::TUNER_TUNE,
                    0,
                    0,
                    &hz.to_le_bytes(),
                    "the tuner did not take the frequency",
                )?;
                self.set.tune = Some(hz);
            }
        }
        let g = gains(self.cfg.gain, self.cfg.hf_att);
        let mut set_arg = |a: u16, v: u16, have: &mut Option<u16>| -> Result<()> {
            if *have != Some(v) {
                out(
                    c,
                    req::SET_ARG,
                    v,
                    a,
                    &[0],
                    "a gain setting was not accepted",
                )?;
                *have = Some(v);
            }
            Ok(())
        };
        if vhf {
            set_arg(arg::R82XX_LNA, g.lna, &mut self.set.lna)?;
            set_arg(arg::R82XX_VGA, g.vga, &mut self.set.vga)?;
        } else {
            set_arg(arg::DAT31, g.dat31, &mut self.set.dat31)?;
            set_arg(arg::AD8340, g.ad8340, &mut self.set.ad8340)?;
        }
        Ok(())
    }
}

/// The HF <-> VHF switch in the order of SDDC (`RX888R2Radio::SetRFMode`).
fn switch_input(c: &mut dyn Control, cfg: &Config, set: &mut Set, vhf: bool) -> Result<()> {
    if vhf {
        out(
            c,
            req::SET_ARG,
            63,
            arg::DAT31,
            &[0],
            "VHF input: HF attenuator",
        )?;
        out(
            c,
            req::SET_ARG,
            1,
            arg::AD8340,
            &[0],
            "VHF input: HF IF gain",
        )?;
        let w = cfg.gpio(true);
        out(
            c,
            req::GPIO_FX3,
            0,
            0,
            &w.to_le_bytes(),
            "VHF input: antenna switch",
        )?;
        out(
            c,
            req::SET_ARG,
            0x83,
            arg::AD8340,
            &[0],
            "VHF input: HF VGA",
        )?;
        out(
            c,
            req::TUNER_INIT,
            0,
            0,
            &R828D_REF.to_le_bytes(),
            "VHF input: R828D reference clock",
        )?;
        *set = Set {
            gpio: Some(w),
            vhf: Some(true),
            dat31: Some(63),
            ad8340: Some(0x83),
            ..Set::default()
        };
    } else {
        // a cold radio may stall the first standby: the tuner is in standby then anyway
        if let Err(e) = c.vendor_out(req::TUNER_STANDBY, 0, 0, &[0])
            && set.vhf.is_some()
        {
            return Err(Error::Device(format!(
                "RX888 MkII: HF input: tuner standby ({e})"
            )));
        }
        let w = cfg.gpio(false);
        out(
            c,
            req::GPIO_FX3,
            0,
            0,
            &w.to_le_bytes(),
            "HF input: antenna switch",
        )?;
        *set = Set {
            gpio: Some(w),
            vhf: Some(false),
            ..Set::default()
        };
    }
    Ok(())
}

impl Drop for Rx888Source {
    fn drop(&mut self) {
        let _ = self.ctl.vendor_out(req::STOP_FX3, 0, 0, &[0]);
        self.reader.stop();
    }
}

impl Source for Rx888Source {
    fn sample_rate(&self) -> f64 {
        self.cfg.plan.out_hz
    }

    fn center_frequency(&self) -> Hz {
        self.center
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        if !(0.0..=1.75e9).contains(&f) {
            return Err(Error::Unsupported(format!(
                "RX888 MkII tunes {:.2} MHz to 1750 MHz",
                HF_MIN / 1e6
            )));
        }
        self.center = f;
        self.apply()?;
        Ok(f)
    }

    /// dB; None = 30 dB (the radio has no automatic gain).
    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        self.cfg.gain = db.map_or(30.0, f64::from);
        self.apply()
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        self.reader.feed.read(out)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn describe(&self) -> String {
        let p = self.cfg.plan;
        self.reader.feed.describe(&format!(
            "{} input, ADC {:.0} MHz / {}, firmware {}.{}",
            if self.set.vhf == Some(true) {
                "VHF"
            } else {
                "HF"
            },
            f64::from(p.adc_hz) / 1e6,
            p.decim,
            self.firmware.0,
            self.firmware.1
        ))
    }
}

/// The FX3s that are RX888 MkII radios or boot loaders. An app-mode
/// 04b4:00f1 whose name is not "RX888mk2" (a LimeSDR-USB) is left out.
pub fn list() -> Vec<Found> {
    crate::usb::find(&IDS)
        .into_iter()
        .filter(|f| f.pid == PID_BOOT || product_is_mk2(&f.product))
        .collect()
}

/// Loads the image into the boot loader `f` and waits for the radio to come
/// back as an RX888 MkII.
fn upload(f: &Found, args: &Args) -> Result<Found> {
    let path = args
        .get("firmware")
        .map(str::to_owned)
        .or_else(|| std::env::var("ONAIR_RX888_FIRMWARE").ok().filter(|p| !p.is_empty()))
        .ok_or_else(|| {
            Error::Device(
                "RX888 MkII: the radio needs its FX3 firmware (SDDC_FX3.img) each time it is plugged in; give its path with firmware=".into(),
            )
        })?;
    let image = std::fs::read(&path)
        .map_err(|e| Error::Device(format!("RX888 MkII: cannot read the firmware {path}: {e}")))?;
    let before: Vec<String> = list()
        .iter()
        .filter(|d| d.pid == PID_APP)
        .map(|d| format!("{:?}", d.info.id()))
        .collect();
    {
        let mut dev = UsbDev::open(f, 0, "RX888 MkII boot loader")?;
        load_firmware(&mut dev, &image)?;
        log::info!("RX888 MkII: firmware loaded from {path}");
    }
    let deadline = Instant::now() + Duration::from_secs(8);
    while Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(200));
        if let Some(d) = list()
            .into_iter()
            .find(|d| d.pid == PID_APP && !before.contains(&format!("{:?}", d.info.id())))
        {
            return Ok(d);
        }
    }
    Err(Error::Device(
        "RX888 MkII: the firmware was loaded but the radio did not come back in time. Unplug it, plug it in again and try once more".into(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::usb::fake::{ChanStream, Log, Req, log_of};
    use std::collections::HashMap;
    use std::sync::mpsc;

    struct FakeFx3 {
        log: Log,
        model: u8,
        ram: HashMap<u32, Vec<u8>>,
    }

    impl Control for FakeFx3 {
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
                req::TEST_FX3 => vec![self.model, 2, 1, 0],
                req::EZUSB_RW => {
                    let addr = u32::from(value) | u32::from(index) << 16;
                    self.ram.get(&addr).cloned().unwrap_or_else(|| vec![0; len])
                }
                _ => vec![],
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
            if request == req::EZUSB_RW && !data.is_empty() {
                self.ram
                    .insert(u32::from(value) | u32::from(index) << 16, data.to_vec());
            }
            Ok(())
        }
    }

    fn image(sections: &[(u32, Vec<u32>)], entry: u32) -> Vec<u8> {
        let mut v = b"CY\x1c\xb0".to_vec();
        let mut sum = 0u32;
        for (addr, words) in sections {
            v.extend((words.len() as u32).to_le_bytes());
            v.extend(addr.to_le_bytes());
            for w in words {
                v.extend(w.to_le_bytes());
                sum = sum.wrapping_add(*w);
            }
        }
        v.extend(0u32.to_le_bytes());
        v.extend(entry.to_le_bytes());
        v.extend(sum.to_le_bytes());
        v
    }

    #[test]
    fn firmware_image_and_upload() {
        let words: Vec<u32> = (0..1500).collect(); // 6000 bytes: two chunks
        let im = image(&[(0x4000_0000, words), (0x1000, vec![7])], 0x4000_1234);
        assert_eq!(firmware_problem(&im), None);
        let mut bad = im.clone();
        bad[20] ^= 1;
        assert!(firmware_problem(&bad).unwrap().contains("checksum"));
        assert!(
            firmware_problem(b"MZ0000000000000000")
                .unwrap()
                .contains("CY")
        );
        assert!(firmware_problem(&im[..30]).is_some());
        let log: Log = Default::default();
        let mut fx3 = FakeFx3 {
            log: log.clone(),
            model: 0,
            ram: HashMap::new(),
        };
        load_firmware(&mut fx3, &im).unwrap();
        let l = log_of(&log);
        let writes: Vec<_> = l.iter().filter(|r| !r.dir_in).collect();
        assert_eq!(writes.len(), 4); // 4096 + 1904 + 4 bytes, then the jump
        assert_eq!((writes[1].value, writes[1].index), (0x1000, 0x4000));
        assert_eq!(
            (writes[3].value, writes[3].index, writes[3].data.len()),
            (0x1234, 0x4000, 0)
        );
        assert_eq!(l.iter().filter(|r| r.dir_in).count(), 3);
    }

    #[test]
    fn rates_and_gains() {
        assert_eq!(
            rate_plan(8e6, "auto"),
            RatePlan {
                adc_hz: 64_000_000,
                decim: 8,
                out_hz: 8e6
            }
        );
        assert_eq!(rate_plan(0.0, "auto").decim, 8);
        assert_eq!(
            rate_plan(40e6, "auto"),
            RatePlan {
                adc_hz: 128_000_000,
                decim: 3,
                out_hz: 128e6 / 3.0
            }
        );
        assert_eq!(rate_plan(100e6, "auto").decim, 1);
        assert_eq!(rate_plan(64.5e6, "auto").adc_hz, 129_000_000);
        assert_eq!(
            rate_plan(10e6, "exact"),
            RatePlan {
                adc_hz: 70_000_000,
                decim: 7,
                out_hz: 10e6
            }
        );
        assert_eq!(rate_plan(10e6, "128").decim, 12);
        let g = gains(0.0, 0.0);
        assert_eq!((g.dat31, g.ad8340, g.lna, g.vga), (0, 1, 0, 0));
        assert_eq!(gains(-10.0, 3.0).dat31, 20);
        let g = gains(90.0, 0.0);
        assert_eq!((g.lna, g.ad8340 & 0x80), (28, 0x80));
        assert_eq!(g.if_index, 126); // the AD8340 range is about 58 dB
        assert!(product_is_mk2("RX888mk2") && !product_is_mk2("LimeSDR-USB"));
    }

    fn sine(adc: f64, f: f64, n: usize, start: usize) -> Vec<u8> {
        (start..start + n)
            .flat_map(|k| {
                (((2.0 * std::f64::consts::PI * f * k as f64 / adc).cos() * 16000.0) as i16)
                    .to_le_bytes()
            })
            .collect()
    }

    #[test]
    fn fake_radio_hf_then_vhf() {
        let log: Log = Default::default();
        let fx3 = FakeFx3 {
            log: log.clone(),
            model: MODEL_MK2,
            ram: HashMap::new(),
        };
        let (tx, rx) = mpsc::channel();
        let mut cfg =
            Config::from_args(&Args::parse("rate=2M,freq=7.1M,gain=0,bias=on"), 2e6).unwrap();
        assert_eq!(cfg.plan.decim, 32);
        cfg.center = 7.1e6;
        let mut src = Rx888Source::start(
            Box::new(fx3),
            Box::new(ChanStream(rx)),
            "RX888 MkII t".into(),
            cfg,
        )
        .unwrap();
        assert_eq!(src.firmware(), (2, 1));
        let l = log_of(&log);
        let reqs: Vec<u8> = l.iter().map(|r| r.request).collect();
        assert_eq!(
            reqs,
            [
                req::STOP_FX3,
                req::TEST_FX3,
                req::TUNER_STANDBY,
                req::GPIO_FX3,
                req::START_ADC,
                req::SET_ARG,
                req::SET_ARG,
                req::START_FX3
            ]
        );
        assert_eq!(l[4].data, 64_000_000u32.to_le_bytes());
        assert_eq!(l[3].data, GPIO_BIAS_HF.to_le_bytes());
        // a tone 100 kHz above the dial comes out at +100 kHz
        let adc = 64e6;
        let mut k = 0;
        for _ in 0..8 {
            tx.send(sine(adc, 7.2e6, 65536, k)).unwrap();
            k += 65536;
        }
        let mut got = Vec::new();
        let t = Instant::now();
        while got.len() < 12000 && t.elapsed() < Duration::from_secs(20) {
            let mut b = [Complex32::default(); 4096];
            let n = src.read(&mut b).unwrap();
            got.extend_from_slice(&b[..n]);
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(got.len() >= 12000, "{}", got.len());
        let tail = &got[2000..12000];
        let step = tail
            .windows(2)
            .map(|w| (w[1] * w[0].conj()).arg())
            .sum::<f32>()
            / (tail.len() - 1) as f32;
        let want = (2.0 * std::f64::consts::PI * 100e3 / 2e6) as f32;
        assert!((step - want).abs() < 0.01, "{step} {want}");
        let amp = tail.iter().map(|c| c.norm()).sum::<f32>() / tail.len() as f32;
        assert!((amp - 16000.0 / 32768.0).abs() < 0.02, "{amp}");
        // VHF: the input switch, the tuner, the R828D gains
        lock(&log).clear();
        src.set_center_frequency(145e6).unwrap();
        let reqs: Vec<(u8, u16, u16)> = log_of(&log)
            .iter()
            .map(|r| (r.request, r.value, r.index))
            .collect();
        assert_eq!(
            reqs,
            [
                (req::SET_ARG, 63, arg::DAT31),
                (req::SET_ARG, 1, arg::AD8340),
                (req::GPIO_FX3, 0, 0),
                (req::SET_ARG, 0x83, arg::AD8340),
                (req::TUNER_INIT, 0, 0),
                (req::TUNER_TUNE, 0, 0),
                (req::SET_ARG, 0, arg::R82XX_LNA),
                (req::SET_ARG, 0, arg::R82XX_VGA)
            ]
        );
        assert_eq!(log_of(&log)[5].data, 145_000_000u64.to_le_bytes());
        // same frequency again: nothing is sent
        lock(&log).clear();
        src.set_center_frequency(145e6).unwrap();
        assert!(log_of(&log).is_empty());
        drop(tx);
        drop(src);
        assert_eq!(log_of(&log).last().unwrap().request, req::STOP_FX3);
    }

    #[test]
    fn other_sddc_model_is_refused() {
        let fx3 = FakeFx3 {
            log: Default::default(),
            model: 3,
            ram: HashMap::new(),
        };
        let (_tx, rx) = mpsc::channel();
        let cfg = Config::from_args(&Args::parse(""), 8e6).unwrap();
        assert!(matches!(
            Rx888Source::start(Box::new(fx3), Box::new(ChanStream(rx)), "x".into(), cfg),
            Err(Error::Unsupported(_))
        ));
    }
}
