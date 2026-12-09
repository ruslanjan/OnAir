// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Mirics MSi2500 USB bridge with the MSi001 tuner: the SDRplay RSP1, its
//! clones, and the TV sticks with the same two chips (port of
//! `core/src/source/mirics_usb.cpp` and `mirics_regs.cpp`). NOT tested on a
//! real radio: the tests use a fake bridge.
//!
//! The register meanings come from libmirisdr (Miroslav Slugen, Leif
//! Asbrink SM5BSZ, Edouard Griffiths F4EXB; GPL-2.0-or-later); none of its
//! code is copied. Every setting is vendor request 0x41, which writes one
//! 24-bit bridge register (register 9 sends the value to the tuner,
//! register 8 drives the band-switch pins). 0x43 starts the samples, 0x45
//! stops them. The samples come on bulk endpoint 0x81 (alternate setting 3)
//! in 1024-byte blocks: a 16-byte header with a 32-bit sample counter, then
//! the data. The isochronous setting is not used.
//!
//! Arguments: `serial=`, `index=`, `rate=`, `gain=` (dB, 0..102),
//! `lna=auto|on|off`, `mixer=auto|on|off`, `bbfilter=` (Hz),
//! `format=auto|14|12|10|8`, `frontend=rsp1|generic`, `ppm=`.

use crate::args::Args;
use crate::feed::{self, Feed, Reader};
use crate::usb::{Control, UsbDev};
use onair_core::{Complex32, Error, Hz, Result, Source};
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::Duration;

pub const REQ_WRITE_REG: u8 = 0x41;
pub const REQ_START: u8 = 0x43;
pub const REQ_STOP: u8 = 0x45;
pub const ENDPOINT: u8 = 0x81;
pub const ALT_BULK: u8 = 3;
pub const BLOCK: usize = 1024;
pub const MIN_RATE: f64 = 1.3e6;
pub const MAX_RATE: f64 = 12.096e6;
pub const MAX_GAIN_DB: f64 = 102.0;

/// The USB ids (libmirisdr's list without the RSP1A / RSP2).
pub const MODELS: [(u16, u16, &str, Flavour); 5] = [
    (0x1df7, 0x2500, "SDRplay RSP1", Flavour::Rsp1),
    (
        0x2040,
        0xd300,
        "Hauppauge WinTV 133559 LF",
        Flavour::Generic,
    ),
    (0x07ca, 0x8591, "AverMedia A859 Pure DVBT", Flavour::Generic),
    (0x04bb, 0x0537, "IO-DATA GV-TV100", Flavour::Generic),
    (0x0511, 0x0037, "Logitec LDT-1S310U/J", Flavour::Generic),
];

pub fn ids() -> Vec<(u16, u16)> {
    MODELS.iter().map(|m| (m.0, m.1)).collect()
}

/// One register write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Write {
    pub reg: u8,
    pub value: u32,
}

const fn w(reg: u8, value: u32) -> Write {
    Write { reg, value }
}

/// wValue and wIndex of a register write.
pub fn write_setup(x: Write) -> (u16, u16) {
    (
        (((x.value & 0xff) << 8) | u32::from(x.reg)) as u16,
        ((x.value >> 8) & 0xffff) as u16,
    )
}

/// The sample formats of the MSi2500.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    S14,
    S12,
    S10,
    S8,
}

/// (format, key, complex samples per block, fastest rate on USB 2, reg 7, code in reg 3)
const FORMATS: [(Format, &str, usize, f64, u32, u32); 4] = [
    (Format::S14, "14", 252, 6.048e6, 0x94, 0x1),
    (Format::S12, "12", 336, 8.064e6, 0x85, 0x5),
    (Format::S10, "10", 384, 9.216e6, 0xa5, 0x9),
    (Format::S8, "8", 504, 12.096e6, 0xc94, 0xd),
];

fn finfo(f: Format) -> (Format, &'static str, usize, f64, u32, u32) {
    FORMATS[f as usize]
}

/// The user's format when the rate fits it, else the finest that carries the rate.
pub fn format_for(rate: f64, wish: &str) -> Format {
    let fits = |m: f64| rate <= m * (1.0 + 1e-9);
    FORMATS
        .iter()
        .find(|x| x.1 == wish && fits(x.3))
        .or_else(|| FORMATS.iter().find(|x| fits(x.3)))
        .map_or(Format::S8, |x| x.0)
}

/// The bridge's ADC clock registers for a rate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RateRegs {
    pub reg3: u32,
    pub reg4: u32,
    pub rate_hz: f64,
}

pub fn rate_regs(rate: f64, f: Format) -> RateRegs {
    let rate = rate.clamp(MIN_RATE, MAX_RATE).round() as u64;
    let div = (4..=14u64)
        .step_by(2)
        .find(|d| rate * d * 12 >= 202_000_000)
        .unwrap_or(14);
    let vco = rate * div * 12;
    const REF: u64 = 48_000_000;
    let n = (vco / REF) as u32;
    let frac21 = ((0x20_0000 * (vco % REF)) / REF) as u32;
    RateRegs {
        reg4: frac21 & 0xfffff,
        reg3: 3
            | ((div / 2 - 1) as u32 & 7) << 2
            | ((frac21 >> 20) & 1) << 7
            | (n & 0xf) << 8
            | (finfo(f).5 & 0xf) << 12
            | 1 << 16,
        rate_hz: (f64::from(n) + f64::from(frac21) / 2_097_152.0) * REF as f64
            / (div as f64 * 12.0),
    }
}

/// Which board: the band-switch words differ.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Flavour {
    Generic,
    Rsp1,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Band {
    Am,
    Vhf,
    B3,
    B45,
    L,
}

/// low edge MHz, band, mode bits, LO divider, AM up-converter, band-switch word
type BandPlan = (f64, Band, u32, u64, bool, u32);
const GENERIC: [BandPlan; 9] = [
    (0.0, Band::Am, 1, 16, true, 0xf780),
    (12.0, Band::Am, 1, 16, true, 0xff80),
    (30.0, Band::Am, 1, 16, true, 0xf280),
    (50.0, Band::Vhf, 2, 32, false, 0xf380),
    (108.0, Band::B3, 4, 16, false, 0xfa80),
    (250.0, Band::B3, 4, 16, false, 0xf680),
    (259.0, Band::B3, 6, 8, false, 0xf680),
    (330.0, Band::B45, 8, 4, false, 0xf380),
    (960.0, Band::L, 0x10, 2, false, 0xfa80),
];
const RSP1: [BandPlan; 9] = [
    (0.0, Band::Am, 1, 16, true, 0xf580),
    (12.0, Band::Am, 1, 16, true, 0xf580),
    (30.0, Band::Am, 1, 16, true, 0xf580),
    (50.0, Band::Vhf, 2, 32, false, 0xf180),
    (112.0, Band::B3, 4, 16, false, 0xf580),
    (250.0, Band::B3, 4, 16, false, 0xf480),
    (261.0, Band::B3, 6, 8, false, 0xf480),
    (404.0, Band::B45, 8, 4, false, 0xf580),
    (1000.0, Band::L, 0x10, 2, false, 0xf580),
];

fn band_for(hz: f64, fl: Flavour) -> BandPlan {
    let plan = if fl == Flavour::Rsp1 { &RSP1 } else { &GENERIC };
    *plan
        .iter()
        .rev()
        .find(|b| hz >= b.0 * 1e6)
        .unwrap_or(&plan[0])
}

/// The tuner's IF filter widths (Hz), narrowest first.
pub const FILTERS: [u32; 8] = [
    200_000, 300_000, 600_000, 1_536_000, 5_000_000, 6_000_000, 7_000_000, 8_000_000,
];

/// The user's width when it is one of them, else the widest not wider than the rate.
pub fn filter_for(rate: f64, wish: u32) -> u32 {
    if FILTERS.contains(&wish) {
        return wish;
    }
    FILTERS
        .iter()
        .copied()
        .rfind(|&x| f64::from(x) <= rate * (1.0 + 1e-9))
        .unwrap_or(FILTERS[0])
}

/// The band switch and tuner writes for a frequency.
#[derive(Debug, Clone, PartialEq)]
pub struct TuneRegs {
    pub writes: Vec<Write>,
    pub tuned_hz: f64,
    pub band: Band,
}

fn gcd(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        (a, b) = (b, a % b);
    }
    a
}

pub fn tune_regs(hz: f64, filter: u32, fl: Flavour) -> TuneRegs {
    const SYNTH: u64 = 96_000_000;
    let (_, band, mode, lo_div, up, gpio) = band_for(hz, fl);
    let offset = if up { 120_000_000 } else { 0 };
    let vco = (hz.max(0.0).round() as u64 + offset) * lo_div;
    let rem = vco % SYNTH;
    let n = (vco / SYNTH) as u32;
    let mut thresh = SYNTH / lo_div;
    let g = gcd(thresh, rem / lo_div);
    if let Some(t) = thresh.checked_div(g) {
        thresh = t;
    }
    let a = thresh.div_ceil(4095);
    let thresh = ((thresh + a / 2) / a).max(1);
    let units = rem * thresh * 4096 / SYNTH;
    let (frac, afc) = ((units >> 12) as u32, (units & 4095) as u32);
    let bw = FILTERS
        .iter()
        .position(|&x| x == filter_for(1e12, filter))
        .unwrap_or(7) as u32;
    let mut reg0 = mode << 4;
    if band == Band::Am {
        reg0 |= u32::from(up) << 9 | 1 << 11;
    }
    reg0 |= 1 << 10 | 3 << 12 | (bw & 7) << 14 | 2 << 17;
    let reg5 = 5 | (thresh as u32 & 0xfff) << 4 | 0x28 << 16;
    let reg2 = 2 | (frac & 0xfff) << 4 | (n & 0x3f) << 16;
    let reg3 = 3 | (afc & 0xfff) << 4;
    TuneRegs {
        writes: vec![
            w(8, gpio),
            w(9, 0x0e),
            w(9, reg3),
            w(9, reg0),
            w(9, reg5),
            w(9, reg2),
        ],
        tuned_hz: SYNTH as f64 * (f64::from(n) + units as f64 / (thresh as f64 * 4096.0))
            / lo_div as f64
            - offset as f64,
        band,
    }
}

/// The gain stages.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gain {
    pub lna: bool,
    pub mixer: bool,
    pub if_db: i32,
}

/// The stages for an overall gain; `lna` / `mixer`: "auto", "on" or "off".
pub fn gain_for(total: f64, lna: &str, mixer: &str) -> Gain {
    let g = total.clamp(0.0, MAX_GAIN_DB).round() as i32;
    let (la, ma) = (lna != "on" && lna != "off", mixer != "on" && mixer != "off");
    let (l, m) = match (la, ma) {
        (true, true) => (g >= 43, g >= 19),
        (true, false) => {
            let m = mixer == "on";
            (g - if m { 19 } else { 0 } >= 24, m)
        }
        (false, true) => {
            let l = lna == "on";
            (l, g - if l { 24 } else { 0 } >= 19)
        }
        (false, false) => (lna == "on", mixer == "on"),
    };
    Gain {
        lna: l,
        mixer: m,
        if_db: (g - if l { 24 } else { 0 } - if m { 19 } else { 0 }).clamp(0, 59),
    }
}

pub fn gain_regs(g: Gain, band: Band) -> [Write; 2] {
    let mut r1 = 1 | ((59 - g.if_db.clamp(0, 59)) as u32) << 4;
    if band == Band::Am {
        r1 |= if g.lna { 0 } else { 3 } << 10;
    } else {
        r1 |= u32::from(!g.lna) << 13;
    }
    r1 |= u32::from(!g.mixer) << 12 | 2 << 14;
    [w(9, r1), w(9, 6 | 0x1f << 4 | 0x800 << 10)]
}

pub const INIT_REGS: [Write; 5] = [
    w(8, 0x6080),
    w(5, 0xc),
    w(0, 0x200),
    w(2, 0x4801),
    w(8, 0xf380),
];
pub const ADC_STOP: Write = w(3, 0x010000);

fn le32(p: &[u8]) -> u32 {
    u32::from_le_bytes([p[0], p[1], p[2], p[3]])
}

/// One block's samples.
pub fn unpack_block(f: Format, b: &[u8], out: &mut Vec<Complex32>) {
    let s = &b[16..];
    const K: f32 = 1.0 / 32768.0;
    let v16 = |x: u16| f32::from(x as i16) * K;
    match f {
        Format::S14 => out.extend(s.chunks_exact(4).take(252).map(|p| {
            Complex32::new(
                v16(u16::from(p[0]) << 2 | u16::from(p[1]) << 10),
                v16(u16::from(p[2]) << 2 | u16::from(p[3]) << 10),
            )
        })),
        Format::S12 => out.extend(s.chunks_exact(3).take(336).map(|p| {
            Complex32::new(
                v16(u16::from(p[0]) << 4 | u16::from(p[1] & 0x0f) << 12),
                v16(u16::from(p[1] & 0xf0) | u16::from(p[2]) << 8),
            )
        })),
        Format::S10 => {
            for grp in 0..6 {
                let gp = &s[grp * 164..];
                let range = le32(&gp[160..]);
                for k in 0..16 {
                    let p = &gp[k * 10..];
                    let mut v = [0u16; 8];
                    for h in 0..2 {
                        let q = &p[5 * h..];
                        let (q0, q1, q2, q3, q4) = (
                            u16::from(q[0]),
                            u16::from(q[1]),
                            u16::from(q[2]),
                            u16::from(q[3]),
                            u16::from(q[4]),
                        );
                        v[4 * h] = q0 << 6 | (q1 & 0x03) << 14;
                        v[4 * h + 1] = (q1 & 0xfc) << 4 | (q2 & 0x0f) << 12;
                        v[4 * h + 2] = (q2 & 0xf0) << 2 | (q3 & 0x3f) << 10;
                        v[4 * h + 3] = (q3 & 0xc0) | q4 << 8;
                    }
                    let sc = match (range >> (2 * k)) & 3 {
                        0 => 0.25,
                        1 => 0.5,
                        _ => 1.0,
                    };
                    for j in 0..4 {
                        out.push(Complex32::new(v16(v[2 * j]) * sc, v16(v[2 * j + 1]) * sc));
                    }
                }
            }
        }
        Format::S8 => {
            out.extend(s.chunks_exact(2).take(504).map(|p| {
                Complex32::new(f32::from(p[0] as i8) / 128.0, f32::from(p[1] as i8) / 128.0)
            }))
        }
    }
}

/// The blocks of the bulk stream into samples; gaps in the sample counter
/// are counted as lost.
#[derive(Debug, Clone)]
pub struct Unpacker {
    pub format: Format,
    carry: Vec<u8>,
    expect: Option<u32>,
    pub lost: u64,
}

impl Unpacker {
    pub fn new(format: Format) -> Unpacker {
        Unpacker {
            format,
            carry: Vec::new(),
            expect: None,
            lost: 0,
        }
    }

    pub fn feed(&mut self, mut p: &[u8], out: &mut Vec<Complex32>) {
        if !self.carry.is_empty() {
            let m = (BLOCK - self.carry.len()).min(p.len());
            self.carry.extend_from_slice(&p[..m]);
            p = &p[m..];
            if self.carry.len() < BLOCK {
                return;
            }
            let b = std::mem::take(&mut self.carry);
            self.take(&b, out);
        }
        let mut blocks = p.chunks_exact(BLOCK);
        for b in &mut blocks {
            self.take(b, out);
        }
        self.carry.extend_from_slice(blocks.remainder());
    }

    fn take(&mut self, b: &[u8], out: &mut Vec<Complex32>) {
        let ctr = le32(b);
        if let Some(e) = self.expect {
            let gap = ctr.wrapping_sub(e);
            if gap < 0x8000_0000 {
                self.lost += u64::from(gap);
            }
        }
        self.expect = Some(ctr.wrapping_add(finfo(self.format).2 as u32));
        unpack_block(self.format, b, out);
    }
}

/// The settings from the arguments.
#[derive(Debug, Clone)]
pub struct Config {
    pub rate: f64,
    pub format: Format,
    pub filter: u32,
    pub gain: f64,
    pub lna: String,
    pub mixer: String,
    pub flavour: Flavour,
    pub ppm: f64,
    pub center: f64,
}

impl Config {
    pub fn from_args(a: &Args, rate: f64, flavour: Flavour) -> Result<Config> {
        let r = a.num_or("rate", rate)?.clamp(MIN_RATE, MAX_RATE);
        let flavour = match a.str_or("frontend", "") {
            "rsp1" => Flavour::Rsp1,
            "generic" => Flavour::Generic,
            _ => flavour,
        };
        Ok(Config {
            rate: r,
            format: format_for(r, a.str_or("format", "auto")),
            filter: a.num_or("bbfilter", 0.0)? as u32,
            gain: a.num_or("gain", 40.0)?,
            lna: a.str_or("lna", "auto").to_owned(),
            mixer: a.str_or("mixer", "auto").to_owned(),
            flavour,
            ppm: a.num_or("ppm", 0.0)?,
            center: a.num_or("freq", 100e6)?,
        })
    }
}

fn send(c: &mut dyn Control, x: Write, what: &str) -> Result<()> {
    let (v, i) = write_setup(x);
    c.vendor_out(REQ_WRITE_REG, v, i, &[]).map_err(|e| {
        Error::Device(format!(
            "Mirics: the radio refused the {what} registers ({e})"
        ))
    })
}

/// Vendor requests to the bridge go to the endpoint recipient
/// (bmRequestType 0x42, as libmirisdr sends them).
struct MiriCtl(UsbDev);

impl Control for MiriCtl {
    fn vendor_in(
        &mut self,
        request: u8,
        value: u16,
        index: u16,
        len: usize,
    ) -> std::result::Result<Vec<u8>, String> {
        self.0.vendor_in(request, value, index, len)
    }
    fn vendor_out(
        &mut self,
        request: u8,
        value: u16,
        index: u16,
        data: &[u8],
    ) -> std::result::Result<(), String> {
        use nusb::MaybeFuture;
        use nusb::transfer::{ControlOut, ControlType, Recipient};
        self.0
            .iface
            .control_out(
                ControlOut {
                    control_type: ControlType::Vendor,
                    recipient: Recipient::Endpoint,
                    request,
                    value,
                    index,
                    data,
                },
                Duration::from_secs(1),
            )
            .wait()
            .map_err(|e| e.to_string())
    }
}

/// A Mirics radio as a source.
pub struct MiricsSource {
    ctl: Box<dyn Control>,
    reader: Reader,
    cfg: Config,
    rate: f64,
    center: Hz,
}

impl MiricsSource {
    pub fn open(args: &Args, rate: f64) -> Result<MiricsSource> {
        let found = crate::usb::find(&ids());
        let f = crate::usb::pick(
            &found,
            args.get("serial"),
            args.num_or("index", 0.0)? as usize,
            "Mirics MSi2500",
        )?;
        let (_, _, model, flavour) = MODELS
            .iter()
            .find(|m| m.0 == f.vid && m.1 == f.pid)
            .copied()
            .unwrap_or(MODELS[0]);
        let cfg = Config::from_args(args, rate, flavour)?;
        let dev = UsbDev::open(f, 0, model)?;
        let mut ctl = MiriCtl(dev.clone());
        // the radio may still stream for a program that ended without stopping it
        let _ = ctl.vendor_out(REQ_STOP, 0, 0, &[]);
        dev.set_alt(0)?;
        dev.set_alt(ALT_BULK)?;
        let stream = dev.bulk_in(ENDPOINT, 32, 16_384)?;
        Self::start(Box::new(ctl), stream, model.to_owned(), cfg)
    }

    pub fn start(
        mut ctl: Box<dyn Control>,
        stream: Box<dyn feed::ByteStream>,
        name: String,
        cfg: Config,
    ) -> Result<MiricsSource> {
        let c = ctl.as_mut();
        send(c, ADC_STOP, "stop")?;
        for x in INIT_REGS {
            send(c, x, "start")?;
        }
        let rr = rate_regs(cfg.rate, cfg.format);
        send(c, w(7, finfo(cfg.format).4), "sample rate")?;
        send(c, w(4, rr.reg4), "sample rate")?;
        send(c, w(3, rr.reg3), "sample rate")?;
        let feed = Feed::new(name, (rr.rate_hz / 2.0) as usize);
        let f2 = Arc::clone(&feed);
        let mut unp = Unpacker::new(cfg.format);
        let conv: feed::Converter = Box::new(move |b: &[u8], o: &mut Vec<Complex32>| {
            let before = unp.lost;
            unp.feed(b, o);
            if unp.lost > before {
                f2.lost.fetch_add(unp.lost - before, Ordering::Relaxed);
            }
        });
        let reader = Reader::bytes(feed, "onair-mirics", stream, conv, Duration::from_secs(3))?;
        let mut s = MiricsSource {
            ctl,
            reader,
            rate: rr.rate_hz,
            center: cfg.center,
            cfg,
        };
        s.program()?;
        s.ctl.vendor_out(REQ_START, 0, 0, &[]).map_err(|e| {
            Error::Device(format!(
                "Mirics: the radio would not start sending samples ({e})"
            ))
        })?;
        Ok(s)
    }

    /// The tuner and the gain for `self.center`.
    fn program(&mut self) -> Result<()> {
        let c = self.ctl.as_mut();
        let filt = filter_for(self.rate, self.cfg.filter);
        let hz = crate::hackrf::ppm_corrected(self.center, self.cfg.ppm).max(0.0);
        let t = tune_regs(hz, filt, self.cfg.flavour);
        for x in t.writes {
            send(c, x, "tuning")?;
        }
        // the gain follows every retune: the band decides what the LNA bit means
        for x in gain_regs(
            gain_for(self.cfg.gain, &self.cfg.lna, &self.cfg.mixer),
            t.band,
        ) {
            send(c, x, "gain")?;
        }
        Ok(())
    }
}

impl Drop for MiricsSource {
    fn drop(&mut self) {
        let _ = self.ctl.vendor_out(REQ_STOP, 0, 0, &[]);
        self.reader.stop();
        let _ = send(self.ctl.as_mut(), ADC_STOP, "stop");
    }
}

impl Source for MiricsSource {
    fn sample_rate(&self) -> f64 {
        self.rate
    }

    fn center_frequency(&self) -> Hz {
        self.center
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        if !(100e3..=2e9).contains(&f) {
            return Err(Error::Unsupported(
                "the Mirics tuner covers 0.1 MHz to 2000 MHz".into(),
            ));
        }
        self.center = f;
        self.program()?;
        Ok(f)
    }

    /// dB, 0..102; None = 40 dB (the tuner has no automatic gain).
    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        self.cfg.gain = db.map_or(40.0, f64::from);
        self.program()
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        self.reader.feed.read(out)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn describe(&self) -> String {
        self.reader.feed.describe(&format!(
            "{:?}, {:.3} Msps",
            self.cfg.format,
            self.rate / 1e6
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::feed::lock;
    use crate::usb::fake::{ChanStream, Log, Req, log_of};
    use std::sync::mpsc;
    use std::time::Instant;

    struct FakeBridge(Log);

    impl Control for FakeBridge {
        fn vendor_in(
            &mut self,
            _: u8,
            _: u16,
            _: u16,
            _: usize,
        ) -> std::result::Result<Vec<u8>, String> {
            Err("no reads".into())
        }
        fn vendor_out(
            &mut self,
            request: u8,
            value: u16,
            index: u16,
            data: &[u8],
        ) -> std::result::Result<(), String> {
            lock(&self.0).push(Req {
                dir_in: false,
                request,
                value,
                index,
                data: data.to_vec(),
            });
            Ok(())
        }
    }

    fn regs(l: &[Req]) -> Vec<Write> {
        l.iter()
            .filter(|r| r.request == REQ_WRITE_REG)
            .map(|r| {
                w(
                    (r.value & 0xff) as u8,
                    u32::from(r.index) << 8 | u32::from(r.value >> 8),
                )
            })
            .collect()
    }

    #[test]
    fn register_maths() {
        assert_eq!(write_setup(w(9, 0x123456)), (0x5609, 0x1234));
        assert_eq!(format_for(2e6, "auto"), Format::S14);
        assert_eq!(format_for(7e6, "14"), Format::S12);
        assert_eq!(format_for(7e6, "8"), Format::S8);
        assert_eq!(format_for(20e6, "auto"), Format::S8);
        let r = rate_regs(2e6, Format::S14);
        assert!((r.rate_hz - 2e6).abs() < 1.0, "{}", r.rate_hz);
        assert_eq!(r.reg3 & 0xf000, 0x1000);
        assert_eq!((r.reg3 >> 2) & 7, 4); // div 10: 2 MHz x 10 x 12 = 240 MHz
        assert_eq!(filter_for(2e6, 0), 1_536_000);
        assert_eq!(filter_for(10e6, 0), 8_000_000);
        assert_eq!(filter_for(2e6, 600_000), 600_000);
        // exact frequencies on a 1 kHz grid
        for f in [100e6, 145.5e6, 433.92e6, 7.1e6, 1296.001e6] {
            let t = tune_regs(f, 1_536_000, Flavour::Rsp1);
            assert!((t.tuned_hz - f).abs() < 1.0, "{f} -> {}", t.tuned_hz);
        }
        assert_eq!(tune_regs(7.1e6, 0, Flavour::Rsp1).band, Band::Am);
        assert_eq!(tune_regs(7.1e6, 0, Flavour::Rsp1).writes[0], w(8, 0xf580));
        assert_eq!(tune_regs(110e6, 0, Flavour::Generic).band, Band::B3);
        assert_eq!(tune_regs(110e6, 0, Flavour::Rsp1).band, Band::Vhf);
        assert_eq!(
            gain_for(40.0, "auto", "auto"),
            Gain {
                lna: false,
                mixer: true,
                if_db: 21
            }
        );
        assert_eq!(
            gain_for(102.0, "auto", "auto"),
            Gain {
                lna: true,
                mixer: true,
                if_db: 59
            }
        );
        assert_eq!(
            gain_for(30.0, "on", "auto"),
            Gain {
                lna: true,
                mixer: false,
                if_db: 6
            }
        );
        assert_eq!(
            gain_regs(
                Gain {
                    lna: false,
                    mixer: false,
                    if_db: 59
                },
                Band::Vhf
            )[0]
            .value,
            1 | 1 << 13 | 1 << 12 | 2 << 14
        );
    }

    fn block(ctr: u32, f: Format, val: u8) -> Vec<u8> {
        let mut b = vec![0u8; BLOCK];
        b[..4].copy_from_slice(&ctr.to_le_bytes());
        b[16..].iter_mut().for_each(|x| *x = val);
        if f == Format::S14 {
            // first pair: I = 0x1000 << 2, Q = -(0x1000 << 2)
            let i = 0x1000u16 << 2;
            let q = (-(0x4000i16)) as u16;
            b[16..20].copy_from_slice(&[
                (i >> 2) as u8,
                (i >> 10) as u8,
                (q >> 2) as u8,
                (q >> 10) as u8,
            ]);
        }
        b
    }

    #[test]
    fn unpacking() {
        let mut u = Unpacker::new(Format::S14);
        let mut out = Vec::new();
        let b = block(0, Format::S14, 0);
        u.feed(&b[..500], &mut out);
        assert!(out.is_empty());
        u.feed(&b[500..], &mut out);
        assert_eq!(out.len(), 252);
        assert_eq!(out[0], Complex32::new(0.5, -0.5));
        // a gap of one block is lost
        u.feed(&block(504, Format::S14, 0), &mut out);
        assert_eq!(u.lost, 252);
        for (f, n) in [(Format::S12, 336), (Format::S10, 384), (Format::S8, 504)] {
            let mut out = Vec::new();
            unpack_block(f, &block(0, f, 0xff), &mut out);
            assert_eq!(out.len(), n);
        }
        let mut out = Vec::new();
        unpack_block(Format::S8, &block(0, Format::S8, 0x40), &mut out);
        assert_eq!(out[3], Complex32::new(0.5, 0.5));
    }

    #[test]
    fn fake_bridge_start_retune_stop() {
        let log: Log = Default::default();
        let (tx, rx) = mpsc::channel();
        let cfg = Config::from_args(
            &Args::parse("rate=2M,freq=145M,gain=50"),
            2e6,
            Flavour::Rsp1,
        )
        .unwrap();
        let mut src = MiricsSource::start(
            Box::new(FakeBridge(log.clone())),
            Box::new(ChanStream(rx)),
            "SDRplay RSP1".into(),
            cfg,
        )
        .unwrap();
        assert!((src.sample_rate() - 2e6).abs() < 1.0);
        let l = log_of(&log);
        assert_eq!(l.last().unwrap().request, REQ_START);
        let r = regs(&l);
        assert_eq!(r[0], ADC_STOP);
        assert_eq!(&r[1..6], &INIT_REGS);
        assert_eq!(r[6], w(7, 0x94));
        assert_eq!(
            &r[9..15],
            &tune_regs(145e6, 1_536_000, Flavour::Rsp1).writes[..]
        );
        assert_eq!(
            &r[15..],
            &gain_regs(gain_for(50.0, "auto", "auto"), Band::Vhf)
        );
        // samples
        let mut all = block(0, Format::S14, 0);
        all.extend(block(252, Format::S14, 0));
        tx.send(all[..1500].to_vec()).unwrap();
        tx.send(all[1500..].to_vec()).unwrap();
        let mut got = Vec::new();
        let t = Instant::now();
        while got.len() < 504 && t.elapsed() < Duration::from_secs(5) {
            let mut b = [Complex32::default(); 1024];
            let n = src.read(&mut b).unwrap();
            got.extend_from_slice(&b[..n]);
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(got.len(), 504);
        assert_eq!(got[252], Complex32::new(0.5, -0.5));
        // retune to HF: AM band words, the gain follows
        lock(&log).clear();
        src.set_center_frequency(7.1e6).unwrap();
        let r = regs(&log_of(&log));
        assert_eq!(r.len(), 8);
        assert_eq!(r[0], w(8, 0xf580));
        assert!(src.set_center_frequency(5e9).is_err());
        // unplugged: the read reports it
        drop(tx);
        let t = Instant::now();
        let mut b = [Complex32::default(); 16];
        while src.read(&mut b).is_ok() && t.elapsed() < Duration::from_secs(5) {
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(src.read(&mut b).is_err());
        lock(&log).clear();
        drop(src);
        let l = log_of(&log);
        assert_eq!(l[0].request, REQ_STOP);
        assert_eq!(regs(&l), [ADC_STOP]);
    }
}
