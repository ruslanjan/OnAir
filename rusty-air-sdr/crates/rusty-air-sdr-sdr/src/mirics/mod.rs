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
//! The vendor requests go to the device recipient (bmRequestType 0x40), as
//! the Linux `msi2500` driver sends them. libmirisdr sends 0x42 (endpoint
//! recipient), which Windows rejects with error 87 as soon as the low byte
//! of wIndex (a part of the register value) is not an endpoint address.
//!
//! Other SDRplay radios (RSP1A, RSP1B, RSP2, RSPduo, RSPdx) keep 1df7 as the
//! vendor id but need SDRplay's own API; [`UNSUPPORTED_SDRPLAY`] names them
//! for the messages.
//!
//! Arguments: `serial=`, `index=`, `rate=`, `gain=` (dB, 0..102),
//! `lna=auto|on|off`, `mixer=auto|on|off`, `bbfilter=` (Hz),
//! `format=auto|14|12|10|8`, `frontend=rsp1|generic`, `ppm=`.

use crate::args::Args;
use crate::feed::{self, Feed, Reader};
use crate::usb::{Control, UsbDev};
use rusty_air_sdr_core::{Complex32, Error, GainStage, Hz, Result, Source};
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::Duration;

mod device;

use device::w;
pub use device::{
    filter_for, format_for, gain_for, gain_regs, ids, rate_regs, tune_regs, unpack_block,
    unsupported_note, unsupported_sdrplay, write_setup,
};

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

pub const SDRPLAY_VID: u16 = 0x1df7;

/// SDRplay radios that this driver cannot run (product id, name).
pub const UNSUPPORTED_SDRPLAY: [(u16, &str); 6] = [
    (0x3000, "SDRplay RSP1A"),
    (0x3010, "SDRplay RSP2"),
    (0x3020, "SDRplay RSPduo"),
    (0x3030, "SDRplay RSPdx"),
    (0x3050, "SDRplay RSP1B"),
    (0x3060, "SDRplay RSPdx-R2"),
];

/// One register write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Write {
    pub reg: u8,
    pub value: u32,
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

/// The bridge's ADC clock registers for a rate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RateRegs {
    pub reg3: u32,
    pub reg4: u32,
    pub rate_hz: f64,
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

/// The tuner's IF filter widths (Hz), narrowest first.
pub const FILTERS: [u32; 8] = [
    200_000, 300_000, 600_000, 1_536_000, 5_000_000, 6_000_000, 7_000_000, 8_000_000,
];

/// The band switch and tuner writes for a frequency.
#[derive(Debug, Clone, PartialEq)]
pub struct TuneRegs {
    pub writes: Vec<Write>,
    pub tuned_hz: f64,
    pub band: Band,
}

/// The gain stages.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gain {
    pub lna: bool,
    pub mixer: bool,
    pub if_db: i32,
}

pub const INIT_REGS: [Write; 5] = [
    w(8, 0x6080),
    w(5, 0xc),
    w(0, 0x200),
    w(2, 0x4801),
    w(8, 0xf380),
];
pub const ADC_STOP: Write = w(3, 0x010000);

/// The blocks of the bulk stream into samples; gaps in the sample counter
/// are counted as lost.
#[derive(Debug, Clone)]
pub struct Unpacker {
    pub format: Format,
    carry: Vec<u8>,
    expect: Option<u32>,
    pub lost: u64,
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

/// A Mirics radio as a source.
pub struct MiricsSource {
    ctl: Box<dyn Control>,
    reader: Reader,
    cfg: Config,
    rate: f64,
    center: Hz,
    /// The stages the user set one by one; None: the split of `cfg.gain`.
    stages: Option<Gain>,
}

/// Gain of the LNA and of the mixer when they are on (dB).
pub const LNA_DB: i32 = 24;
pub const MIXER_DB: i32 = 19;

impl MiricsSource {
    /// The stages in use.
    pub fn gain(&self) -> Gain {
        self.stages
            .unwrap_or_else(|| gain_for(self.cfg.gain, &self.cfg.lna, &self.cfg.mixer))
    }

    fn stage_list(&self) -> Vec<GainStage> {
        let g = self.gain();
        let on = |b: bool, db: i32| if b { db as f32 } else { 0.0 };
        let (l, m) = (LNA_DB as f32, MIXER_DB as f32);
        vec![
            GainStage::new("mirics.lna", "LNA", (0.0, l), l, "dB", on(g.lna, LNA_DB)),
            GainStage::new("mirics.mixer", "Mixer", (0.0, m), m, "dB", on(g.mixer, MIXER_DB)),
            GainStage::new("mirics.if", "IF gain", (0.0, 59.0), 1.0, "dB", g.if_db as f32),
        ]
    }

    /// Sets one stage; the two others keep their values.
    fn set_stage(&mut self, key: &str, value: f32) -> Result<()> {
        let stages = self.stage_list();
        let Some(st) = stages.iter().find(|s| s.key == key) else {
            return Err(Error::Unsupported(format!("Mirics: gain stage {key}")));
        };
        let v = st.snap(value);
        let mut g = self.gain();
        match key {
            "mirics.lna" => g.lna = v > 0.0,
            "mirics.mixer" => g.mixer = v > 0.0,
            _ => g.if_db = v as i32,
        }
        let before = self.stages.replace(g);
        self.program().inspect_err(|_| self.stages = before)
    }
}

#[cfg(test)]
mod tests;
