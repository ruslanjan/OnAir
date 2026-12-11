// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RX888 MkII over USB (port of `core/src/source/source_rx888.cpp` and
//! `rx888_usb.h`). The radio is a Cypress FX3 with the SDDC firmware; the
//! protocol is that of the MIT-licensed SDDC_Driver (ik1xpv's ExtIO_sddc /
//! libsddc). NOT tested on a real radio: the tests use a fake FX3.
//!
//! - The FX3 has no firmware of its own. It shows as 04b4:00f3 (boot
//!   loader) until the SDDC image (`SDDC_FX3.img`) is written to its RAM;
//!   then it comes back as 04b4:00f1 "RX888mk2". RustyAirSDR does not ship the
//!   image: give its path with `firmware=` (or `RUSTYAIRSDR_RX888_FIRMWARE`).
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
use rusty_air_sdr_core::{Complex32, Error, GainStage, Hz, Result, Source};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

mod firmware;
mod source;

use firmware::out;
pub use firmware::{
    firmware_problem, gains, hf_if_gain_db, load_firmware, product_is_mk2, rate_plan,
};
pub use source::list;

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

/// The clock and the decimation for a rate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RatePlan {
    pub adc_hz: u32,
    pub decim: usize,
    pub out_hz: f64,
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

/// The RX888 MkII as a source.
pub struct Rx888Source {
    ctl: Box<dyn Control>,
    reader: Reader,
    ddc: Arc<Mutex<Ddc>>,
    cfg: Config,
    set: Set,
    center: Hz,
    firmware: (u8, u8),
    /// The stages the user set one by one; None: the split of `cfg.gain`.
    stages: Option<Gains>,
}

mod stages;

#[cfg(test)]
mod tests;
