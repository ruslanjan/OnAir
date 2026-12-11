// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HackRF One / Jawbreaker / rad1o / HackRF Pro over USB, without libhackrf
//! (port of `core/src/source/hackrf_usb.cpp`).
//!
//! Everything except the samples is a vendor control request on endpoint 0
//! (the requests of the open-source HackRF firmware, `usb_request.h`). The
//! receive samples come on bulk IN 0x81, the transmit samples go on bulk OUT
//! 0x02, both as signed 8-bit I/Q pairs.
//!
//! Arguments: `serial=` (its end is enough), `index=`, `lna=` (0..40 dB),
//! `vga=` (0..62 dB), `amp=on` (the RF amplifier: only ever switched by the
//! user), `gain=` (a total that is split over the LNA and the VGA), `bias=on` (antenna power), `bbfilter=` (Hz, else automatic),
//! `ppm=`. Transmit: `txvga=` (0..47 dB), `amp=on`.

use crate::args::Args;
use crate::feed::{self, Feed, Reader, lock};
use crate::gain::{AutoGainConfig, GainSetting, SoftAgc, gain_for_total};
use crate::usb::{ByteSink, Control, UsbDev};
use rusty_air_sdr_core::{Complex32, Error, GainStage, Hz, Result, Sink, Source};
use std::sync::{Arc, Mutex};
use std::time::Duration;

mod sink;
mod source;
pub mod sweep;

use sink::short_serial;
pub use source::{
    auto_filter_hz, board_has_bias_tee, board_name, board_range, filter_above, filter_below,
    ppm_corrected, rate_fraction, tx_pack,
};
use source::{gain_req, out_req};

pub const VID: u16 = 0x1d50;
/// One and Pro, Jawbreaker, rad1o.
pub const IDS: [(u16, u16); 3] = [(VID, 0x6089), (VID, 0x604b), (VID, 0xcc15)];

pub mod req {
    pub const SET_TRANSCEIVER_MODE: u8 = 1;
    pub const SAMPLE_RATE_SET: u8 = 6;
    pub const BASEBAND_FILTER_SET: u8 = 7;
    pub const BOARD_ID_READ: u8 = 14;
    pub const VERSION_STRING_READ: u8 = 15;
    pub const SET_FREQ: u8 = 16;
    pub const AMP_ENABLE: u8 = 17;
    pub const SET_LNA_GAIN: u8 = 19;
    pub const SET_VGA_GAIN: u8 = 20;
    pub const SET_TXVGA_GAIN: u8 = 21;
    pub const ANTENNA_ENABLE: u8 = 23;
}

/// Transceiver modes.
pub const MODE_OFF: u16 = 0;
pub const MODE_RX: u16 = 1;
pub const MODE_TX: u16 = 2;

pub const RX_ENDPOINT: u8 = 0x81;
pub const TX_ENDPOINT: u8 = 0x02;
const TRANSFERS: usize = 8;
const TRANSFER_BYTES: usize = 262_144;

/// The widths of the MAX2837 baseband filter.
pub const FILTER_HZ: [u32; 16] = [
    1_750_000, 2_500_000, 3_500_000, 5_000_000, 5_500_000, 6_000_000, 7_000_000, 8_000_000,
    9_000_000, 10_000_000, 12_000_000, 14_000_000, 15_000_000, 20_000_000, 24_000_000, 28_000_000,
];

/// The protocol requests (shared by receive and transmit).
pub mod proto {
    use super::*;

    pub fn board_id(c: &mut dyn Control) -> i32 {
        match c.vendor_in(req::BOARD_ID_READ, 0, 0, 1) {
            Ok(v) if v.len() == 1 => i32::from(v[0]),
            _ => -1,
        }
    }

    pub fn version(c: &mut dyn Control) -> String {
        c.vendor_in(req::VERSION_STRING_READ, 0, 0, 255)
            .map(|v| {
                String::from_utf8_lossy(&v)
                    .trim_end_matches('\0')
                    .to_owned()
            })
            .unwrap_or_default()
    }

    pub fn set_mode(c: &mut dyn Control, mode: u16) -> Result<()> {
        out_req(
            c,
            "transceiver mode",
            req::SET_TRANSCEIVER_MODE,
            mode,
            0,
            &[],
        )
    }

    pub fn set_rate(c: &mut dyn Control, rate: f64) -> Result<()> {
        let (hz, div) = rate_fraction(rate);
        let mut d = [0u8; 8];
        d[..4].copy_from_slice(&hz.to_le_bytes());
        d[4..].copy_from_slice(&div.to_le_bytes());
        out_req(c, "set sample rate", req::SAMPLE_RATE_SET, 0, 0, &d)
    }

    pub fn set_filter(c: &mut dyn Control, bw: u32) -> Result<()> {
        out_req(
            c,
            "set baseband filter",
            req::BASEBAND_FILTER_SET,
            (bw & 0xffff) as u16,
            (bw >> 16) as u16,
            &[],
        )
    }

    /// Tunes to whole hertz (`hz` >= 0).
    pub fn set_freq(c: &mut dyn Control, hz: f64) -> Result<u64> {
        let f = if hz.is_finite() {
            hz.max(0.0) as u64
        } else {
            0
        };
        let mhz = u32::try_from(f / 1_000_000)
            .map_err(|_| Error::Device(format!("HackRF: {f} Hz is out of range")))?;
        let mut d = [0u8; 8];
        d[..4].copy_from_slice(&mhz.to_le_bytes());
        d[4..].copy_from_slice(&((f % 1_000_000) as u32).to_le_bytes());
        out_req(c, "set frequency", req::SET_FREQ, 0, 0, &d)?;
        Ok(f)
    }

    pub fn set_gains(c: &mut dyn Control, g: GainSetting) -> Result<()> {
        set_lna(c, g.lna)?;
        set_vga(c, g.vga)?;
        set_amp(c, g.amp)
    }

    /// The LNA (IF) gain alone: 0..40 dB in 8 dB steps.
    pub fn set_lna(c: &mut dyn Control, db: i32) -> Result<()> {
        let v = (db.clamp(0, 40) & !7) as u16;
        gain_req(c, "set LNA gain", req::SET_LNA_GAIN, v)
    }

    /// The VGA (baseband) gain alone: 0..62 dB in 2 dB steps.
    pub fn set_vga(c: &mut dyn Control, db: i32) -> Result<()> {
        let v = (db.clamp(0, 62) & !1) as u16;
        gain_req(c, "set VGA gain", req::SET_VGA_GAIN, v)
    }

    pub fn set_amp(c: &mut dyn Control, on: bool) -> Result<()> {
        out_req(c, "set amplifier", req::AMP_ENABLE, u16::from(on), 0, &[])
    }

    pub fn set_antenna_power(c: &mut dyn Control, on: bool) -> Result<()> {
        out_req(
            c,
            "set antenna power",
            req::ANTENNA_ENABLE,
            u16::from(on),
            0,
            &[],
        )
    }

    pub fn set_txvga(c: &mut dyn Control, db: f32) -> Result<()> {
        let v = if db.is_finite() {
            db.round().clamp(0.0, 47.0) as u16
        } else {
            0
        };
        gain_req(c, "set TX gain", req::SET_TXVGA_GAIN, v)
    }
}

/// Receive settings read from the arguments.
#[derive(Debug, Clone, PartialEq)]
pub struct RxConfig {
    pub rate: f64,
    pub center: Hz,
    /// None: software automatic gain.
    pub gain: Option<GainSetting>,
    /// The RF amplifier, as the user switched it (`amp=on` or the app's
    /// switch). The automatic gain and `gain=` never change it.
    pub amp: bool,
    pub bias: bool,
    pub filter: Option<u32>,
    pub ppm: f64,
}

type SharedCtl = Arc<Mutex<Box<dyn Control>>>;

/// A HackRF receiving.
pub struct HackRfSource {
    ctl: SharedCtl,
    reader: Reader,
    board: i32,
    cfg: RxConfig,
    center: Hz,
    agc: Option<SoftAgc>,
    bias_on: bool,
}

// ---- transmit ---------------------------------------------------------------------------------------------------------------------

/// Transmit settings read from the arguments.
#[derive(Debug, Clone, PartialEq)]
pub struct TxConfig {
    pub rate: f64,
    pub center: Hz,
    pub txvga: f32,
    pub amp: bool,
    pub filter: Option<u32>,
    pub ppm: f64,
}

/// A HackRF transmitting. Opened in transceiver mode 2 with the settings
/// given; `finish` and drop switch the transmitter and the amplifier off.
pub struct HackRfSink {
    ctl: Box<dyn Control>,
    out: Box<dyn ByteSink>,
    cfg: TxConfig,
    center: Hz,
    buf: Vec<u8>,
    on: bool,
    name: String,
}

/// Bytes per bulk OUT transfer.
const TX_CHUNK: usize = 65_536;

#[cfg(test)]
mod tests;
