// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RTL-SDR on USB without rtl_tcp or librtlsdr: the register-level driver of
//! `rusty_air_sdr_usb` (RTL2832U, R820T/R828D incl. the RTL-SDR Blog V4, E4000,
//! FC0013) over the pure-Rust `nusb` USB stack.
//!
//! * Enumeration by librtlsdr's list of RTL2832U vendor / product ids.
//! * Interface 0 is claimed; on Linux a kernel DVB driver bound to it is
//!   detached first. On Windows the WinUSB driver must be installed for the
//!   dongle (Zadig); there is nothing to detach.
//! * A thread (`rusty-air-sdr-rtlusb`) keeps several bulk IN transfers queued on
//!   endpoint 0x81 and moves the samples into a bounded drop-oldest queue,
//!   so `read` never waits.
//! * Control calls (retune, gain, rate) go to the device from the caller's
//!   thread through a mutex that the reader thread never takes. A failed
//!   control call is tried once more.
//! * When the dongle is unplugged or stops sending, `read` returns
//!   `Error::Device`; the engine then drops the source and opens it again,
//!   which enumerates again.

use crate::queue::{Cu8Converter, SampleQueue, lock};
use rusty_air_sdr_core::{Complex32, Error, Hz, Result, Source};
use rusty_air_sdr_usb::transfer::BULK_ENDPOINT;
use rusty_air_sdr_usb::{RtlSdr, Tuner, UsbString, UsbTransfer};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

mod model;
mod source;
mod transfer;

pub use model::{RTL_RATES, RtlModel, model_from_strings};

pub use source::list_rtl_devices;
use transfer::{apply_gain, freq_u32, reader, reported_rate, retry_once, tuner_name};
#[cfg(test)]
use transfer::{control_parts, nearest_gain};
pub use transfer::{device_name, known_device};

/// librtlsdr's `known_devices`: the RTL2832U dongles by USB vendor and product id.
pub const KNOWN_DEVICES: [(u16, u16, &str); 42] = [
    (0x0bda, 0x2832, "Generic RTL2832U"),
    (0x0bda, 0x2838, "Generic RTL2832U OEM"),
    (0x0413, 0x6680, "DigitalNow Quad DVB-T PCI-E card"),
    (0x0413, 0x6f0f, "Leadtek WinFast DTV Dongle mini D"),
    (0x0458, 0x707f, "Genius TVGo DVB-T03 USB dongle (Ver. B)"),
    (0x0ccd, 0x00a9, "Terratec Cinergy T Stick Black (rev 1)"),
    (0x0ccd, 0x00b3, "Terratec NOXON DAB/DAB+ USB dongle (rev 1)"),
    (0x0ccd, 0x00b4, "Terratec Deutschlandradio DAB Stick"),
    (0x0ccd, 0x00b5, "Terratec NOXON DAB Stick - Radio Energy"),
    (0x0ccd, 0x00b7, "Terratec Media Broadcast DAB Stick"),
    (0x0ccd, 0x00b8, "Terratec BR DAB Stick"),
    (0x0ccd, 0x00b9, "Terratec WDR DAB Stick"),
    (0x0ccd, 0x00c0, "Terratec MuellerVerlag DAB Stick"),
    (0x0ccd, 0x00c6, "Terratec Fraunhofer DAB Stick"),
    (0x0ccd, 0x00d3, "Terratec Cinergy T Stick RC (Rev.3)"),
    (0x0ccd, 0x00d7, "Terratec T Stick PLUS"),
    (0x0ccd, 0x00e0, "Terratec NOXON DAB/DAB+ USB dongle (rev 2)"),
    (0x1554, 0x5020, "PixelView PV-DT235U(RN)"),
    (0x15f4, 0x0131, "Astrometa DVB-T/DVB-T2"),
    (0x15f4, 0x0133, "HanfTek DAB+FM+DVB-T"),
    (0x185b, 0x0620, "Compro Videomate U620F"),
    (0x185b, 0x0650, "Compro Videomate U650F"),
    (0x185b, 0x0680, "Compro Videomate U680F"),
    (0x1b80, 0xd393, "GIGABYTE GT-U7300"),
    (0x1b80, 0xd394, "DIKOM USB-DVBT HD"),
    (0x1b80, 0xd395, "Peak 102569AGPK"),
    (0x1b80, 0xd397, "KWorld KW-UB450-T USB DVB-T Pico TV"),
    (0x1b80, 0xd398, "Zaapa ZT-MINDVBZP"),
    (0x1b80, 0xd39d, "SVEON STV20 DVB-T USB & FM"),
    (0x1b80, 0xd3a4, "Twintech UT-40"),
    (0x1b80, 0xd3a8, "ASUS U3100MINI_PLUS_V2"),
    (0x1b80, 0xd3af, "SVEON STV27 DVB-T USB & FM"),
    (0x1b80, 0xd3b0, "SVEON STV21 DVB-T USB & FM"),
    (0x1d19, 0x1101, "Dexatek DK DVB-T Dongle (Logilink VG0002A)"),
    (
        0x1d19,
        0x1102,
        "Dexatek DK DVB-T Dongle (MSI DigiVox mini II V3.0)",
    ),
    (
        0x1d19,
        0x1103,
        "Dexatek Technology Ltd. DK 5217 DVB-T Dongle",
    ),
    (0x1d19, 0x1104, "MSI DigiVox Micro HD"),
    (0x1f4d, 0xa803, "Sweex DVB-T USB"),
    (0x1f4d, 0xb803, "GTek T803"),
    (0x1f4d, 0xc803, "Lifeview LV5TDeluxe"),
    (0x1f4d, 0xd286, "MyGica TD312"),
    (0x1f4d, 0xd803, "PROlectrix DV107669"),
];

/// libusb error codes, which `UsbTransfer` speaks.
mod code {
    pub const IO: i32 = -1;
    pub const NO_DEVICE: i32 = -4;
    pub const TIMEOUT: i32 = -7;
    pub const PIPE: i32 = -9;
    pub const NOT_SUPPORTED: i32 = -12;
}

/// `UsbTransfer` over a claimed nusb interface (control transfers and strings).
/// The samples do not come through here: the reader thread owns the bulk
/// endpoint, so `bulk_read` is not supported.
struct NusbTransfer {
    device: nusb::Device,
    iface: nusb::Interface,
    /// Set when the driver asked for a USB reset (after its first register write failed).
    reset_requested: Arc<AtomicBool>,
}

/// Any transport, so the source is not generic (the tests use `rusty_air_sdr_usb::fake`).
pub(crate) struct AnyUsb(Box<dyn UsbTransfer + Send>);

type Dev = RtlSdr<AnyUsb>;

/// Where the reader thread gets the raw bytes from.
pub(crate) trait ByteStream: Send {
    /// Waits up to about 100 ms for the next block and hands it to `sink`.
    /// Ok with no call to `sink` = nothing yet; Err = the device is gone.
    fn next_block(&mut self, sink: &mut dyn FnMut(&[u8])) -> std::result::Result<(), String>;
}

/// Bulk IN on endpoint 0x81 with `transfers` transfers kept queued.
struct NusbStream {
    ep: nusb::Endpoint<nusb::transfer::Bulk, nusb::transfer::In>,
    transfers: usize,
    size: usize,
}

/// Settings of an RTL-SDR on USB.
#[derive(Debug, Clone, PartialEq)]
pub struct RtlUsbConfig {
    /// 225 001 .. 300 000 or 900 001 .. 3 200 000 samples per second.
    pub sample_rate: u32,
    pub center: Hz,
    /// Tuner gain in dB (the nearest step of the tuner), None for automatic gain.
    pub gain: Option<f32>,
    /// Frequency correction in ppm.
    pub ppm: i32,
    /// Capacity of the sample queue between the USB thread and `read`.
    pub buffer_samples: usize,
    /// Bulk transfers kept queued.
    pub transfers: usize,
    /// Bytes per bulk transfer (a multiple of 512).
    pub transfer_size: usize,
    /// No samples for this long: the dongle is taken as lost.
    pub stall_timeout: Duration,
    /// Direct sampling, RTL AGC, offset tuning, model overrides (applied at
    /// open, before the first tune).
    pub radio: rusty_air_sdr_core::RadioSettings,
}

/// The radio settings in use and what they gave.
#[derive(Debug, Clone)]
struct RtlRadio {
    /// The model the USB strings say.
    base: RtlModel,
    settings: rusty_air_sdr_core::RadioSettings,
    /// Direct sampling asked of the driver (0 off, 1 I, 2 Q).
    ds: i32,
    agc: bool,
    offset: bool,
    notes: Vec<String>,
}

#[derive(Debug, Clone, Copy)]
struct Settings {
    /// The rate asked for (Hz).
    rate: u32,
    /// The rate the resampler gives (Hz).
    real_rate: u32,
    freq: u32,
}

struct Shared {
    name: String,
    tuner: Tuner,
    queue: SampleQueue,
    dev: Mutex<Option<Dev>>,
    settings: Mutex<Settings>,
    radio: Mutex<RtlRadio>,
    /// Why streaming stopped (None while it runs).
    down: Mutex<Option<String>>,
    stop: AtomicBool,
    stall_timeout: Duration,
}

/// An RTL-SDR dongle on USB as a sample source.
pub struct RtlUsbSource {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

#[cfg(test)]
mod tests;
