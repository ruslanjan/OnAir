// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RTL-SDR on USB without rtl_tcp or librtlsdr: the register-level driver of
//! `onair_usb` (RTL2832U, R820T/R828D incl. the RTL-SDR Blog V4, E4000,
//! FC0013) over the pure-Rust `nusb` USB stack.
//!
//! * Enumeration by librtlsdr's list of RTL2832U vendor / product ids.
//! * Interface 0 is claimed; on Linux a kernel DVB driver bound to it is
//!   detached first. On Windows the WinUSB driver must be installed for the
//!   dongle (Zadig); there is nothing to detach.
//! * A thread (`onair-rtlusb`) keeps several bulk IN transfers queued on
//!   endpoint 0x81 and moves the samples into a bounded drop-oldest queue,
//!   so `read` never waits.
//! * Control calls (retune, gain, rate) go to the device from the caller's
//!   thread through a mutex that the reader thread never takes. A failed
//!   control call is tried once more.
//! * When the dongle is unplugged or stops sending, `read` returns
//!   `Error::Device`; the engine then drops the source and opens it again,
//!   which enumerates again.

use crate::queue::{Cu8Converter, SampleQueue, lock};
use onair_core::{Complex32, Error, Hz, Result, Source};
use onair_usb::transfer::BULK_ENDPOINT;
use onair_usb::{RtlSdr, Tuner, UsbString, UsbTransfer};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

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

/// The librtlsdr name of an RTL2832U id, or None for another device.
pub fn known_device(vid: u16, pid: u16) -> Option<&'static str> {
    KNOWN_DEVICES
        .iter()
        .find(|d| d.0 == vid && d.1 == pid)
        .map(|d| d.2)
}

/// The name shown for a dongle: the RTL-SDR Blog strings when it has them
/// ("Blog V4" -> "RTL-SDR Blog V4"), else librtlsdr's name; the serial
/// number in brackets.
pub fn device_name(
    known: &str,
    manufacturer: Option<&str>,
    product: Option<&str>,
    serial: Option<&str>,
) -> String {
    let product = product.map(str::trim).filter(|p| !p.is_empty());
    let manufacturer = manufacturer.map(str::trim).unwrap_or("");
    let mut name = match product {
        Some(p) if p.starts_with("Blog ") => format!("RTL-SDR {p}"),
        Some(p) if manufacturer == "RTLSDRBlog" => format!("RTL-SDR Blog {p}"),
        _ => known.to_owned(),
    };
    if let Some(sn) = serial.map(str::trim).filter(|s| !s.is_empty()) {
        name += &format!(" (SN {sn})");
    }
    name
}

/// libusb error codes, which `UsbTransfer` speaks.
mod code {
    pub const IO: i32 = -1;
    pub const NO_DEVICE: i32 = -4;
    pub const TIMEOUT: i32 = -7;
    pub const PIPE: i32 = -9;
    pub const NOT_SUPPORTED: i32 = -12;
}

fn transfer_code(e: &nusb::transfer::TransferError) -> i32 {
    use nusb::transfer::TransferError as T;
    match e {
        T::Disconnected => code::NO_DEVICE,
        T::Cancelled => code::TIMEOUT,
        T::Stall => code::PIPE,
        _ => code::IO,
    }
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

fn control_parts(request_type: u8) -> (nusb::transfer::ControlType, nusb::transfer::Recipient) {
    use nusb::transfer::{ControlType, Recipient};
    let ct = match (request_type >> 5) & 3 {
        0 => ControlType::Standard,
        1 => ControlType::Class,
        _ => ControlType::Vendor,
    };
    let rc = match request_type & 0x1f {
        1 => Recipient::Interface,
        2 => Recipient::Endpoint,
        3 => Recipient::Other,
        _ => Recipient::Device,
    };
    (ct, rc)
}

impl UsbTransfer for NusbTransfer {
    fn control_in(
        &mut self,
        request_type: u8,
        request: u8,
        value: u16,
        index: u16,
        buf: &mut [u8],
        timeout_ms: u32,
    ) -> i32 {
        use nusb::MaybeFuture;
        let (control_type, recipient) = control_parts(request_type);
        let length = buf.len().min(usize::from(u16::MAX)) as u16;
        let r = self
            .iface
            .control_in(
                nusb::transfer::ControlIn {
                    control_type,
                    recipient,
                    request,
                    value,
                    index,
                    length,
                },
                Duration::from_millis(u64::from(timeout_ms.max(1))),
            )
            .wait();
        match r {
            Ok(data) => {
                let n = data.len().min(buf.len());
                buf[..n].copy_from_slice(&data[..n]);
                n as i32
            }
            Err(e) => transfer_code(&e),
        }
    }

    fn control_out(
        &mut self,
        request_type: u8,
        request: u8,
        value: u16,
        index: u16,
        data: &[u8],
        timeout_ms: u32,
    ) -> i32 {
        use nusb::MaybeFuture;
        let (control_type, recipient) = control_parts(request_type);
        let data = &data[..data.len().min(usize::from(u16::MAX))];
        let r = self
            .iface
            .control_out(
                nusb::transfer::ControlOut {
                    control_type,
                    recipient,
                    request,
                    value,
                    index,
                    data,
                },
                Duration::from_millis(u64::from(timeout_ms.max(1))),
            )
            .wait();
        match r {
            Ok(()) => data.len() as i32,
            Err(e) => transfer_code(&e),
        }
    }

    fn bulk_read(&mut self, _endpoint: u8, _buf: &mut [u8], _timeout_ms: u32) -> i32 {
        code::NOT_SUPPORTED
    }

    fn string_descriptor(&mut self, which: UsbString, out: &mut [u8]) -> i32 {
        use nusb::MaybeFuture;
        let d = self.device.device_descriptor();
        let idx = match which {
            UsbString::Manufacturer => d.manufacturer_string_index(),
            UsbString::Product => d.product_string_index(),
            UsbString::Serial => d.serial_number_string_index(),
        };
        let Some(idx) = idx else {
            return code::IO;
        };
        match self
            .device
            .get_string_descriptor(
                idx,
                nusb::descriptors::language_id::US_ENGLISH,
                Duration::from_millis(300),
            )
            .wait()
        {
            Ok(s) => {
                let mut n = 0;
                for c in s.chars().filter(char::is_ascii) {
                    if n == out.len() {
                        break;
                    }
                    out[n] = c as u8;
                    n += 1;
                }
                n as i32
            }
            Err(_) => code::IO,
        }
    }

    fn reset_device(&mut self) -> i32 {
        // nusb: the device re-enumerates and this handle is dead afterwards;
        // `open_device` notices and opens it again.
        use nusb::MaybeFuture;
        self.reset_requested.store(true, Ordering::Relaxed);
        match self.device.reset().wait() {
            Ok(()) => 0,
            Err(_) => code::IO,
        }
    }

    fn delay_ms(&mut self, ms: u32) {
        std::thread::sleep(Duration::from_millis(u64::from(ms)));
    }
}

/// Any transport, so the source is not generic (the tests use `onair_usb::fake`).
pub(crate) struct AnyUsb(Box<dyn UsbTransfer + Send>);

impl UsbTransfer for AnyUsb {
    fn control_in(&mut self, rt: u8, rq: u8, v: u16, i: u16, b: &mut [u8], t: u32) -> i32 {
        self.0.control_in(rt, rq, v, i, b, t)
    }
    fn control_out(&mut self, rt: u8, rq: u8, v: u16, i: u16, d: &[u8], t: u32) -> i32 {
        self.0.control_out(rt, rq, v, i, d, t)
    }
    fn bulk_read(&mut self, ep: u8, b: &mut [u8], t: u32) -> i32 {
        self.0.bulk_read(ep, b, t)
    }
    fn string_descriptor(&mut self, w: UsbString, o: &mut [u8]) -> i32 {
        self.0.string_descriptor(w, o)
    }
    fn reset_device(&mut self) -> i32 {
        self.0.reset_device()
    }
    fn delay_ms(&mut self, ms: u32) {
        self.0.delay_ms(ms)
    }
}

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

impl NusbStream {
    fn fill(&mut self) {
        while self.ep.pending() < self.transfers {
            let b = self.ep.allocate(self.size);
            self.ep.submit(b);
        }
    }
}

impl ByteStream for NusbStream {
    fn next_block(&mut self, sink: &mut dyn FnMut(&[u8])) -> std::result::Result<(), String> {
        self.fill();
        let Some(c) = self.ep.wait_next_complete(Duration::from_millis(100)) else {
            return Ok(());
        };
        if c.actual_len > 0 {
            sink(&c.buffer[..c.actual_len.min(c.buffer.len())]);
        }
        match c.status {
            Ok(()) => {
                self.ep.submit(c.buffer);
                Ok(())
            }
            Err(nusb::transfer::TransferError::Disconnected) => {
                Err("the RTL-SDR was unplugged".to_owned())
            }
            Err(e) => Err(format!("USB transfer failed: {e}")),
        }
    }
}

impl Drop for NusbStream {
    fn drop(&mut self) {
        self.ep.cancel_all();
        let until = Instant::now() + Duration::from_secs(1);
        while self.ep.pending() > 0 && Instant::now() < until {
            let _ = self.ep.wait_next_complete(Duration::from_millis(100));
        }
    }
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
}

impl Default for RtlUsbConfig {
    fn default() -> Self {
        RtlUsbConfig {
            sample_rate: 2_400_000,
            center: 100e6,
            gain: None,
            ppm: 0,
            buffer_samples: 1 << 21,
            transfers: 15,
            transfer_size: 16 * 32 * 512,
            stall_timeout: Duration::from_secs(3),
        }
    }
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
    /// Why streaming stopped (None while it runs).
    down: Mutex<Option<String>>,
    stop: AtomicBool,
    stall_timeout: Duration,
}

fn reader(sh: Arc<Shared>, mut stream: Box<dyn ByteStream>) {
    let mut conv = Cu8Converter::default();
    let mut last_data = Instant::now();
    while !sh.stop.load(Ordering::Relaxed) {
        let mut got = false;
        let r = stream.next_block(&mut |b: &[u8]| {
            got = true;
            sh.queue.push(conv.convert(b));
        });
        if let Err(why) = r {
            log::warn!("{}: {why}", sh.name);
            *lock(&sh.down) = Some(why);
            return;
        }
        if got {
            last_data = Instant::now();
        } else if last_data.elapsed() > sh.stall_timeout {
            let why = format!("no samples for {:.1} s", sh.stall_timeout.as_secs_f32());
            log::warn!("{}: {why}", sh.name);
            *lock(&sh.down) = Some(why);
            return;
        }
    }
}

fn tuner_name(t: Tuner) -> &'static str {
    match t {
        Tuner::E4000 => "E4000",
        Tuner::Fc0012 => "FC0012",
        Tuner::Fc0013 => "FC0013",
        Tuner::Fc2580 => "FC2580",
        Tuner::R820T => "R820T",
        Tuner::R828D => "R828D",
        Tuner::Unknown => "no tuner",
    }
}

fn freq_u32(f: Hz) -> u32 {
    if f.is_finite() {
        f.round().clamp(0.0, f64::from(u32::MAX)) as u32
    } else {
        0
    }
}

/// The tuner step nearest to `db`, in tenths of a dB.
fn nearest_gain(gains: &[i32], db: f32) -> Option<i32> {
    let want = if db.is_finite() {
        (db * 10.0).round() as i32
    } else {
        0
    };
    gains.iter().copied().min_by_key(|g| (g - want).abs())
}

/// Calls `f`; a negative result is tried once more after a short wait.
fn retry_once(dev: &mut Dev, what: &str, mut f: impl FnMut(&mut Dev) -> i32) -> Result<i32> {
    let r = f(dev);
    if r >= 0 {
        return Ok(r);
    }
    log::debug!("RTL-SDR: {what} failed ({r}), trying once more");
    std::thread::sleep(Duration::from_millis(20));
    let r = f(dev);
    if r >= 0 {
        Ok(r)
    } else {
        Err(Error::Device(format!("RTL-SDR: {what} failed ({r})")))
    }
}

fn apply_gain(dev: &mut Dev, db: Option<f32>) -> Result<()> {
    match db {
        None => retry_once(dev, "automatic gain", |d| d.set_tuner_gain_mode(0)).map(|_| ()),
        Some(db) => {
            let n = dev.get_tuner_gains(None).max(0) as usize;
            let mut gains = vec![0i32; n];
            dev.get_tuner_gains(Some(&mut gains));
            retry_once(dev, "manual gain mode", |d| d.set_tuner_gain_mode(1))?;
            if let Some(g) = nearest_gain(&gains, db) {
                retry_once(dev, "set gain", |d| d.set_tuner_gain(g))?;
            }
            Ok(())
        }
    }
}

/// The rate to report: the one asked for when the resampler's rate is within 2 Hz.
fn reported_rate(s: &Settings) -> f64 {
    if s.rate.abs_diff(s.real_rate) <= 2 {
        f64::from(s.rate)
    } else {
        f64::from(s.real_rate)
    }
}

/// An RTL-SDR dongle on USB as a sample source.
pub struct RtlUsbSource {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl RtlUsbSource {
    /// Opens dongle number `index` (see [`list_rtl_devices`]) with the default settings (2.4 Msps, 100 MHz, automatic gain).
    pub fn open(index: u32) -> Result<Self> {
        Self::open_with(index, RtlUsbConfig::default())
    }

    /// Opens dongle number `index`, sets it up and starts streaming.
    pub fn open_with(index: u32, cfg: RtlUsbConfig) -> Result<Self> {
        let (dev, stream, name) = open_device(index, &cfg)?;
        Self::start(dev, Box::new(stream), name, &cfg)
    }

    /// Sets up an opened driver and starts the reader thread on `stream`.
    fn start(
        mut dev: Dev,
        stream: Box<dyn ByteStream>,
        name: String,
        cfg: &RtlUsbConfig,
    ) -> Result<Self> {
        let rate = cfg.sample_rate;
        let r = dev.set_sample_rate(rate);
        if r == -22 {
            return Err(Error::Unsupported(format!(
                "{name}: sample rate {rate} is not supported; use 225001..300000 or 900001..3200000"
            )));
        }
        if r < 0 {
            retry_once(&mut dev, "set sample rate", |d| d.set_sample_rate(rate))?;
        }
        if cfg.ppm != 0 {
            retry_once(&mut dev, "frequency correction", |d| {
                match d.set_freq_correction(cfg.ppm) {
                    -2 => 0,
                    r => r,
                }
            })?;
        }
        let freq = freq_u32(cfg.center);
        retry_once(&mut dev, "tune", |d| d.set_center_freq(freq))?;
        apply_gain(&mut dev, cfg.gain)?;
        dev.reset_buffer();
        let tuner = dev.get_tuner_type();
        log::info!(
            "{name}: opened ({}), {} S/s, {:.3} MHz",
            tuner_name(tuner),
            dev.get_sample_rate(),
            f64::from(freq) / 1e6
        );
        let settings = Settings {
            rate,
            real_rate: dev.get_sample_rate(),
            freq: dev.get_center_freq(),
        };
        let shared = Arc::new(Shared {
            name,
            tuner,
            queue: SampleQueue::new(cfg.buffer_samples),
            dev: Mutex::new(Some(dev)),
            settings: Mutex::new(settings),
            down: Mutex::new(None),
            stop: AtomicBool::new(false),
            stall_timeout: cfg.stall_timeout,
        });
        let sh = Arc::clone(&shared);
        let thread = std::thread::Builder::new()
            .name("onair-rtlusb".into())
            .spawn(move || reader(sh, stream))?;
        Ok(RtlUsbSource {
            shared,
            thread: Some(thread),
        })
    }

    /// Runs `f` on the driver (never while the reader waits: it does not take this lock).
    fn with_dev<R>(&self, f: impl FnOnce(&mut Dev) -> Result<R>) -> Result<R> {
        let mut g = lock(&self.shared.dev);
        match g.as_mut() {
            Some(d) => f(d),
            None => Err(Error::Device(format!("{}: closed", self.shared.name))),
        }
    }

    /// Samples dropped because `read` did not keep up.
    pub fn dropped_samples(&self) -> u64 {
        self.shared.queue.dropped()
    }

    /// Samples waiting in the queue.
    pub fn buffered(&self) -> usize {
        self.shared.queue.len()
    }

    /// The tuner chip found at open.
    pub fn tuner(&self) -> Tuner {
        self.shared.tuner
    }

    /// Asks for a new sample rate; returns the rate in use. The queue is emptied.
    pub fn set_sample_rate(&mut self, rate: f64) -> Result<f64> {
        if !(rate.is_finite() && rate >= 1.0 && rate <= f64::from(u32::MAX)) {
            return Err(Error::Device(format!("RTL-SDR: bad sample rate {rate}")));
        }
        let r = rate.round() as u32;
        let real = self.with_dev(|d| {
            retry_once(d, "set sample rate", |d| d.set_sample_rate(r))?;
            d.reset_buffer();
            Ok(d.get_sample_rate())
        })?;
        let s = {
            let mut s = lock(&self.shared.settings);
            s.rate = r;
            s.real_rate = real;
            *s
        };
        self.shared.queue.clear();
        Ok(reported_rate(&s))
    }

    /// Frequency correction in ppm.
    pub fn set_ppm(&mut self, ppm: i32) -> Result<()> {
        // librtlsdr answers -2 when the value is already set: that is not an error.
        self.with_dev(|d| {
            retry_once(d, "frequency correction", |d| match d.set_freq_correction(ppm) {
                -2 => 0,
                r => r,
            })
        })
        .map(|_| ())
    }

    /// Antenna power (bias-T on GPIO 0; RTL-SDR Blog V3 / V4).
    pub fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        self.with_dev(|d| retry_once(d, "bias tee", |d| d.set_bias_tee(on)))
            .map(|_| ())
    }
}

/// A ppm value for the RTL2832 (whole ppm, -1000..=1000).
fn ppm_i32(ppm: f64) -> i32 {
    if ppm.is_finite() {
        ppm.round().clamp(-1000.0, 1000.0) as i32
    } else {
        0
    }
}

impl Source for RtlUsbSource {
    fn sample_rate(&self) -> f64 {
        reported_rate(&lock(&self.shared.settings))
    }

    fn center_frequency(&self) -> Hz {
        f64::from(lock(&self.shared.settings).freq)
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        let hz = freq_u32(f);
        let used = self.with_dev(|d| {
            retry_once(d, "tune", |d| d.set_center_freq(hz))?;
            Ok(d.get_center_freq())
        })?;
        lock(&self.shared.settings).freq = used;
        Ok(f64::from(used))
    }

    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        self.with_dev(|d| apply_gain(d, db))
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        let n = self.shared.queue.pop_into(out);
        if n == 0
            && let Some(why) = lock(&self.shared.down).as_ref()
        {
            return Err(Error::Device(format!("{}: {why}", self.shared.name)));
        }
        Ok(n)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn controls(&self) -> onair_core::SourceControls {
        onair_core::SourceControls {
            bias_tee: true,
            ppm: true,
        }
    }

    fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        RtlUsbSource::set_bias_tee(self, on)
    }

    fn set_ppm(&mut self, ppm: f64) -> Result<()> {
        RtlUsbSource::set_ppm(self, ppm_i32(ppm))
    }

    fn describe(&self) -> String {
        let t = tuner_name(self.shared.tuner);
        match lock(&self.shared.down).as_ref() {
            None => format!("{} ({t})", self.shared.name),
            Some(w) => format!("{} ({t}, stopped: {w})", self.shared.name),
        }
    }
}

impl Drop for RtlUsbSource {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
        // the stream (and its endpoint) is gone; power the dongle down
        if let Some(d) = lock(&self.shared.dev).take() {
            drop(d.close());
        }
    }
}

// ---- enumeration and open --------------------------------------------------------------------------------------------------------------

/// The RTL2832U dongles, in a stable order (bus, then port).
fn rtl_device_infos() -> std::result::Result<Vec<(nusb::DeviceInfo, &'static str)>, String> {
    use nusb::MaybeFuture;
    let list = nusb::list_devices()
        .wait()
        .map_err(|e| format!("cannot list USB devices: {e}"))?;
    let mut v: Vec<(nusb::DeviceInfo, &'static str)> = list
        .filter_map(|d| known_device(d.vendor_id(), d.product_id()).map(|n| (d, n)))
        .collect();
    v.sort_by(|a, b| {
        (a.0.bus_id(), a.0.port_chain(), a.0.device_address()).cmp(&(
            b.0.bus_id(),
            b.0.port_chain(),
            b.0.device_address(),
        ))
    });
    Ok(v)
}

fn info_name(d: &nusb::DeviceInfo, known: &str) -> String {
    device_name(
        known,
        d.manufacturer_string(),
        d.product_string(),
        d.serial_number(),
    )
}

/// The RTL-SDR dongles connected now: index (for [`SourceKind::RtlUsb`](onair_core::SourceKind)) and a name
/// such as "RTL-SDR Blog V4 (SN 00000001)". Empty when there are none or USB cannot be read.
pub fn list_rtl_devices() -> Vec<(u32, String)> {
    match rtl_device_infos() {
        Ok(v) => v
            .iter()
            .enumerate()
            .map(|(i, (d, n))| (i as u32, info_name(d, n)))
            .collect(),
        Err(e) => {
            log::warn!("{e}");
            Vec::new()
        }
    }
}

/// What to do about an error opening or claiming the dongle.
fn access_hint(kind: nusb::ErrorKind) -> &'static str {
    use nusb::ErrorKind as K;
    if cfg!(windows) {
        match kind {
            K::Busy => "another program has the dongle open; close it",
            _ => {
                "no access or wrong driver: install the WinUSB driver with Zadig (Options > List All Devices, pick \"Bulk-In, Interface (Interface 0)\" of the dongle)"
            }
        }
    } else {
        match kind {
            K::Busy => "another program (or a kernel driver) has the dongle; close it",
            K::PermissionDenied => {
                "no access: install the udev rules (packaging/linux/60-onair-sdr.rules) and plug the dongle in again"
            }
            K::Disconnected | K::NotFound => "the dongle went away; plug it in again",
            _ => "check the USB connection and the driver",
        }
    }
}

fn open_error(name: &str, what: &str, e: &nusb::Error) -> Error {
    Error::Device(format!("{name}: {what}: {e}; {}", access_hint(e.kind())))
}

/// Opens, claims interface 0 and runs the driver's open.
fn open_device(index: u32, cfg: &RtlUsbConfig) -> Result<(Dev, NusbStream, String)> {
    use nusb::MaybeFuture;
    let mut tries = 0;
    loop {
        tries += 1;
        let infos = rtl_device_infos().map_err(Error::Device)?;
        let Some((info, known)) = infos.get(index as usize) else {
            return Err(Error::Device(if infos.is_empty() {
                "no RTL-SDR found on USB".to_owned()
            } else {
                format!(
                    "no RTL-SDR number {index} on USB ({} found, numbered from 0)",
                    infos.len()
                )
            }));
        };
        let name = info_name(info, known);
        let device = info
            .open()
            .wait()
            .map_err(|e| open_error(&name, "cannot open", &e))?;
        let iface = if cfg!(target_os = "linux") {
            device.detach_and_claim_interface(0).wait()
        } else {
            device.claim_interface(0).wait()
        }
        .map_err(|e| open_error(&name, "cannot claim interface 0", &e))?;
        let reset_requested = Arc::new(AtomicBool::new(false));
        let usb = NusbTransfer {
            device,
            iface: iface.clone(),
            reset_requested: Arc::clone(&reset_requested),
        };
        let dev = match RtlSdr::open(AnyUsb(Box::new(usb))) {
            Ok(d) => d,
            Err((-95, _)) => {
                return Err(Error::Unsupported(format!(
                    "{name}: its tuner (FC0012 or FC2580) is not supported"
                )));
            }
            Err((r, _)) => {
                return Err(Error::Device(format!(
                    "{name}: initialisation failed ({r})"
                )));
            }
        };
        // The driver reset the dongle: this handle is dead, the dongle comes back after re-enumeration.
        if reset_requested.load(Ordering::Relaxed) && tries < 3 {
            log::warn!("{name}: reset after its first register write failed; opening it again");
            drop(dev);
            std::thread::sleep(Duration::from_millis(500));
            continue;
        }
        let ep = iface
            .endpoint::<nusb::transfer::Bulk, nusb::transfer::In>(BULK_ENDPOINT)
            .map_err(|e| open_error(&name, "cannot open the sample endpoint 0x81", &e))?;
        let size = (cfg.transfer_size.max(512) / 512) * 512;
        let stream = NusbStream {
            ep,
            transfers: cfg.transfers.clamp(1, 64),
            size,
        };
        return Ok((dev, stream, name));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use onair_usb::fake::{FakeChip, FakeRtl};
    use std::sync::mpsc;

    /// Bytes from a channel; a closed channel is an unplugged dongle.
    struct ChanStream(mpsc::Receiver<Vec<u8>>);

    impl ByteStream for ChanStream {
        fn next_block(&mut self, sink: &mut dyn FnMut(&[u8])) -> std::result::Result<(), String> {
            match self.0.recv_timeout(Duration::from_millis(20)) {
                Ok(b) => {
                    sink(&b);
                    Ok(())
                }
                Err(mpsc::RecvTimeoutError::Timeout) => Ok(()),
                Err(mpsc::RecvTimeoutError::Disconnected) => {
                    Err("the RTL-SDR was unplugged".into())
                }
            }
        }
    }

    fn fake_source(chip: FakeChip, cfg: &RtlUsbConfig) -> (RtlUsbSource, mpsc::Sender<Vec<u8>>) {
        let mut f = FakeRtl::new(chip);
        if chip == FakeChip::R828D {
            f.vendor = "RTLSDRBlog";
            f.product = "Blog V4";
        }
        let dev = RtlSdr::open(AnyUsb(Box::new(f))).map_err(|e| e.0).unwrap();
        let (tx, rx) = mpsc::channel();
        let s = RtlUsbSource::start(dev, Box::new(ChanStream(rx)), "fake".into(), cfg).unwrap();
        (s, tx)
    }

    fn read_n(s: &mut RtlUsbSource, n: usize) -> Vec<Complex32> {
        let mut v = Vec::new();
        let mut buf = vec![Complex32::default(); 4096];
        let until = Instant::now() + Duration::from_secs(5);
        while v.len() < n && Instant::now() < until {
            let k = s.read(&mut buf).unwrap();
            v.extend_from_slice(&buf[..k]);
            if k == 0 {
                std::thread::sleep(Duration::from_millis(2));
            }
        }
        v
    }

    #[test]
    fn known_ids_and_names() {
        assert_eq!(KNOWN_DEVICES.len(), 42);
        assert_eq!(known_device(0x0bda, 0x2838), Some("Generic RTL2832U OEM"));
        assert_eq!(known_device(0x0bda, 0x2832), Some("Generic RTL2832U"));
        assert_eq!(known_device(0x1d50, 0x6089), None);
        assert_eq!(
            device_name(
                "Generic RTL2832U OEM",
                Some("RTLSDRBlog"),
                Some("Blog V4"),
                Some("00000001")
            ),
            "RTL-SDR Blog V4 (SN 00000001)"
        );
        assert_eq!(
            device_name("Generic RTL2832U OEM", None, Some("Blog V4"), None),
            "RTL-SDR Blog V4"
        );
        assert_eq!(
            device_name(
                "Generic RTL2832U OEM",
                Some("Realtek"),
                Some("RTL2838UHIDIR"),
                Some(" ")
            ),
            "Generic RTL2832U OEM"
        );
        assert_eq!(nearest_gain(&[0, 9, 14, 27, 496], 2.4), Some(27));
        assert_eq!(nearest_gain(&[0, 9, 14, 27, 496], 99.0), Some(496));
        assert_eq!(nearest_gain(&[], 10.0), None);
        let (ct, rc) = control_parts(onair_usb::transfer::REQ_VENDOR_IN);
        assert_eq!(ct, nusb::transfer::ControlType::Vendor);
        assert_eq!(rc, nusb::transfer::Recipient::Device);
    }

    #[test]
    fn listing_without_dongles_does_not_panic() {
        // no RTL-SDR in CI: empty, or whatever is plugged in on a developer's machine
        let v = list_rtl_devices();
        for (i, (n, name)) in v.iter().enumerate() {
            assert_eq!(*n, i as u32);
            assert!(!name.is_empty());
        }
        if v.is_empty() {
            assert!(matches!(RtlUsbSource::open(0), Err(Error::Device(_))));
        }
        assert!(RtlUsbSource::open(1000).is_err());
    }

    #[test]
    fn fake_dongle_streams_tunes_and_sets_gain() {
        for chip in [FakeChip::R820T, FakeChip::R828D, FakeChip::E4000] {
            let cfg = RtlUsbConfig {
                center: 433.92e6,
                gain: Some(30.0),
                ..RtlUsbConfig::default()
            };
            let (mut s, tx) = fake_source(chip, &cfg);
            assert_eq!(s.sample_rate(), 2_400_000.0);
            assert!((s.center_frequency() - 433.92e6).abs() < 1.0, "{chip:?}");
            assert!(s.is_realtime());
            assert!(s.describe().starts_with("fake ("), "{}", s.describe());
            // odd block sizes: the converter carries the odd byte
            let bytes: Vec<u8> = (0..10_000u32).map(|i| (i % 251) as u8).collect();
            for c in bytes.chunks(333) {
                tx.send(c.to_vec()).unwrap();
            }
            let got = read_n(&mut s, 5_000);
            assert_eq!(got.len(), 5_000);
            let mut want = Vec::new();
            crate::queue::cu8_to_complex(&bytes, &mut want);
            assert_eq!(got, want);

            assert_eq!(s.set_center_frequency(100.1e6).unwrap(), 100.1e6);
            assert_eq!(s.center_frequency(), 100.1e6);
            s.set_gain(None).unwrap();
            s.set_gain(Some(12.5)).unwrap();
            assert_eq!(s.set_sample_rate(2_048_000.0).unwrap(), 2_048_000.0);
            assert_eq!(s.sample_rate(), 2_048_000.0);
            assert!(s.set_sample_rate(500_000.0).is_err());
            s.set_ppm(5).unwrap();
            assert_eq!(s.dropped_samples(), 0);
        }
    }

    #[test]
    fn manual_gain_picks_a_tuner_step() {
        let cfg = RtlUsbConfig {
            gain: Some(29.0),
            ..RtlUsbConfig::default()
        };
        let (s, _tx) = fake_source(FakeChip::R820T, &cfg);
        let g = lock(&s.shared.dev).as_ref().unwrap().get_tuner_gain();
        assert_eq!(g, 297);
        assert_eq!(s.tuner(), Tuner::R820T);
    }

    #[test]
    fn unplug_is_a_device_error_and_full_queue_drops_oldest() {
        let cfg = RtlUsbConfig {
            buffer_samples: 100,
            ..RtlUsbConfig::default()
        };
        let (mut s, tx) = fake_source(FakeChip::R820T, &cfg);
        tx.send(vec![128; 300]).unwrap();
        let until = Instant::now() + Duration::from_secs(5);
        while s.buffered() < 100 && Instant::now() < until {
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(s.dropped_samples(), 50);
        drop(tx);
        let mut buf = vec![Complex32::default(); 1000];
        assert_eq!(s.read(&mut buf).unwrap(), 100);
        let until = Instant::now() + Duration::from_secs(5);
        let err = loop {
            match s.read(&mut buf) {
                Err(e) => break e,
                Ok(_) if Instant::now() > until => panic!("no error after unplug"),
                Ok(_) => std::thread::sleep(Duration::from_millis(5)),
            }
        };
        assert!(
            matches!(&err, Error::Device(m) if m.contains("unplugged")),
            "{err}"
        );
        assert!(s.describe().contains("stopped"));
    }

    #[test]
    fn stall_is_a_device_error() {
        let cfg = RtlUsbConfig {
            stall_timeout: Duration::from_millis(100),
            ..RtlUsbConfig::default()
        };
        let (mut s, _tx) = fake_source(FakeChip::R820T, &cfg);
        std::thread::sleep(Duration::from_millis(400));
        let mut buf = vec![Complex32::default(); 10];
        assert!(matches!(s.read(&mut buf), Err(Error::Device(m)) if m.contains("no samples")));
    }

    #[test]
    fn dead_dongle_control_errors() {
        let cfg = RtlUsbConfig::default();
        let (mut s, _tx) = fake_source(FakeChip::R820T, &cfg);
        // make every transfer fail from now on
        lock(&s.shared.dev).as_mut().unwrap().transport().0 = Box::new(Dead);
        assert!(matches!(
            s.set_center_frequency(99e6),
            Err(Error::Device(_))
        ));
        assert!(s.set_sample_rate(1_000_000.0).is_err());
        // the old frequency is kept
        assert!((s.center_frequency() - 100e6).abs() < 1.0);
    }

    struct Dead;
    impl UsbTransfer for Dead {
        fn control_in(&mut self, _: u8, _: u8, _: u16, _: u16, _: &mut [u8], _: u32) -> i32 {
            code::NO_DEVICE
        }
        fn control_out(&mut self, _: u8, _: u8, _: u16, _: u16, _: &[u8], _: u32) -> i32 {
            code::NO_DEVICE
        }
        fn bulk_read(&mut self, _: u8, _: &mut [u8], _: u32) -> i32 {
            code::NO_DEVICE
        }
    }
}
