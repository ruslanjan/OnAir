// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

fn transfer_code(e: &nusb::transfer::TransferError) -> i32 {
    use nusb::transfer::TransferError as T;
    match e {
        T::Disconnected => code::NO_DEVICE,
        T::Cancelled => code::TIMEOUT,
        T::Stall => code::PIPE,
        _ => code::IO,
    }
}

pub(super) fn control_parts(
    request_type: u8,
) -> (nusb::transfer::ControlType, nusb::transfer::Recipient) {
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

impl Default for RtlUsbConfig {
    fn default() -> Self {
        RtlUsbConfig {
            sample_rate: 2_400_000,
            center: 100e6,
            gain: None,
            ppm: 0,
            buffer_samples: 1 << 21,
            transfers: 15,
            // 49 152 bytes are 10 ms at 2.4 MS/s: the spectrum gets samples
            // in small, even pieces (262 144 bytes came in steps of 55 ms)
            transfer_size: 3 * 32 * 512,
            stall_timeout: Duration::from_secs(3),
            radio: rusty_air_sdr_core::RadioSettings::default(),
        }
    }
}

pub(super) fn reader(sh: Arc<Shared>, mut stream: Box<dyn ByteStream>) {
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

pub(super) fn tuner_name(t: Tuner) -> &'static str {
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

pub(super) fn freq_u32(f: Hz) -> u32 {
    if f.is_finite() {
        f.round().clamp(0.0, f64::from(u32::MAX)) as u32
    } else {
        0
    }
}

/// The tuner step nearest to `db`, in tenths of a dB.
pub(super) fn nearest_gain(gains: &[i32], db: f32) -> Option<i32> {
    let want = if db.is_finite() {
        (db * 10.0).round() as i32
    } else {
        0
    };
    gains.iter().copied().min_by_key(|g| (g - want).abs())
}

/// Calls `f`; a negative result is tried once more after a short wait.
pub(super) fn retry_once(
    dev: &mut Dev,
    what: &str,
    mut f: impl FnMut(&mut Dev) -> i32,
) -> Result<i32> {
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

pub(super) fn apply_gain(dev: &mut Dev, db: Option<f32>) -> Result<()> {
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
pub(super) fn reported_rate(s: &Settings) -> f64 {
    if s.rate.abs_diff(s.real_rate) <= 2 {
        f64::from(s.rate)
    } else {
        f64::from(s.real_rate)
    }
}
