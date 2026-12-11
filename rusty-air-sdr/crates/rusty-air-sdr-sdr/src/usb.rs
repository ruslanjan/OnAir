// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! USB access for the native drivers over the pure-Rust `nusb` stack: vendor
//! control requests ([`Control`]), the sample stream on a bulk IN endpoint
//! ([`ByteStream`]) and the transmit stream on a bulk OUT endpoint
//! ([`ByteSink`]). The drivers only see these traits, so the tests run them
//! against fake devices.

use crate::feed::ByteStream;
use rusty_air_sdr_core::{Error, Result};
use rusty_air_sdr_source::usbhost::{self, OpenError, UsbInfo};
use std::time::{Duration, Instant};

/// Vendor control requests to the device (recipient: device).
pub trait Control: Send {
    /// Device to host: reads up to `len` bytes.
    fn vendor_in(
        &mut self,
        request: u8,
        value: u16,
        index: u16,
        len: usize,
    ) -> std::result::Result<Vec<u8>, String>;
    /// Host to device: sends `data`.
    fn vendor_out(
        &mut self,
        request: u8,
        value: u16,
        index: u16,
        data: &[u8],
    ) -> std::result::Result<(), String>;
}

/// The transmit side of a bulk OUT endpoint.
pub trait ByteSink: Send {
    /// Sends `data` or a part of it; returns the count taken (0 = the device
    /// takes nothing now). Waits at most about 50 ms.
    fn send(&mut self, data: &[u8]) -> std::result::Result<usize, String>;
    /// Waits until everything sent has left (at most about 1 s).
    fn flush(&mut self) -> std::result::Result<(), String>;
}

/// A USB device that a driver may open.
#[derive(Debug, Clone)]
pub struct Found {
    pub info: UsbInfo,
    pub vid: u16,
    pub pid: u16,
    pub serial: String,
    pub product: String,
}

/// The devices with vendor id `vid` and a product id in `pids`, in a stable
/// order (bus, port). Empty when USB cannot be read.
pub fn find(ids: &[(u16, u16)]) -> Vec<Found> {
    let Ok(list) = usbhost::list() else {
        return Vec::new();
    };
    list.into_iter()
        .filter(|d| ids.contains(&(d.vendor_id, d.product_id)))
        .map(|d| Found {
            vid: d.vendor_id,
            pid: d.product_id,
            serial: d.serial.as_deref().unwrap_or("").trim().to_owned(),
            product: d.product.as_deref().unwrap_or("").trim().to_owned(),
            info: d,
        })
        .collect()
}

/// True when `serial` ends with `want` (case does not matter), as the vendor
/// tools match a short serial. An empty `want` matches all.
pub fn serial_matches(serial: &str, want: &str) -> bool {
    let want = want.trim().trim_start_matches("0x").to_ascii_lowercase();
    want.is_empty() || serial.to_ascii_lowercase().ends_with(&want)
}

/// Picks the device: by `serial=` (its end), else by `index=` (from 0).
pub fn pick<'a>(
    found: &'a [Found],
    serial: Option<&str>,
    index: usize,
    kind: &str,
) -> Result<&'a Found> {
    if found.is_empty() {
        return Err(Error::Device(format!("no {kind} found on USB")));
    }
    match serial {
        Some(s) => found
            .iter()
            .find(|f| serial_matches(&f.serial, s))
            .ok_or_else(|| Error::Device(format!("no {kind} with serial number {s} on USB"))),
        None => found.get(index).ok_or_else(|| {
            Error::Device(format!(
                "no {kind} number {index} on USB ({} found, numbered from 0)",
                found.len()
            ))
        }),
    }
}

fn open_error(name: &str, what: &str, e: &OpenError) -> Error {
    Error::Device(format!(
        "{name}: {what}: {e}; {}",
        usbhost::access_hint(e, "radio")
    ))
}

/// An opened device with one claimed interface.
#[derive(Clone)]
pub struct UsbDev {
    pub device: nusb::Device,
    pub iface: nusb::Interface,
    pub name: String,
}

impl UsbDev {
    /// Opens `f` and claims interface `iface` (on Linux a kernel driver is detached first).
    pub fn open(f: &Found, iface: u8, name: &str) -> Result<UsbDev> {
        let device = f
            .info
            .open()
            .map_err(|e| open_error(name, "cannot open", &e))?;
        let i = usbhost::claim(&device, iface)
            .map_err(|e| open_error(name, &format!("cannot claim interface {iface}"), &e))?;
        Ok(UsbDev {
            device,
            iface: i,
            name: name.to_owned(),
        })
    }

    /// Selects an alternate setting of the claimed interface.
    pub fn set_alt(&self, alt: u8) -> Result<()> {
        use nusb::MaybeFuture;
        self.iface.set_alt_setting(alt).wait().map_err(|e| {
            open_error(
                &self.name,
                &format!("cannot select alternate setting {alt}"),
                &e.into(),
            )
        })
    }

    /// The sample stream on bulk IN endpoint `ep`: `transfers` transfers of
    /// `size` bytes (rounded to the packet size) kept queued.
    pub fn bulk_in(&self, ep: u8, transfers: usize, size: usize) -> Result<Box<dyn ByteStream>> {
        let e = self
            .iface
            .endpoint::<nusb::transfer::Bulk, nusb::transfer::In>(ep)
            .map_err(|e| open_error(&self.name, &format!("cannot open endpoint {ep:#04x}"), &e.into()))?;
        let mps = e.max_packet_size().max(1);
        Ok(Box::new(BulkIn {
            ep: e,
            transfers: transfers.clamp(1, 64),
            size: (size.max(mps) / mps) * mps,
            name: self.name.clone(),
        }))
    }

    /// The transmit stream on bulk OUT endpoint `ep`.
    pub fn bulk_out(&self, ep: u8, transfers: usize) -> Result<Box<dyn ByteSink>> {
        let e = self
            .iface
            .endpoint::<nusb::transfer::Bulk, nusb::transfer::Out>(ep)
            .map_err(|e| open_error(&self.name, &format!("cannot open endpoint {ep:#04x}"), &e.into()))?;
        Ok(Box::new(BulkOut {
            ep: e,
            transfers: transfers.clamp(1, 64),
            name: self.name.clone(),
        }))
    }
}

fn transfer_text(e: &nusb::transfer::TransferError) -> String {
    use nusb::transfer::TransferError as T;
    match e {
        T::Disconnected => "the radio was unplugged".to_owned(),
        T::Stall => "the radio refused the request".to_owned(),
        T::Cancelled => "timed out".to_owned(),
        T::Unknown(code) => os_error_text(*code, cfg!(windows)),
        e => format!("USB transfer failed: {e}"),
    }
}

/// An error number of the system that `nusb` has no name for.
fn os_error_text(code: u32, windows: bool) -> String {
    let name = match (windows, code) {
        (true, 1) => "Windows does not support this request with the installed USB driver (error 1, ERROR_INVALID_FUNCTION); install the WinUSB driver for the radio with Zadig",
        (true, 5) => "Windows denied access to the radio (error 5, ERROR_ACCESS_DENIED); close other radio programs",
        (true, 87) => "Windows rejected the USB request as invalid (error 87, ERROR_INVALID_PARAMETER); the request did not reach the radio",
        (true, 995) => "the request was cancelled (error 995, ERROR_OPERATION_ABORTED)",
        _ => return format!("USB transfer failed with system error {code}"),
    };
    name.to_owned()
}

const CONTROL_TIMEOUT: Duration = Duration::from_millis(1000);

impl Control for UsbDev {
    fn vendor_in(
        &mut self,
        request: u8,
        value: u16,
        index: u16,
        len: usize,
    ) -> std::result::Result<Vec<u8>, String> {
        use nusb::MaybeFuture;
        use nusb::transfer::{ControlIn, ControlType, Recipient};
        self.iface
            .control_in(
                ControlIn {
                    control_type: ControlType::Vendor,
                    recipient: Recipient::Device,
                    request,
                    value,
                    index,
                    length: len.min(usize::from(u16::MAX)) as u16,
                },
                CONTROL_TIMEOUT,
            )
            .wait()
            .map_err(|e| transfer_text(&e))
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
        self.iface
            .control_out(
                ControlOut {
                    control_type: ControlType::Vendor,
                    recipient: Recipient::Device,
                    request,
                    value,
                    index,
                    data,
                },
                CONTROL_TIMEOUT,
            )
            .wait()
            .map_err(|e| transfer_text(&e))
    }
}

struct BulkIn {
    ep: nusb::Endpoint<nusb::transfer::Bulk, nusb::transfer::In>,
    transfers: usize,
    size: usize,
    name: String,
}

impl ByteStream for BulkIn {
    fn next_block(&mut self, sink: &mut dyn FnMut(&[u8])) -> std::result::Result<(), String> {
        while self.ep.pending() < self.transfers {
            let b = self.ep.allocate(self.size);
            self.ep.submit(b);
        }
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
            Err(e) => Err(format!("{}: {}", self.name, transfer_text(&e))),
        }
    }
}

impl Drop for BulkIn {
    fn drop(&mut self) {
        self.ep.cancel_all();
        let until = Instant::now() + Duration::from_secs(1);
        while self.ep.pending() > 0 && Instant::now() < until {
            let _ = self.ep.wait_next_complete(Duration::from_millis(100));
        }
    }
}

struct BulkOut {
    ep: nusb::Endpoint<nusb::transfer::Bulk, nusb::transfer::Out>,
    transfers: usize,
    name: String,
}

impl BulkOut {
    fn reap(&mut self, wait: Duration) -> std::result::Result<bool, String> {
        if self.ep.pending() == 0 {
            return Ok(false);
        }
        match self.ep.wait_next_complete(wait) {
            None => Ok(false),
            Some(c) => match c.status {
                Ok(()) => Ok(true),
                Err(e) => Err(format!("{}: {}", self.name, transfer_text(&e))),
            },
        }
    }
}

impl ByteSink for BulkOut {
    fn send(&mut self, data: &[u8]) -> std::result::Result<usize, String> {
        while self.reap(Duration::ZERO)? {}
        if self.ep.pending() >= self.transfers && !self.reap(Duration::from_millis(50))? {
            return Ok(0);
        }
        let mut b = self.ep.allocate(data.len());
        b.extend_from_slice(data);
        self.ep.submit(b);
        Ok(data.len())
    }

    fn flush(&mut self) -> std::result::Result<(), String> {
        let until = Instant::now() + Duration::from_secs(1);
        while self.ep.pending() > 0 && Instant::now() < until {
            self.reap(Duration::from_millis(100))?;
        }
        if self.ep.pending() > 0 {
            self.ep.cancel_all();
        }
        Ok(())
    }
}

impl Drop for BulkOut {
    fn drop(&mut self) {
        self.ep.cancel_all();
        let until = Instant::now() + Duration::from_secs(1);
        while self.ep.pending() > 0 && Instant::now() < until {
            let _ = self.ep.wait_next_complete(Duration::from_millis(100));
        }
    }
}

/// Fakes for the driver tests: a recorded control log and a channel stream.
#[cfg(test)]
pub mod fake {
    use super::*;
    use std::sync::mpsc;
    use std::sync::{Arc, Mutex};

    /// One control request a fake device saw.
    #[derive(Debug, Clone, PartialEq, Eq)]
    pub struct Req {
        pub dir_in: bool,
        pub request: u8,
        pub value: u16,
        pub index: u16,
        pub data: Vec<u8>,
    }

    /// The log of a fake device (shared with the test).
    pub type Log = Arc<Mutex<Vec<Req>>>;

    /// Bytes from a channel; a closed channel is an unplugged radio.
    pub struct ChanStream(pub mpsc::Receiver<Vec<u8>>);

    impl ByteStream for ChanStream {
        fn next_block(&mut self, sink: &mut dyn FnMut(&[u8])) -> std::result::Result<(), String> {
            match self.0.recv_timeout(Duration::from_millis(20)) {
                Ok(b) => {
                    sink(&b);
                    Ok(())
                }
                Err(mpsc::RecvTimeoutError::Timeout) => Ok(()),
                Err(mpsc::RecvTimeoutError::Disconnected) => Err("the radio was unplugged".into()),
            }
        }
    }

    /// A sink that keeps what it gets; takes at most `cap` bytes in total.
    pub struct VecSink {
        pub got: Arc<Mutex<Vec<u8>>>,
        pub cap: usize,
    }

    impl ByteSink for VecSink {
        fn send(&mut self, data: &[u8]) -> std::result::Result<usize, String> {
            let mut g = crate::feed::lock(&self.got);
            let n = data.len().min(self.cap.saturating_sub(g.len()));
            g.extend_from_slice(&data[..n]);
            Ok(n)
        }
        fn flush(&mut self) -> std::result::Result<(), String> {
            Ok(())
        }
    }

    pub fn log_of(l: &Log) -> Vec<Req> {
        crate::feed::lock(l).clone()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn serials_and_pick() {
        assert!(serial_matches("0000000000000000a06063c8234e925f", "925F"));
        assert!(serial_matches("abc", ""));
        assert!(!serial_matches("abc", "abd"));
        assert!(serial_matches("A0B1", "0xa0b1"));
        assert!(pick(&[], None, 0, "HackRF").is_err());
        // list without radios does not panic
        let _ = find(&[(0x1d50, 0x6089)]);
    }

    #[test]
    fn system_errors_have_names() {
        use nusb::transfer::TransferError as T;
        let t = os_error_text(87, true);
        assert!(t.contains("ERROR_INVALID_PARAMETER") && !t.contains("unknown"), "{t}");
        assert_eq!(os_error_text(87, false), "USB transfer failed with system error 87");
        assert_eq!(os_error_text(4321, true), "USB transfer failed with system error 4321");
        assert!(!transfer_text(&T::Unknown(87)).contains("unknown"));
    }
}
