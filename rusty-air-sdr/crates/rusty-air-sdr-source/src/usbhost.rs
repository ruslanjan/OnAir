// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The USB devices of the computer, behind one small interface.
//!
//! On Windows, Linux and macOS the list and the open come from `nusb`.
//! Android does not let an app read the USB bus: the app asks the system
//! (`UsbManager`) for the devices, the user allows access, and the system
//! gives a file descriptor. The Android app registers a [`UsbHost`] that
//! does these steps ([`set_host`]); `nusb` then runs on the file descriptor.

use std::fmt;

/// One USB device that a driver can open.
#[derive(Debug, Clone)]
pub struct UsbInfo {
    pub vendor_id: u16,
    pub product_id: u16,
    pub manufacturer: Option<String>,
    pub product: Option<String>,
    pub serial: Option<String>,
    /// The position on the bus; the sort key of a stable device order.
    pub place: (String, Vec<u8>, u8),
    handle: Handle,
}

#[derive(Debug, Clone)]
enum Handle {
    #[cfg(not(target_os = "android"))]
    Native(Box<nusb::DeviceInfo>),
    /// The device name of the system's USB service (Android: `/dev/bus/usb/001/002`).
    #[cfg(any(target_os = "android", target_os = "linux"))]
    Host(String),
}

/// An error of [`UsbInfo::open`] or of a later `nusb` call.
#[derive(Debug)]
pub struct OpenError {
    pub text: String,
    /// The `nusb` error class, when the error came from `nusb`.
    pub kind: Option<nusb::ErrorKind>,
}

impl fmt::Display for OpenError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.text)
    }
}

impl From<nusb::Error> for OpenError {
    fn from(e: nusb::Error) -> Self {
        OpenError {
            text: e.to_string(),
            kind: Some(e.kind()),
        }
    }
}

/// A device in the list of a [`UsbHost`].
#[derive(Debug, Clone, Default)]
pub struct HostDevice {
    /// The name that [`UsbHost::open`] takes.
    pub name: String,
    pub vendor_id: u16,
    pub product_id: u16,
    pub manufacturer: Option<String>,
    pub product: Option<String>,
    pub serial: Option<String>,
}

/// The USB service of a system that gives file descriptors (Android).
#[cfg(any(target_os = "android", target_os = "linux"))]
pub trait UsbHost: Send + Sync {
    /// The devices connected now.
    fn list(&self) -> Result<Vec<HostDevice>, String>;
    /// Opens the device `name`. When the user must first allow access, the
    /// host shows the system dialog and returns an `Err` that says so.
    fn open(&self, name: &str) -> Result<std::os::fd::OwnedFd, String>;
}

#[cfg(any(target_os = "android", target_os = "linux"))]
static HOST: std::sync::OnceLock<Box<dyn UsbHost>> = std::sync::OnceLock::new();

/// Registers the USB service (once, at the start of the Android app).
/// On Linux a registered host adds its devices to the list (used by tests).
#[cfg(any(target_os = "android", target_os = "linux"))]
pub fn set_host(host: Box<dyn UsbHost>) {
    if HOST.set(host).is_err() {
        log::warn!("the USB host service is already set");
    }
}

#[cfg(any(target_os = "android", target_os = "linux"))]
fn host_devices() -> Result<Vec<UsbInfo>, String> {
    let Some(h) = HOST.get() else {
        return Ok(Vec::new());
    };
    Ok(h.list()?
        .into_iter()
        .map(|d| UsbInfo {
            vendor_id: d.vendor_id,
            product_id: d.product_id,
            manufacturer: d.manufacturer,
            product: d.product,
            serial: d.serial,
            place: (d.name.clone(), Vec::new(), 0),
            handle: Handle::Host(d.name),
        })
        .collect())
}

#[cfg(not(target_os = "android"))]
fn native_devices() -> Result<Vec<UsbInfo>, String> {
    use nusb::MaybeFuture;
    let list = nusb::list_devices()
        .wait()
        .map_err(|e| format!("cannot list USB devices: {e}"))?;
    Ok(list
        .map(|d| UsbInfo {
            vendor_id: d.vendor_id(),
            product_id: d.product_id(),
            manufacturer: d.manufacturer_string().map(str::to_owned),
            product: d.product_string().map(str::to_owned),
            serial: d.serial_number().map(str::to_owned),
            place: (
                d.bus_id().to_owned(),
                d.port_chain().to_vec(),
                d.device_address(),
            ),
            handle: Handle::Native(Box::new(d)),
        })
        .collect())
}

/// The USB devices connected now, in a stable order (bus, then port).
pub fn list() -> Result<Vec<UsbInfo>, String> {
    let mut v: Vec<UsbInfo> = Vec::new();
    #[cfg(not(target_os = "android"))]
    v.extend(native_devices()?);
    #[cfg(any(target_os = "android", target_os = "linux"))]
    v.extend(host_devices()?);
    v.sort_by(|a, b| a.place.cmp(&b.place));
    Ok(v)
}

impl UsbInfo {
    /// Opens the device.
    pub fn open(&self) -> Result<nusb::Device, OpenError> {
        use nusb::MaybeFuture;
        match &self.handle {
            #[cfg(not(target_os = "android"))]
            Handle::Native(info) => Ok(info.open().wait()?),
            #[cfg(any(target_os = "android", target_os = "linux"))]
            Handle::Host(name) => {
                let host = HOST.get().ok_or_else(|| OpenError {
                    text: "the USB service of the system is not available".to_owned(),
                    kind: None,
                })?;
                let fd = host
                    .open(name)
                    .map_err(|text| OpenError { text, kind: None })?;
                Ok(nusb::Device::from_fd(fd).wait()?)
            }
        }
    }
}

/// Claims interface `iface` of an opened device. On Linux a kernel driver
/// (for example the DVB-T driver of an RTL-SDR) is detached first; Android
/// has done that when it opened the device.
pub fn claim(device: &nusb::Device, iface: u8) -> Result<nusb::Interface, OpenError> {
    use nusb::MaybeFuture;
    let r = if cfg!(target_os = "linux") {
        device.detach_and_claim_interface(iface).wait()
    } else {
        device.claim_interface(iface).wait()
    };
    Ok(r?)
}

/// What to do about an error opening or claiming a radio. `radio` is the
/// word for the device in the text ("dongle", "radio").
pub fn access_hint(e: &OpenError, radio: &str) -> String {
    use nusb::ErrorKind as K;
    if cfg!(target_os = "android") {
        return match e.kind {
            Some(K::Busy) => format!("another app has the {radio} open; close it"),
            Some(K::Disconnected | K::NotFound) => {
                format!("the {radio} went away; connect it again")
            }
            _ => format!("allow USB access for the {radio} and check the USB OTG cable"),
        };
    }
    if cfg!(windows) {
        return match e.kind {
            Some(K::Busy) => format!("another program has the {radio} open; close it"),
            _ => "no access or wrong driver: install the WinUSB driver with Zadig".to_owned(),
        };
    }
    match e.kind {
        Some(K::Busy) => format!("another program (or a kernel driver) has the {radio}; close it"),
        Some(K::PermissionDenied) => format!(
            "no access: install the udev rules (packaging/linux/60-rusty-air-sdr-sdr.rules) and plug the {radio} in again"
        ),
        Some(K::Disconnected | K::NotFound) => {
            format!("the {radio} went away; plug it in again")
        }
        _ => "check the USB connection and the driver".to_owned(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn list_does_not_panic_without_devices() {
        let _ = list();
    }

    #[test]
    fn hints_name_the_radio() {
        let e = OpenError {
            text: "x".into(),
            kind: Some(nusb::ErrorKind::Busy),
        };
        assert!(access_hint(&e, "dongle").contains("dongle"));
        let e = OpenError {
            text: "x".into(),
            kind: None,
        };
        assert!(!access_hint(&e, "radio").is_empty());
    }
}
