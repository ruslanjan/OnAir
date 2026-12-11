// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The radios that can transmit (`txRadios` of `app/panels/tx_ui.cpp`). Only a radio with a transmitter is
//! offered as "Radio"; a receive-only radio (an RTL-SDR, an Airspy) is counted and hidden.

use rusty_air_sdr_sdr::DeviceInfo;

/// The drivers of `rusty_air_sdr_sdr::open_sink` that are radios with a transmitter (driver key, kind).
pub const TX_DRIVERS: &[(&str, &str)] = &[("hackrf", "HackRF")];

/// True when the driver can open a radio for transmitting.
pub fn can_transmit(driver: &str) -> bool {
    TX_DRIVERS.iter().any(|(d, _)| *d == driver)
}

/// The radios found.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RadioList {
    /// Radios that can transmit.
    pub tx: Vec<DeviceInfo>,
    /// The names of the receive-only radios (not offered).
    pub receive_only: Vec<String>,
}

/// Split the radios into those that can transmit and the receive-only ones.
pub fn split(found: Vec<DeviceInfo>, rtl: Vec<String>) -> RadioList {
    let (tx, rx): (Vec<_>, Vec<_>) = found.into_iter().partition(|d| can_transmit(&d.driver));
    let mut receive_only: Vec<String> = rx.into_iter().map(|d| d.name).collect();
    receive_only.extend(rtl);
    RadioList { tx, receive_only }
}

/// Look for radios now (USB). Can take about one second: call it from a worker thread.
pub fn find_radios() -> RadioList {
    let rtl = rusty_air_sdr_source::list_rtl_devices()
        .into_iter()
        .map(|(_, n)| format!("RTL-SDR {n}"))
        .collect();
    split(rusty_air_sdr_sdr::list_devices(), rtl)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dev(driver: &str, name: &str) -> DeviceInfo {
        DeviceInfo {
            driver: driver.into(),
            args: String::new(),
            name: name.into(),
        }
    }

    #[test]
    fn receive_only_radios_are_not_offered() {
        let l = split(
            vec![dev("airspy", "Airspy"), dev("hackrf", "HackRF One 925f")],
            vec!["RTL-SDR 0".into()],
        );
        assert_eq!(l.tx, vec![dev("hackrf", "HackRF One 925f")]);
        assert_eq!(
            l.receive_only,
            vec!["Airspy".to_string(), "RTL-SDR 0".to_string()]
        );
        assert!(can_transmit("hackrf"));
        assert!(!can_transmit("rtlsdr") && !can_transmit("airspy") && !can_transmit("bluefile"));
    }
}
