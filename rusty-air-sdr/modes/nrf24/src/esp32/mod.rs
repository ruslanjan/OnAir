// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ESP32 radio: an ESP32 board with an nRF24L01+ module on USB in place
//! of an SDR (port of `core/src/esp32` and the wire protocol of
//! `firmware/esp32/rusty_air_sdr_esp32/rusty_air_sdr_wire.h`; the firmware is the C++
//! program's, unchanged). Receive nRF24 packets, BLE advertising, 802.15.4,
//! CC1101 packets and WiFi networks (observation only); send nRF24 packets
//! after the user's Arm.

mod radio;
mod state;
#[cfg(test)]
mod tests;
pub mod wire;

pub use radio::{BleParams, Nrf24Params, Port, Radio, TX_WARNING, WifiParams};
pub use state::{
    BleAdv, Cc1101Packet, DeviceInfo, Ieee154Frame, NrfFrame, State, WifiAp, WifiClient, auth_name,
    mac_str, vendor_of,
};
