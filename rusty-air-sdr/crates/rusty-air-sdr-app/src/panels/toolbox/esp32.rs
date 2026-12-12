// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tools > nRF24 / ESP32 radio (port of `app/esp32/esp32_ui.cpp`): an
//! ESP32 board on USB as a receiver of nRF24 packets, Bluetooth LE
//! advertising, 802.15.4 frames, CC1101 packets and WiFi networks
//! (observation only). The back end is `rusty_air_sdr_mode_nrf24::esp32`. An nRF24
//! packet is sent only after the user sets Arm.

use crate::panels::{Panel, PanelCtx, PanelGroup};
use egui::{RichText, Ui};
use rusty_air_sdr_mode_nrf24::esp32::{BleParams, Nrf24Params, Port, Radio, State, TX_WARNING, WifiParams, wire};
use rusty_air_sdr_rig::link::Link;
use serde::{Deserialize, Serialize};
use std::time::Duration;

/// The radios of the board, in the order of the selector.
pub(super) const RADIOS: [(u8, &str); 5] = [
    (wire::RADIO_NRF24, "nRF24"),
    (wire::RADIO_BLE, "Bluetooth LE"),
    (wire::RADIO_WIFI, "WiFi"),
    (wire::RADIO_IEEE802154, "802.15.4"),
    (wire::RADIO_CC1101, "CC1101"),
];

/// A serial link as the port of the radio.
struct LinkPort(Box<dyn Link>);

impl Port for LinkPort {
    fn write(&mut self, data: &[u8]) -> std::io::Result<()> {
        self.0.send(data)
    }
    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> std::io::Result<usize> {
        self.0.recv(buf, timeout)
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct Saved {
    /// Empty: try each serial port.
    pub port: String,
    pub baud: u32,
    pub radio: u8,
    pub nrf_channel: u8,
    pub nrf_rate: u32,
    pub nrf_addr: String,
    pub nrf_crc: u8,
    pub nrf_auto_ack: bool,
    pub nrf_retry_delay: u8,
    pub nrf_retries: u8,
    pub nrf_payload: u8,
    pub nrf_power: u8,
    pub nrf_promiscuous: bool,
    pub ble_mask: u8,
    pub ble_active: bool,
    pub ble_power: u8,
    pub wifi_scan: bool,
    pub wifi_channel: u8,
    pub wifi_hop_ms: u16,
    pub ieee_channel: u8,
}

impl Default for Saved {
    fn default() -> Self {
        let n = Nrf24Params::default();
        let (b, w) = (BleParams::default(), WifiParams::default());
        Saved {
            port: String::new(),
            baud: 115_200,
            radio: wire::RADIO_NRF24,
            nrf_channel: n.channel,
            nrf_rate: n.rate_kbps,
            nrf_addr: hex(&n.address),
            nrf_crc: n.crc_bits,
            nrf_auto_ack: n.auto_ack,
            nrf_retry_delay: n.retry_delay,
            nrf_retries: n.retry_count,
            nrf_payload: n.payload_len,
            nrf_power: n.power,
            nrf_promiscuous: n.promiscuous,
            ble_mask: b.channel_mask,
            ble_active: b.active_scan,
            ble_power: b.power,
            wifi_scan: w.scan,
            wifi_channel: w.channel,
            wifi_hop_ms: w.hop_ms,
            ieee_channel: 11,
        }
    }
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02X}")).collect()
}

/// Hex text ("E7 E7 e7", "E7E7E7") to bytes; `None` when it is not hex.
pub(super) fn parse_hex(s: &str) -> Option<Vec<u8>> {
    let t: String = s.chars().filter(|c| !c.is_whitespace() && *c != ':').collect();
    if !t.len().is_multiple_of(2) || !t.is_ascii() {
        return None;
    }
    (0..t.len()).step_by(2).map(|i| u8::from_str_radix(&t[i..i + 2], 16).ok()).collect()
}

impl Saved {
    /// The nRF24 settings; `None` when the address is not 3 to 5 hex bytes.
    pub(super) fn nrf(&self) -> Option<Nrf24Params> {
        let a = parse_hex(&self.nrf_addr).filter(|a| (3..=5).contains(&a.len()))?;
        let mut address = [0u8; 5];
        address[..a.len()].copy_from_slice(&a);
        Some(Nrf24Params {
            channel: self.nrf_channel.min(125),
            rate_kbps: self.nrf_rate,
            addr_width: a.len() as u8,
            address,
            crc_bits: self.nrf_crc,
            auto_ack: self.nrf_auto_ack,
            retry_delay: self.nrf_retry_delay.min(15),
            retry_count: self.nrf_retries.min(15),
            payload_len: self.nrf_payload.min(32),
            power: self.nrf_power.min(3),
            promiscuous: self.nrf_promiscuous,
        })
    }
}

pub(crate) struct Esp32Panel {
    pub(super) s: Saved,
    radio: Radio,
    pub(super) ports: Vec<String>,
    pub(super) listening: bool,
    pub(super) armed: bool,
    pub(super) tx_text: String,
    tx_as_text: bool,
    tx_no_ack: bool,
    pub(super) msg: String,
}

impl Esp32Panel {
    pub(crate) fn new() -> Self {
        Esp32Panel {
            s: Saved::default(),
            radio: Radio::new(),
            ports: Vec::new(),
            listening: false,
            armed: false,
            tx_text: String::new(),
            tx_as_text: false,
            tx_no_ack: false,
            msg: String::new(),
        }
    }

    fn connect(&mut self) {
        let list = if self.s.port.is_empty() { rusty_air_sdr_rig::link::serial_ports() } else { vec![self.s.port.clone()] };
        if list.is_empty() {
            self.msg = "No USB serial port found. Plug the ESP32 in (a USB-serial driver may be needed).".into();
            return;
        }
        let mut errs = Vec::new();
        for p in list {
            match rusty_air_sdr_rig::link::serial(&p, self.s.baud) {
                Ok(l) => match self.radio.connect(Box::new(LinkPort(l)), &p) {
                    Ok(()) => {
                        self.msg = format!("Connected on {p}");
                        return;
                    }
                    Err(e) => errs.push(format!("{p}: {e}")),
                },
                Err(e) => errs.push(e.to_string()),
            }
        }
        self.msg = errs.join("; ");
    }

    fn disconnect(&mut self) {
        self.radio.disconnect();
        self.listening = false;
        self.armed = false;
    }

    /// Send the settings of the selected radio, then listen on it.
    fn listen(&mut self) {
        let r = match self.s.radio {
            wire::RADIO_NRF24 => match self.s.nrf() {
                Some(p) => self.radio.configure_nrf24(&p),
                None => Err("the address must be 3 to 5 bytes of hex".into()),
            },
            wire::RADIO_BLE => self.radio.configure_ble(&BleParams {
                advertise: false,
                channel_mask: self.s.ble_mask & 7,
                active_scan: self.s.ble_active,
                power: self.s.ble_power.min(7),
            }),
            wire::RADIO_WIFI => self.radio.configure_wifi(&WifiParams {
                scan: self.s.wifi_scan,
                channel: self.s.wifi_channel.min(14),
                hop_ms: self.s.wifi_hop_ms,
            }),
            wire::RADIO_IEEE802154 => self.radio.configure_ieee802154(self.s.ieee_channel, true),
            _ => Ok(()),
        }
        .and_then(|()| self.radio.start(self.s.radio));
        match r {
            Ok(()) => self.listening = true,
            Err(e) => self.msg = e,
        }
    }

    fn stop(&mut self) {
        if let Err(e) = self.radio.stop() {
            self.msg = e;
        }
        self.listening = false;
    }

    fn send(&mut self) {
        let data = if self.tx_as_text { Some(self.tx_text.as_bytes().to_vec()) } else { parse_hex(&self.tx_text) };
        let Some(data) = data else {
            self.msg = "The payload is not valid hex.".into();
            return;
        };
        self.msg = match self.radio.send_nrf24(&data, self.tx_no_ack) {
            Ok(()) => "sent".into(),
            Err(e) => e,
        };
    }
}

impl Panel for Esp32Panel {
    fn id(&self) -> &'static str {
        "toolbox_esp32"
    }
    fn title(&self) -> &str {
        "nRF24 / ESP32 radio"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let st = self.radio.snapshot();
        let on = st.info.connected;
        if !on {
            self.listening = false;
            self.armed = false;
        } else {
            ui.ctx().request_repaint_after(Duration::from_millis(250));
        }
        ui.weak("An ESP32 board on USB (with an nRF24L01+ module for 2.4 GHz packets) as a receiver. Firmware: firmware/esp32. Not yet tried on a real board.");
        self.connection_ui(ui, &st);
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
        ui.separator();
        ui.horizontal(|ui| {
            for (id, name) in RADIOS {
                ui.selectable_value(&mut self.s.radio, id, name);
            }
        });
        ui.add_enabled_ui(on, |ui| {
            ui.horizontal(|ui| {
                if !self.listening && ui.button("Listen").clicked() {
                    self.listen();
                }
                if self.listening && ui.button("Stop").clicked() {
                    self.stop();
                }
                if ui.button("Clear").clicked() {
                    self.radio.with_state(|s| *s = State { info: s.info.clone(), ..State::default() });
                }
                ui.label(if self.listening { "listening" } else { "stopped" });
            });
        });
        egui::CollapsingHeader::new("Advanced").id_salt("esp32-adv").show(ui, |ui| super::esp32_ui::settings(ui, &mut self.s));
        ui.separator();
        egui::ScrollArea::vertical().max_height(320.0).show(ui, |ui| super::esp32_ui::packets(ui, self.s.radio, &st));
        if self.s.radio == wire::RADIO_NRF24 {
            ui.separator();
            self.transmit_ui(ui, on);
        }
        egui::CollapsingHeader::new("Log").id_salt("esp32-log").show(ui, |ui| {
            ui.label(format!("Device: {} frames, {} dropped; host: {} bad frames", st.dev_frames, st.dev_dropped, st.host_bad));
            for l in &st.log {
                ui.monospace(l);
            }
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, s: &str) {
        if let Ok(v) = serde_json::from_str(s) {
            self.s = v;
        }
    }
}

impl Esp32Panel {
    fn connection_ui(&mut self, ui: &mut Ui, st: &State) {
        ui.horizontal(|ui| {
            if st.info.connected {
                let i = &st.info;
                ui.label(
                    RichText::new(format!("connected: {} ({}) firmware {}.{}", i.name, i.chip_name(), i.fw_major, i.fw_minor)).strong(),
                );
                if ui.button("Disconnect").clicked() {
                    self.disconnect();
                }
                return;
            }
            let shown = if self.s.port.is_empty() { "Automatic".to_string() } else { self.s.port.clone() };
            egui::ComboBox::from_id_salt("esp32-port").selected_text(shown).show_ui(ui, |ui| {
                ui.selectable_value(&mut self.s.port, String::new(), "Automatic");
                for p in &self.ports {
                    ui.selectable_value(&mut self.s.port, p.clone(), p);
                }
            });
            if ui.button("Rescan").clicked() {
                self.ports = rusty_air_sdr_rig::link::serial_ports();
                crate::notice::show(ui.ctx(), format!("{} serial ports found", self.ports.len()));
            }
            if ui.button("Connect").clicked() {
                self.connect();
            }
        });
    }

    fn transmit_ui(&mut self, ui: &mut Ui, on: bool) {
        ui.label(RichText::new("Transmit").strong());
        ui.weak(TX_WARNING);
        ui.add_enabled_ui(on, |ui| {
            let mut armed = self.armed;
            if ui.checkbox(&mut armed, "Arm").changed() {
                match self.radio.set_tx_enable(armed) {
                    Ok(()) => self.armed = armed,
                    Err(e) => self.msg = e,
                }
            }
            ui.horizontal(|ui| {
                ui.checkbox(&mut self.tx_as_text, "Text instead of hex");
                ui.checkbox(&mut self.tx_no_ack, "No acknowledge");
            });
            ui.horizontal(|ui| {
                let name_lbl = ui.label("Type");
                ui.text_edit_singleline(&mut self.tx_text).labelled_by(name_lbl.id);
                if ui.add_enabled(self.armed, egui::Button::new("Send")).clicked() {
                    self.send();
                }
            });
        });
        ui.weak(format!("Last send: {}", tx_result_text(self.radio.snapshot().tx_result)));
    }
}

pub(super) fn tx_result_text(r: Option<u8>) -> &'static str {
    match r {
        None => "-",
        Some(0) => "sent",
        Some(1) => "no acknowledge",
        Some(_) => "error",
    }
}

impl Drop for Esp32Panel {
    fn drop(&mut self) {
        self.radio.disconnect();
    }
}
