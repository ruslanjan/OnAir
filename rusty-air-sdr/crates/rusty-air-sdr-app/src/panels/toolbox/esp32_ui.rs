// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The lists and the settings of the nRF24 / ESP32 radio window.

use super::esp32::Saved;
use super::utc_text;
use egui::{DragValue, Grid, Ui};
use rusty_air_sdr_mode_nrf24::esp32::{State, auth_name, wire};

/// The settings of the selected radio. They apply with Listen.
pub(super) fn settings(ui: &mut Ui, s: &mut Saved) {
    ui.weak("Every parameter of the selected radio. Changes apply with Listen.");
    Grid::new("esp32-settings").num_columns(2).show(ui, |ui| {
        let name_lbl = ui.label("Baud (serial)");
        ui.add(DragValue::new(&mut s.baud).range(9600..=3_000_000)).labelled_by(name_lbl.id);
        ui.end_row();
        match s.radio {
            wire::RADIO_NRF24 => {
                let name_lbl = ui.label("Channel (0-125)");
                ui.add(DragValue::new(&mut s.nrf_channel).range(0..=125)).labelled_by(name_lbl.id);
                ui.end_row();
                ui.label("Data rate");
                ui.horizontal(|ui| {
                    for r in [250, 1000, 2000] {
                        ui.selectable_value(&mut s.nrf_rate, r, format!("{r} kbit/s"));
                    }
                });
                ui.end_row();
                let name_lbl = ui.label("Address (hex, first byte first)");
                ui.text_edit_singleline(&mut s.nrf_addr).labelled_by(name_lbl.id);
                ui.end_row();
                ui.label("CRC");
                ui.horizontal(|ui| {
                    for c in [0, 8, 16] {
                        ui.selectable_value(&mut s.nrf_crc, c, if c == 0 { "off".to_string() } else { format!("{c} bit") });
                    }
                });
                ui.end_row();
                ui.label("Auto acknowledge");
                crate::widgets::named_checkbox(ui, &mut s.nrf_auto_ack, "Auto acknowledge");
                ui.end_row();
                let name_lbl = ui.label("Retry delay (x250 us, 0-15)");
                ui.add(DragValue::new(&mut s.nrf_retry_delay).range(0..=15)).labelled_by(name_lbl.id);
                ui.end_row();
                let name_lbl = ui.label("Retries (0-15)");
                ui.add(DragValue::new(&mut s.nrf_retries).range(0..=15)).labelled_by(name_lbl.id);
                ui.end_row();
                let name_lbl = ui.label("Payload length (0 = dynamic, 1-32)");
                ui.add(DragValue::new(&mut s.nrf_payload).range(0..=32)).labelled_by(name_lbl.id);
                ui.end_row();
                let name_lbl = ui.label("Power (0-3 = -18..0 dBm)");
                ui.add(DragValue::new(&mut s.nrf_power).range(0..=3)).labelled_by(name_lbl.id);
                ui.end_row();
                ui.label("Promiscuous (find unknown addresses)");
                crate::widgets::named_checkbox(ui, &mut s.nrf_promiscuous, "Promiscuous (find unknown addresses)");
                ui.end_row();
            }
            wire::RADIO_BLE => {
                let name_lbl = ui.label("Channels (bit mask 37/38/39)");
                ui.add(DragValue::new(&mut s.ble_mask).range(1..=7)).labelled_by(name_lbl.id);
                ui.end_row();
                ui.label("Active scan");
                crate::widgets::named_checkbox(ui, &mut s.ble_active, "Active scan");
                ui.end_row();
                let name_lbl = ui.label("Power (0-7)");
                ui.add(DragValue::new(&mut s.ble_power).range(0..=7)).labelled_by(name_lbl.id);
                ui.end_row();
            }
            wire::RADIO_WIFI => {
                ui.label("Mode");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut s.wifi_scan, false, "Listen (all channels)");
                    ui.selectable_value(&mut s.wifi_scan, true, "Scan (active)");
                });
                ui.end_row();
                let name_lbl = ui.label("Channel (0 = hop)");
                ui.add(DragValue::new(&mut s.wifi_channel).range(0..=14)).labelled_by(name_lbl.id);
                ui.end_row();
                let name_lbl = ui.label("Hop time (ms)");
                ui.add(DragValue::new(&mut s.wifi_hop_ms).range(50..=5000)).labelled_by(name_lbl.id);
                ui.end_row();
            }
            wire::RADIO_IEEE802154 => {
                let name_lbl = ui.label("Channel (11-26)");
                ui.add(DragValue::new(&mut s.ieee_channel).range(11..=26)).labelled_by(name_lbl.id);
                ui.end_row();
            }
            _ => {
                ui.label("CC1101");
                ui.label("The firmware settings are used; this window shows the packets.");
                ui.end_row();
            }
        }
    });
}

/// What the selected radio heard.
pub(super) fn packets(ui: &mut Ui, radio: u8, st: &State) {
    match radio {
        wire::RADIO_NRF24 => {
            ui.label(format!("Frames: {} (bursts with no frame: {})", st.nrf.len(), st.nrf_unexplained));
            table(ui, "esp32-nrf", &["Time", "Rate", "Address", "PID", "CRC", "Data", "Text", "x"], st.nrf.iter().take(200), |ui, f| {
                ui.label(utc_text(f.time, false));
                ui.label(format!("{}k", f.rate_kbps));
                ui.monospace(&f.address);
                ui.label(f.pid.to_string());
                ui.label(if f.confirmed { format!("{}", f.crc_bits) } else { "8?".into() });
                ui.monospace(&f.payload_hex);
                ui.label(&f.text);
                ui.label(f.repeats.to_string());
            });
        }
        wire::RADIO_BLE => {
            table(ui, "esp32-ble", &["Address", "Name", "RSSI", "Ch", "Seen", "Data (hex)"], st.ble.iter(), |ui, b| {
                ui.monospace(&b.addr);
                ui.label(&b.name);
                ui.label(b.rssi.to_string());
                ui.label(b.channel.to_string());
                ui.label(b.count.to_string());
                ui.monospace(&b.data_hex);
            });
        }
        wire::RADIO_WIFI => {
            ui.weak("Observation only: this radio never transmits WiFi, never deauthenticates and never captures passwords.");
            ui.label(format!(
                "{} networks, {} clients; beacons {}, probes {}, deauth {}, data {}",
                st.aps.len(),
                st.clients.len(),
                st.beacons,
                st.probes,
                st.deauths,
                st.data_frames
            ));
            table(ui, "esp32-aps", &["SSID", "BSSID", "Vendor", "Ch", "RSSI", "Security", "Clients"], st.aps.iter(), |ui, a| {
                ui.label(if a.ssid.is_empty() { "(hidden)" } else { a.ssid.as_str() });
                ui.monospace(&a.bssid);
                ui.label(a.vendor);
                ui.label(a.channel.to_string());
                ui.label(a.rssi.to_string());
                ui.label(auth_name(a.auth));
                ui.label(a.clients.to_string());
            });
            table(ui, "esp32-clients", &["Client", "Vendor", "Network", "RSSI", "Asked for"], st.clients.iter(), |ui, c| {
                ui.monospace(&c.mac);
                ui.label(c.vendor);
                ui.monospace(if c.bssid.is_empty() { "-" } else { c.bssid.as_str() });
                ui.label(c.rssi.to_string());
                ui.label(c.probed.join(", "));
            });
        }
        wire::RADIO_IEEE802154 => {
            table(ui, "esp32-154", &["Time", "Ch", "RSSI", "Frame (hex)"], st.ieee.iter(), |ui, f| {
                ui.label(utc_text(f.time, false));
                ui.label(f.channel.to_string());
                ui.label(f.rssi.to_string());
                ui.monospace(&f.hex);
            });
        }
        _ => {
            if st.cc1101.is_empty() {
                ui.weak("No packets yet. Set the frequency, modulation and data rate of the transmitter, then press Listen.");
            }
            table(ui, "esp32-cc", &["Time", "MHz", "RSSI", "LQI", "CRC", "Data", "Text"], st.cc1101.iter(), |ui, p| {
                ui.label(utc_text(p.time, false));
                ui.label(format!("{:.3}", f64::from(p.freq_khz) / 1e3));
                ui.label(p.rssi.to_string());
                ui.label(p.lqi.to_string());
                ui.label(if p.raw {
                    "raw"
                } else if p.crc_ok {
                    "ok"
                } else {
                    "bad"
                });
                ui.monospace(&p.hex);
                ui.label(&p.text);
            });
        }
    }
}

fn table<T>(ui: &mut Ui, id: &str, head: &[&str], rows: impl Iterator<Item = T>, mut row: impl FnMut(&mut Ui, T)) {
    Grid::new(id).striped(true).show(ui, |ui| {
        for h in head {
            ui.strong(*h);
        }
        ui.end_row();
        for r in rows {
            row(ui, r);
            ui.end_row();
        }
    });
}
