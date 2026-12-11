// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ESP-NOW receiver (port of espnow_rx.cpp): the Wi-Fi demodulator (DSSS 1 / 2 Mbit/s, OFDM 6 / 12 Mbit/s) on one 2.4 GHz channel, the
//! vendor action frames of Espressif's protocol picked out, a device table and one decode per packet. An encrypted action frame counts as
//! ESP-NOW when it comes from an Espressif address or carries the broadcast address as address 3; it is shown as encrypted, never decrypted.

use rusty_air_sdr_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_mode_halow::halow::oui::vendor_of;

use super::proto::{Frame, espressif_oui, parse, summary};
use crate::util::hex_spaced;
use crate::wifi::chan::{BAND24, channel_of};
use crate::wifi::proto::mac_text;
use crate::wifi::rx::{RxFrame, WifiCore};

const DEV_MAX: usize = 300;
const KEEP_BYTES: usize = 1470;

#[derive(Clone, Debug, Default)]
pub struct Device {
    pub mac: String,
    pub espressif: bool,
    pub vendor: String,
    pub packets: u64,
    pub encrypted: u64,
    pub broadcasts: u64,
    pub version: i32,
    pub rssi: f32,
    pub rate_kbps: u32,
    pub last_to: String,
    pub last_encrypted: bool,
    pub last_payload: Vec<u8>,
    pub first: f64,
    pub last: f64,
    win_start: f64,
    win_count: u32,
    pub rate: f32,
}

#[derive(Default, Clone, Copy)]
pub struct Counts {
    pub wifi_frames: u64,
    pub action_frames: u64,
    pub espnow_frames: u64,
    pub encrypted: u64,
    pub broadcast: u64,
    /// DSSS 1, DSSS 2 long, DSSS 2 short, OFDM 6, OFDM 12
    pub per_rate: [u64; 5],
    pub bad_fcs: u64,
}

pub struct EspnowReceiver {
    pub core: WifiCore,
    pub devices: Vec<Device>,
    pub counts: Counts,
    pub show_bad: bool,
    channel: i32,
    frames: Vec<RxFrame>,
    next_table: f64,
    last_good: f64,
}

impl Default for EspnowReceiver {
    fn default() -> Self {
        Self::new()
    }
}

fn rate_index(f: &RxFrame) -> usize {
    match (
        f.ofdm,
        f.rate_kbps >= 12000,
        f.rate_kbps >= 2000,
        f.short_preamble,
    ) {
        (true, true, _, _) => 4,
        (true, false, _, _) => 3,
        (false, _, true, true) => 2,
        (false, _, true, false) => 1,
        _ => 0,
    }
}

fn rate_name(f: &RxFrame) -> String {
    if f.ofdm {
        format!("OFDM {} Mbit/s", f.rate_kbps / 1000)
    } else {
        format!(
            "DSSS {} Mbit/s{}",
            f.rate_kbps / 1000,
            if f.short_preamble {
                " short preamble"
            } else {
                ""
            }
        )
    }
}

impl EspnowReceiver {
    pub fn new() -> Self {
        let mut core = WifiCore::new();
        core.set_ofdm_qpsk(true);
        EspnowReceiver {
            core,
            devices: Vec::new(),
            counts: Counts::default(),
            show_bad: false,
            channel: 0,
            frames: Vec::new(),
            next_table: 0.25,
            last_good: -1e9,
        }
    }

    fn device(&mut self, mac: &[u8; 6], sec: f64) -> usize {
        let key = mac_text(mac);
        if let Some(i) = self.devices.iter().position(|d| d.mac == key) {
            return i;
        }
        if self.devices.len() >= DEV_MAX {
            let old = (0..self.devices.len())
                .min_by(|&a, &b| self.devices[a].last.total_cmp(&self.devices[b].last))
                .unwrap_or(0);
            self.devices.remove(old);
        }
        let es = espressif_oui(mac);
        self.devices.push(Device {
            mac: key,
            espressif: es,
            vendor: if es {
                "Espressif".into()
            } else {
                vendor_of(mac).to_string()
            },
            version: -1,
            first: sec,
            win_start: sec,
            ..Default::default()
        });
        self.devices.len() - 1
    }

    fn decode(&self, f: &Frame, m: &RxFrame) -> Decode {
        let from = mac_text(&f.sa);
        let to = if f.broadcast {
            "broadcast".to_string()
        } else {
            mac_text(&f.da)
        };
        let mut s = format!("{from}: {}", summary(f));
        if !m.fcs_ok {
            s = format!("FCS bad: {s}");
        }
        let mut d = Decode::new(super::ID, s)
            .field("from", &from)
            .field("to", &to)
            .field("seq", f.seq)
            .field("rate", rate_name(m))
            .field("encrypted", if f.protected { "yes" } else { "no" })
            .field("fcs", if m.fcs_ok { "ok" } else { "bad" })
            .field("rssi_dbfs", format!("{:.1}", m.rssi_db))
            .field("snr_db", format!("{:.1}", m.snr_db))
            .field("cfo_hz", format!("{:.0}", m.cfo_hz));
        if self.channel != 0 {
            d = d.field("channel", self.channel);
        }
        if f.version >= 0 {
            d = d.field("version", f.version);
        }
        if f.protected {
            d = d.field("pn", f.pn).field("key_id", f.key_id);
        } else if !f.body.is_empty() {
            d = d
                .field("payload", hex_spaced(&f.body, KEEP_BYTES))
                .field("length", f.body.len());
        }
        d
    }

    fn accept(&mut self, m: &RxFrame, out: &mut RxOutput) {
        let sec = self.core.sec();
        if !m.fcs_ok {
            self.counts.bad_fcs += 1;
            if self.show_bad
                && let Some(f) = parse(&m.mpdu)
                && (f.espnow || f.protected)
            {
                out.decodes.push(self.decode(&f, m));
            }
            return;
        }
        self.counts.wifi_frames += 1;
        let Some(f) = parse(&m.mpdu) else {
            return;
        };
        self.counts.action_frames += 1;
        let enc_only = f.protected;
        if !f.espnow && !(enc_only && (f.a3 == [0xFF; 6] || espressif_oui(&f.sa))) {
            return;
        }
        self.counts.espnow_frames += 1;
        if f.protected {
            self.counts.encrypted += 1;
        }
        if f.broadcast {
            self.counts.broadcast += 1;
        }
        self.counts.per_rate[rate_index(m)] += 1;
        self.last_good = sec;
        let i = self.device(&f.sa, sec);
        let d = &mut self.devices[i];
        d.packets += 1;
        if enc_only {
            d.encrypted += 1;
        }
        if f.broadcast {
            d.broadcasts += 1;
        }
        if f.version >= 0 {
            d.version = f.version;
        }
        d.rssi = m.rssi_db;
        d.rate_kbps = m.rate_kbps;
        d.last_to = if f.broadcast {
            "broadcast".into()
        } else {
            mac_text(&f.da)
        };
        d.last_encrypted = enc_only;
        if !enc_only {
            d.last_payload = f.body[..f.body.len().min(KEEP_BYTES)].to_vec();
        }
        d.last = sec;
        d.win_count += 1;
        out.decodes.push(self.decode(&f, m));
    }

    fn tables(&mut self, out: &mut RxOutput) {
        let t = self.core.sec();
        for d in &mut self.devices {
            let span = t - d.win_start;
            if span >= 1. {
                d.rate = (d.win_count as f64 / span) as f32;
            }
            if span >= 10. {
                d.win_start = t;
                d.win_count = 0;
            }
            if t - d.last > 10. {
                d.rate = 0.;
            }
        }
        let mut devs: Vec<&Device> = self.devices.iter().collect();
        devs.sort_by(|a, b| b.last.total_cmp(&a.last));
        out.tables.push(TableOut {
            key: "espnow_devices".into(),
            title: "ESP-NOW devices".into(),
            columns: [
                "Sender",
                "Vendor",
                "Espressif",
                "Packets",
                "Per s",
                "Encrypted",
                "Broadcast",
                "Version",
                "Rate",
                "Level",
                "Last to",
                "Last payload",
                "First s",
                "Last s",
            ]
            .map(String::from)
            .to_vec(),
            rows: devs
                .iter()
                .map(|d| {
                    vec![
                        d.mac.clone(),
                        d.vendor.clone(),
                        if d.espressif { "yes" } else { "no" }.into(),
                        d.packets.to_string(),
                        format!("{:.1}", d.rate),
                        d.encrypted.to_string(),
                        d.broadcasts.to_string(),
                        if d.version >= 0 {
                            format!("v{}", d.version)
                        } else {
                            String::new()
                        },
                        format!("{} kbit/s", d.rate_kbps),
                        format!("{:.1}", d.rssi),
                        d.last_to.clone(),
                        if d.last_encrypted {
                            "(encrypted)".into()
                        } else {
                            hex_spaced(&d.last_payload, 32)
                        },
                        format!("{:.1}", d.first),
                        format!("{:.1}", d.last),
                    ]
                })
                .collect(),
        });
        let c = &self.counts;
        let rows = [
            ("Wi-Fi frames", c.wifi_frames),
            ("action frames", c.action_frames),
            ("ESP-NOW frames", c.espnow_frames),
            ("encrypted", c.encrypted),
            ("broadcast", c.broadcast),
            ("DSSS 1 Mbit/s", c.per_rate[0]),
            ("DSSS 2 Mbit/s long", c.per_rate[1]),
            ("DSSS 2 Mbit/s short", c.per_rate[2]),
            ("OFDM 6 Mbit/s", c.per_rate[3]),
            ("OFDM 12 Mbit/s", c.per_rate[4]),
            ("FCS bad", c.bad_fcs + self.core.ofdm.stats.frames_bad),
        ];
        out.tables.push(TableOut {
            key: "espnow_stats".into(),
            title: "ESP-NOW frames".into(),
            columns: ["Counter", "Value"].map(String::from).to_vec(),
            rows: rows
                .iter()
                .map(|(k, v)| vec![k.to_string(), v.to_string()])
                .collect(),
        });
    }
}

impl Receiver for EspnowReceiver {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut fr = std::mem::take(&mut self.frames);
        self.core.process(iq, &mut fr);
        for f in fr.drain(..) {
            self.accept(&f, out);
        }
        self.frames = fr;
        let t = self.core.sec();
        if t >= self.next_table {
            self.next_table = t + 0.25;
            if !self.devices.is_empty() {
                self.tables(out);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let c = &self.core;
        RxStatus {
            locked: c.sec() - self.last_good < 5.0,
            level_db: c.level,
            snr_db: (self.counts.espnow_frames > 0).then_some(c.snr_avg),
            text: if self.counts.espnow_frames == 0 {
                if self.channel != 0 {
                    format!("listening on channel {}", self.channel)
                } else {
                    "listening for ESP-NOW".into()
                }
            } else {
                format!(
                    "{} devices, {} packets",
                    self.devices.len(),
                    self.counts.espnow_frames
                )
            },
            decodes: self.counts.espnow_frames,
        }
    }
    fn reset(&mut self) {
        self.core.reset();
        self.next_table = 0.25;
        self.last_good = -1e9;
    }
    fn params(&self) -> Vec<Param> {
        vec![Param::bool(
            "show_bad_fcs",
            "List frames whose FCS failed",
            self.show_bad,
        )]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "show_bad_fcs" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        self.params()[0].kind.check(value)?;
        self.show_bad = matches!(
            value.trim().to_ascii_lowercase().as_str(),
            "true" | "1" | "on" | "yes"
        );
        Ok(())
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.core.set_tuning(center, offset);
        let mhz = (center + offset) / 1e6;
        self.channel = if center > 0. && mhz.is_finite() {
            channel_of(BAND24, mhz, 12.)
        } else {
            0
        };
    }
}
