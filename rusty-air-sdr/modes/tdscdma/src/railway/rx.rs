// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KLW / TDCS receiver: the modem, one decode per frame of the chosen protocol and a table of the latest messages.

use super::modem::Modem;
use super::proto::{Message, Protocol};
use super::{KLW, TDCS};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};

const LOG_MAX: usize = 400;
const TABLE_ROWS: usize = 100;

pub struct RailwayReceiver {
    protocol: Protocol,
    modem: Modem,
    log: Vec<Message>,
    found: Vec<Message>,
    decodes: u64,
    last_msg: f64,
}

impl RailwayReceiver {
    pub fn new(protocol: Protocol) -> RailwayReceiver {
        RailwayReceiver {
            protocol,
            modem: Modem::new(),
            log: Vec::new(),
            found: Vec::new(),
            decodes: 0,
            last_msg: -1e9,
        }
    }

    fn name(&self) -> &'static str {
        if self.protocol == Protocol::Tdcs {
            "TDCS"
        } else {
            "KLW"
        }
    }

    fn raw_hex(m: &Message) -> String {
        m.raw
            .iter()
            .map(|b| format!("{b:02X}"))
            .collect::<Vec<_>>()
            .join(" ")
    }

    fn km_text(m: &Message) -> String {
        match m.kilometer {
            Some(k) => format!("{k:.3}"),
            None if m.test_frame => "test frame".into(),
            None => "-".into(),
        }
    }

    fn decode(&self, m: &Message) -> Decode {
        if m.tdcs {
            let d = Decode::new(
                TDCS,
                format!(
                    "TDCS {} {} {} km/h km {}",
                    m.train,
                    m.locomotive,
                    m.speed_kmh,
                    Self::km_text(m)
                ),
            )
            .field("train", &m.train)
            .field("locomotive", &m.locomotive)
            .field("loco_code", &m.loco_code)
            .field("loco_serial", &m.loco_serial)
            .field("speed_kmh", m.speed_kmh)
            .field("km", Self::km_text(m));
            let d = if m.kilometer.is_some() {
                d.field(
                    "mileage",
                    if m.increasing_mileage {
                        "increasing"
                    } else {
                        "decreasing"
                    },
                )
            } else {
                d
            };
            d.field("weight_t", m.weight_tonnes)
                .field("length", format!("{:.1}", m.length))
                .field("cars", m.car_count)
                .field("station", m.station)
                .field("track", m.track)
                .field("actual_track", m.actual_track)
                .field("driver", m.driver)
                .field("signal", m.signal_type)
                .field("semaphore", m.semaphore_type)
                .field("loco_role", m.locomotive_role)
                .field("corrected_bits", m.corrected_bits)
                .field("raw", Self::raw_hex(m))
        } else {
            let mut s = format!("KLW {} {}", m.action, m.locomotive);
            if let Some(p) = m.pressure_kpa {
                s += &format!(" {p} kPa");
            }
            let mut d = Decode::new(KLW, s)
                .field("locomotive", &m.locomotive)
                .field("action", &m.action)
                .field("action_code", format!("0x{:02X}", m.action_code))
                .field("reserved", format!("0x{:02X}", m.command_reserved));
            for (k, v) in [
                ("loco_code", &m.loco_code),
                ("loco_serial", &m.loco_serial),
                ("tail_id", &m.tail_id),
                ("parameter", &m.parameter),
                ("clock", &m.clock_sync),
                ("extra", &m.extra),
            ] {
                if !v.is_empty() {
                    d = d.field(k, v);
                }
            }
            if let Some(p) = m.pressure_kpa {
                d = d.field("pressure_kpa", p);
            }
            d.field("corrected_bits", m.corrected_bits)
                .field("raw", Self::raw_hex(m))
        }
    }

    fn table(&self) -> TableOut {
        let tdcs = self.protocol == Protocol::Tdcs;
        let columns: &[&str] = if tdcs {
            &[
                "Train",
                "Locomotive",
                "Speed km/h",
                "Km post",
                "Cars",
                "Station",
                "Track",
                "Driver",
            ]
        } else {
            &[
                "Locomotive",
                "Action",
                "Tail ID",
                "Pressure kPa",
                "Parameter",
                "Clock",
            ]
        };
        let dash = |s: &str| {
            if s.is_empty() {
                "-".to_string()
            } else {
                s.to_string()
            }
        };
        TableOut {
            key: if tdcs {
                "tdcs_messages"
            } else {
                "klw_messages"
            }
            .into(),
            title: format!("{} messages", self.name()),
            columns: columns.iter().map(|s| s.to_string()).collect(),
            rows: self
                .log
                .iter()
                .take(TABLE_ROWS)
                .map(|m| {
                    if tdcs {
                        vec![
                            dash(&m.train),
                            m.locomotive.clone(),
                            m.speed_kmh.to_string(),
                            Self::km_text(m),
                            m.car_count.to_string(),
                            m.station.to_string(),
                            format!("{} / {}", m.track, m.actual_track),
                            m.driver.to_string(),
                        ]
                    } else {
                        vec![
                            m.locomotive.clone(),
                            m.action.clone(),
                            dash(&m.tail_id),
                            m.pressure_kpa.map_or("-".into(), |p| p.to_string()),
                            dash(&m.parameter),
                            dash(&m.clock_sync),
                        ]
                    }
                })
                .collect(),
        }
    }
}

impl Receiver for RailwayReceiver {
    fn mode(&self) -> ModeId {
        if self.protocol == Protocol::Tdcs {
            TDCS
        } else {
            KLW
        }
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        // bounded work per call: the modem keeps its state across calls
        for chunk in iq.chunks(4800) {
            self.found.clear();
            self.modem.feed(chunk, &mut self.found);
            let mut any = false;
            for m in std::mem::take(&mut self.found) {
                if m.protocol() != self.protocol {
                    continue;
                }
                out.decodes.push(self.decode(&m));
                self.decodes += 1;
                self.last_msg = self.modem.time_sec();
                if self.log.len() >= LOG_MAX {
                    self.log.pop();
                }
                self.log.insert(0, m);
                any = true;
            }
            if any {
                out.tables.push(self.table());
            }
        }
    }

    fn status(&self) -> RxStatus {
        let text = match self.log.first() {
            None => format!("{}: listening", self.name()),
            Some(m) if m.tdcs => format!("TDCS {} {}", m.train, m.locomotive),
            Some(m) => format!("KLW {} {}", m.action, m.locomotive),
        };
        RxStatus {
            locked: self.modem.time_sec() - self.last_msg < 30.0,
            level_db: self.modem.level_db(),
            snr_db: None,
            text: format!(
                "{text} ({} sync words, {} failed checks, carrier {:+.0} Hz)",
                self.modem.syncs(),
                self.modem.failures(),
                self.modem.afc_hz()
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.modem = Modem::new();
        self.last_msg = -1e9;
    }
}
