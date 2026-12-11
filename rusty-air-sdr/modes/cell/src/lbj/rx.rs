// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LBJ receiver: the 1200 bit/s FSK modem, POCSAG codewords and the message layer, as decodes and a table of trains.

use super::LBJ;
use super::modem::Modem;
use super::pocsag::{Burst, pages_from_burst};
use super::proto::{LbjMessage, Session, is_lbj_address, parse_page};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};

const LOG_MAX: usize = 400;

pub struct LbjReceiver {
    modem: Modem,
    session: Session,
    bursts: Vec<Burst>,
    log: Vec<(LbjMessage, f32)>,
    decodes: u64,
    bad: u64,
    burst_count: u64,
    last_msg: f64,
}

impl Default for LbjReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl LbjReceiver {
    pub fn new() -> LbjReceiver {
        LbjReceiver {
            modem: Modem::new(),
            session: Session::default(),
            bursts: Vec::new(),
            log: Vec::new(),
            decodes: 0,
            bad: 0,
            burst_count: 0,
            last_msg: -1e9,
        }
    }

    fn decode(m: &LbjMessage, b: &Burst) -> Decode {
        let dash = |s: &str| {
            if s.is_empty() {
                "-".to_string()
            } else {
                s.to_string()
            }
        };
        let summary = if m.time_sync {
            format!("LBJ time {}", dash(&m.network_time))
        } else {
            format!(
                "LBJ {} km {} {} km/h{}",
                dash(&m.train),
                dash(&m.km_marker),
                dash(&m.speed_kmh),
                if m.loco.is_empty() {
                    String::new()
                } else {
                    format!(" loco {}", m.loco)
                }
            )
        };
        let mut d = Decode::new(LBJ, summary)
            .field("address", m.address)
            .field("train", &m.train)
            .field("direction", &m.direction)
            .field("speed_kmh", &m.speed_kmh)
            .field("km", &m.km_marker);
        for (k, v) in [
            ("prefix", &m.prefix),
            ("loco", &m.loco),
            ("loco_code", &m.loco_code),
            ("loco_serial", &m.loco_serial),
            ("cab_end", &m.cab_end),
            ("route", &m.route),
            ("time", &m.network_time),
        ] {
            if !v.is_empty() {
                d = d.field(k, v);
            }
        }
        d = d
            .field("paired", m.paired)
            .field("corrected_bits", m.corrected_bits)
            .field("check_ok", m.crc_ok)
            .field("level_db", format!("{:.1}", b.level_db))
            .field("cfo_hz", format!("{:.0}", b.cfo_hz));
        if let Some((lat, lon)) = m.position {
            d = d.at(lat, lon);
        }
        d
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "lbj".into(),
            title: "LBJ messages".into(),
            columns: ["Train", "Dir", "Speed", "Km", "Loco", "Route", "Level"]
                .map(String::from)
                .to_vec(),
            rows: self
                .log
                .iter()
                .rev()
                .take(100)
                .map(|(m, lvl)| {
                    vec![
                        m.train.clone(),
                        m.direction.clone(),
                        m.speed_kmh.clone(),
                        m.km_marker.clone(),
                        m.loco.clone(),
                        m.route.clone(),
                        format!("{lvl:.0} dB"),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for LbjReceiver {
    fn mode(&self) -> ModeId {
        LBJ
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.bursts.clear();
        self.modem.feed(iq, &mut self.bursts);
        let mut any = false;
        for b in std::mem::take(&mut self.bursts) {
            self.burst_count += 1;
            for p in pages_from_burst(&b) {
                if !is_lbj_address(p.ric) {
                    self.session.break_pair();
                    continue;
                }
                let rej = self.session.rejected;
                match parse_page(&p, b.time_sec, &mut self.session) {
                    Some(m) => {
                        out.decodes.push(Self::decode(&m, &b));
                        self.decodes += 1;
                        self.last_msg = self.modem.time_sec();
                        if self.log.len() >= LOG_MAX {
                            self.log.remove(0);
                        }
                        self.log.push((m, b.level_db));
                        any = true;
                    }
                    None if self.session.rejected != rej => self.bad += 1,
                    None => {}
                }
            }
        }
        if any {
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.modem.in_burst() || self.modem.time_sec() - self.last_msg < 30.0,
            level_db: self.modem.level_db as f32,
            snr_db: Some(self.modem.snr_db as f32),
            text: format!(
                "{} bursts, {} messages, {} rejected, {} empty",
                self.burst_count, self.decodes, self.bad, self.session.empty_frames
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let log = std::mem::take(&mut self.log);
        *self = LbjReceiver::new();
        self.log = log;
    }
}
