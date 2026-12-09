// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// One line of text for a message (as the C++ engine's describe()).
pub fn describe(m: &Message) -> String {
    match &m.body {
        Body::Corrections(s) => {
            let mut t = format!(
                "{}: {} satellites",
                if m.header.msg_type == 1 {
                    "corrections, all satellites"
                } else {
                    "corrections, partial set"
                },
                s.len()
            );
            for (i, c) in s.iter().take(4).enumerate() {
                t += &format!(
                    "{} G{:02} {:+.2} m {:+.3} m/s",
                    if i > 0 { ";" } else { ":" },
                    c.sat,
                    c.prc(),
                    c.rrc()
                );
            }
            if s.len() > 4 {
                t += " ...";
            }
            t
        }
        Body::Position {
            ecef,
            lat,
            lon,
            height,
        } => format!(
            "reference station {lat:.5} {lon:.5}, {height:.1} m (ECEF {:.2} {:.2} {:.2})",
            ecef[0], ecef[1], ecef[2]
        ),
        Body::Health(s) => format!("constellation health, {} satellites", s.len()),
        Body::Null => "null frame (fill)".into(),
        Body::Almanac(a) => {
            let mut t = format!("beacon almanac, {} beacons", a.len());
            for (i, b) in a.iter().take(3).enumerate() {
                t += &format!(
                    "{} {:.1} kHz id {} {} bit/s {} km",
                    if i > 0 { ";" } else { ":" },
                    b.frequency_khz,
                    b.station,
                    b.bit_rate,
                    b.range_km
                );
            }
            t
        }
        Body::Text(s) => format!("special message: {s}"),
        Body::Other => format!(
            "message type {} ({} words)",
            m.header.msg_type, m.header.length
        ),
    }
}

impl Default for DgpsRx {
    fn default() -> Self {
        Self::new()
    }
}

impl DgpsRx {
    pub fn new() -> Self {
        DgpsRx {
            demods: RATES.iter().map(|&r| RateDemod::new(r, FS)).collect(),
            rate_sel: 0,
            block: Vec::with_capacity(BLOCK),
            level_db: -200.0,
            best: 0,
            seconds: 0,
            last_good_s: None,
            messages: VecDeque::new(),
            corrections: BTreeMap::new(),
            almanac: Vec::new(),
            station: None,
            decodes: 0,
            damaged: 0,
        }
    }

    pub(super) fn active(&self, i: usize) -> bool {
        self.rate_sel == 0 || RATES[i] as u32 == self.rate_sel
    }

    pub(super) fn run_block(&mut self, out: &mut RxOutput) {
        let p: f64 = self
            .block
            .iter()
            .map(|z| f64::from(z.norm_sqr()))
            .sum::<f64>()
            / BLOCK as f64;
        self.level_db = (10.0 * p.max(1e-20).log10()) as f32;
        let mut got = false;
        for i in 0..self.demods.len() {
            if !self.active(i) {
                continue;
            }
            let frames = self.demods[i].process(&self.block);
            let rate = self.demods[i].bit_rate;
            let carrier = self.demods[i].carrier_hz;
            for f in frames {
                match f {
                    Frame::Damaged(..) => self.damaged += 1,
                    Frame::Good(m) => {
                        got = true;
                        self.emit(m, rate, carrier, out);
                    }
                }
            }
        }
        self.block.clear();
        self.seconds += 1;
        // the demodulator with the most messages is the one the status shows
        let score = |d: &RateDemod| d.good * 4 + d.damaged;
        for i in 0..self.demods.len() {
            if self.active(i)
                && (score(&self.demods[i]) > score(&self.demods[self.best])
                    || !self.active(self.best))
            {
                self.best = i;
            }
        }
        if got {
            self.last_good_s = Some(self.seconds);
            out.tables.push(self.table_messages());
            if !self.corrections.is_empty() {
                out.tables.push(self.table_corrections());
            }
            if !self.almanac.is_empty() {
                out.tables.push(self.table_almanac());
            }
        }
    }

    pub(super) fn emit(&mut self, m: Message, rate: f64, carrier: f64, out: &mut RxOutput) {
        let h = m.header;
        let mut d = Decode::new(
            ID,
            format!(
                "station {} type {}: {}",
                h.station,
                h.msg_type,
                describe(&m)
            ),
        )
        .field("station", h.station)
        .field("type", h.msg_type)
        .field("z_count_s", format!("{:.1}", f64::from(h.zcount) * 0.6))
        .field("sequence", h.seq)
        .field("health", h.health)
        .field("bit_rate", rate)
        .field("carrier_hz", format!("{carrier:.1}"));
        match &m.body {
            Body::Corrections(s) => {
                for c in s {
                    self.corrections.insert(c.sat, *c);
                    d = d.field(
                        format!("G{:02}", c.sat),
                        format!(
                            "PRC {:+.2} m, RRC {:+.3} m/s, IOD {}, UDRE {}",
                            c.prc(),
                            c.rrc(),
                            c.iod,
                            c.udre
                        ),
                    );
                }
            }
            Body::Position {
                ecef,
                lat,
                lon,
                height,
            } => {
                d = d
                    .field(
                        "ecef_m",
                        format!("{:.2} {:.2} {:.2}", ecef[0], ecef[1], ecef[2]),
                    )
                    .field("height_m", format!("{height:.1}"))
                    .at(*lat, *lon);
            }
            Body::Health(s) => {
                for x in s {
                    d = d.field(
                        format!("G{:02}", x.sat),
                        format!(
                            "health {}, C/N0 {}, {}{}",
                            x.data_health,
                            if x.cn0 == 0 {
                                "not tracked".to_string()
                            } else {
                                format!("{} dB-Hz", 24 + u32::from(x.cn0))
                            },
                            if x.health_enable {
                                "health enable"
                            } else {
                                "-"
                            },
                            if x.loss_warning { ", loss warning" } else { "" }
                        ),
                    );
                }
            }
            Body::Almanac(a) => {
                self.almanac = a.clone();
                for b in a {
                    d = d.field(
                        format!("beacon {}", b.station),
                        format!(
                            "{:.4} {:.4}, {:.1} kHz, {} km, {} bit/s, health {}",
                            b.latitude,
                            b.longitude,
                            b.frequency_khz,
                            b.range_km,
                            b.bit_rate,
                            b.health
                        ),
                    );
                }
            }
            Body::Text(t) => d = d.field("text", t),
            Body::Null | Body::Other => {}
        }
        self.station = Some((h, rate));
        out.decodes.push(d);
        self.decodes += 1;
        self.messages.push_back((rate, m));
        while self.messages.len() > KEEP {
            self.messages.pop_front();
        }
    }

    pub(super) fn table_messages(&self) -> TableOut {
        TableOut {
            key: "dgps_messages".into(),
            title: "RTCM messages".into(),
            columns: [
                "Type",
                "Station",
                "Z-count (s)",
                "Seq",
                "Health",
                "bit/s",
                "Content",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .messages
                .iter()
                .rev()
                .map(|(r, m)| {
                    vec![
                        m.header.msg_type.to_string(),
                        m.header.station.to_string(),
                        format!("{:.1}", f64::from(m.header.zcount) * 0.6),
                        m.header.seq.to_string(),
                        m.header.health.to_string(),
                        format!("{r:.0}"),
                        describe(m),
                    ]
                })
                .collect(),
        }
    }

    pub(super) fn table_corrections(&self) -> TableOut {
        TableOut {
            key: "dgps_corrections".into(),
            title: "Satellite corrections".into(),
            columns: ["PRN", "PRC (m)", "RRC (m/s)", "IOD", "UDRE"]
                .map(String::from)
                .to_vec(),
            rows: self
                .corrections
                .values()
                .map(|c| {
                    vec![
                        format!("G{:02}", c.sat),
                        format!("{:+.2}", c.prc()),
                        format!("{:+.3}", c.rrc()),
                        c.iod.to_string(),
                        c.udre.to_string(),
                    ]
                })
                .collect(),
        }
    }

    pub(super) fn table_almanac(&self) -> TableOut {
        TableOut {
            key: "dgps_almanac".into(),
            title: "Beacon almanac".into(),
            columns: [
                "Station",
                "Latitude",
                "Longitude",
                "kHz",
                "Range (km)",
                "bit/s",
                "Health",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .almanac
                .iter()
                .map(|a| {
                    vec![
                        a.station.to_string(),
                        format!("{:.4}", a.latitude),
                        format!("{:.4}", a.longitude),
                        format!("{:.1}", a.frequency_khz),
                        a.range_km.to_string(),
                        a.bit_rate.to_string(),
                        a.health.to_string(),
                    ]
                })
                .collect(),
        }
    }
}
