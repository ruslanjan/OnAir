// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DGPS beacons (ITU-R M.823): MSK at 50, 100 or 200 bit/s carrying RTCM
//! SC-104 version 2 messages. Ported from core/src/dgps.

pub mod msk;
pub mod rtcm;
#[cfg(test)]
mod tests;

use crate::util::clean;
use msk::{Frame, RateDemod};
use onair_core::{
    Complex32, Decode, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rtcm::{Almanac, Body, Header, Message, SatCorr, SatHealth};
use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("dgps_beacon");
/// The working rate: one second is one block.
pub const FS: f64 = 4800.0;
const BLOCK: usize = 4800;
const RATES: [f64; 3] = [200.0, 100.0, 50.0];
const KEEP: usize = 40;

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

pub struct DgpsRx {
    demods: Vec<RateDemod>,
    /// 0 = automatic, else the one bit rate.
    rate_sel: u32,
    block: Vec<Complex32>,
    level_db: f32,
    best: usize,
    seconds: u64,
    last_good_s: Option<u64>,
    messages: VecDeque<(f64, Message)>,
    corrections: BTreeMap<u8, SatCorr>,
    almanac: Vec<Almanac>,
    station: Option<(Header, f64)>,
    decodes: u64,
    damaged: u64,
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

    fn active(&self, i: usize) -> bool {
        self.rate_sel == 0 || RATES[i] as u32 == self.rate_sel
    }

    fn run_block(&mut self, out: &mut RxOutput) {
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

    fn emit(&mut self, m: Message, rate: f64, carrier: f64, out: &mut RxOutput) {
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

    fn table_messages(&self) -> TableOut {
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

    fn table_corrections(&self) -> TableOut {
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

    fn table_almanac(&self) -> TableOut {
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

impl Receiver for DgpsRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            self.block.push(clean(x));
            if self.block.len() == BLOCK {
                self.run_block(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let d = &self.demods[self.best];
        let locked = self
            .last_good_s
            .is_some_and(|t| self.seconds.saturating_sub(t) < 30);
        let text = match &self.station {
            Some((h, r)) if locked => format!(
                "station {}, type {}, {:.0} bit/s, carrier {:+.1} Hz, {} messages",
                h.station, h.msg_type, r, d.carrier_hz, self.decodes
            ),
            _ => format!("listening ({:.0} dBFS)", self.level_db),
        };
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let sel = self.rate_sel;
        *self = DgpsRx::new();
        self.rate_sel = sel;
    }

    fn params(&self) -> Vec<Param> {
        let v = if self.rate_sel == 0 {
            "auto".to_string()
        } else {
            self.rate_sel.to_string()
        };
        vec![Param::choice(
            "bit_rate",
            "Bit rate",
            &v,
            &["auto", "200", "100", "50"],
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "bit_rate" {
            return Err(onair_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            )));
        }
        let p = &self.params()[0];
        p.kind.check(value)?;
        self.rate_sel = value.parse().unwrap_or(0);
        if !self.active(self.best) {
            self.best = (0..RATES.len()).find(|&i| self.active(i)).unwrap_or(0);
        }
        Ok(())
    }
}

// ------------------------------------------------------------------ test signal

/// Generator options.
#[derive(Clone, Copy, Debug)]
pub struct GenOptions {
    pub bit_rate: f64,
    pub offset_hz: f64,
    /// Bit clock error: 1.0001 sends 100 ppm fast.
    pub rate_scale: f64,
    pub amp: f32,
    pub station: u16,
    /// Inverts the channel.
    pub inverted: bool,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            bit_rate: 200.0,
            offset_hz: 0.0,
            rate_scale: 1.0,
            amp: 0.5,
            station: 425,
            inverted: false,
        }
    }
}

/// The messages the test signal sends, in turn: reference station (type 3),
/// corrections (types 9 and 1), health (5), almanac (7), text (16), null (6).
pub fn schedule(station: u16, k: u64) -> (Header, Vec<u32>) {
    let mut h = Header {
        station,
        seq: (k % 8) as u8,
        ..Header::default()
    };
    let words = match k % 7 {
        0 => {
            h.msg_type = 3;
            rtcm::body_type3(3_341_274.10, 1_577_964.94, 5_181_447.44)
        }
        1 | 2 => {
            h.msg_type = if k % 7 == 1 { 9 } else { 1 };
            let sats: Vec<SatCorr> = (0..if h.msg_type == 9 { 3 } else { 6 })
                .map(|i| SatCorr {
                    sat: (3 + 5 * i) as u8,
                    udre: (i % 4) as u8,
                    sf: false,
                    prc_raw: (i * 137 + (k as i32 % 50)) - 400,
                    rrc_raw: 7 - 3 * i,
                    iod: (40 + i) as u8,
                })
                .collect();
            rtcm::body_type1(&sats)
        }
        3 => {
            h.msg_type = 5;
            let s: Vec<SatHealth> = (0..4)
                .map(|i| SatHealth {
                    sat: 2 + 7 * i,
                    cn0: 15 + i,
                    health_enable: i == 1,
                    ..SatHealth::default()
                })
                .collect();
            rtcm::body_type5(&s)
        }
        4 => {
            h.msg_type = 7;
            rtcm::body_type7(&[
                Almanac {
                    latitude: 52.0,
                    longitude: 4.0 + 7.0 / 60.0,
                    range_km: 120,
                    frequency_khz: 287.5,
                    station: 425,
                    bit_rate: 200,
                    ..Almanac::default()
                },
                Almanac {
                    latitude: 56.3,
                    longitude: 12.45,
                    range_km: 150,
                    frequency_khz: 293.5,
                    health: 1,
                    station: 466,
                    bit_rate: 100,
                    sync_type: 1,
                    ..Almanac::default()
                },
            ])
        }
        5 => {
            h.msg_type = 16;
            rtcm::body_type16("ONAIR TEST BEACON")
        }
        _ => {
            h.msg_type = 6;
            Vec::new()
        }
    };
    h.length = words.len() as u8;
    (h, words)
}

pub struct DgpsGen {
    o: GenOptions,
    bits: VecDeque<u8>,
    prev: (u8, u8),
    msg_k: u64,
    bit_k: u64,
    left: u64,
    bit: u8,
    phase: f64,
    zcount_bits: u64,
}

impl Default for DgpsGen {
    fn default() -> Self {
        Self::new(GenOptions::default())
    }
}

impl DgpsGen {
    pub fn new(o: GenOptions) -> Self {
        DgpsGen {
            o,
            bits: VecDeque::new(),
            prev: (0, 0),
            msg_k: 0,
            bit_k: 0,
            left: 0,
            bit: 0,
            phase: 0.0,
            zcount_bits: 0,
        }
    }

    fn next_bit(&mut self) -> u8 {
        if self.bits.is_empty() {
            let (mut h, w) = schedule(self.o.station, self.msg_k);
            h.zcount = ((self.zcount_bits as f64 / self.o.bit_rate / 0.6) as u64 % 6000) as u16;
            let b = rtcm::encode_message(&h, &w, u8::from(self.o.inverted), &mut self.prev);
            self.zcount_bits += b.len() as u64;
            self.bits.extend(b);
            self.msg_k += 1;
        }
        self.bits.pop_front().unwrap_or(0)
    }
}

impl Generator for DgpsGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let sps = FS / (self.o.bit_rate * self.o.rate_scale);
        let dev = self.o.bit_rate / 4.0;
        let amp = f64::from(self.o.amp);
        for o in out.iter_mut() {
            while self.left == 0 {
                self.bit = self.next_bit();
                let k = self.bit_k as f64;
                self.left = ((k + 1.0) * sps).round() as u64 - (k * sps).round() as u64;
                self.bit_k += 1;
            }
            self.left -= 1;
            *o = Complex32::new(
                (amp * self.phase.cos()) as f32,
                (amp * self.phase.sin()) as f32,
            );
            let f = self.o.offset_hz + if self.bit != 0 { dev } else { -dev };
            self.phase = (self.phase + 2.0 * PI * f / FS).rem_euclid(2.0 * PI);
        }
    }
}
