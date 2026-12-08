// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HFDL, the HF data link of aircraft (ARINC 635 / ICAO Doc 9741): 1800 baud PSK bursts in 32 s TDMA frames on the
//! ground stations' HF channels. Every channel of the station table inside the input band is received at once.
//! Squitters give the ground stations and their frequencies; logons tie aircraft ids to ICAO addresses; performance
//! and frequency data and ACARS position reports give positions. Port of the C++ `core/src/hfdl` receiver on top of
//! `rust/onair_hfdl` (bit layers, PDU parser, station table) and `rust/onair_acars`.

pub mod acars;
pub mod chan;
pub mod layers;
pub mod signal;

#[cfg(test)]
mod tests;

use crate::util::{clean, db};
use chan::{Burst, Chan, IN_RATE};
use layers::CARRIER_HZ;
use onair_core::{Complex32, Decode, ModeId, Param, Receiver, RxOutput, RxStatus, TableOut};
use onair_dsp::Resampler;
use onair_hfdl::parse::{self, Msg};
use onair_hfdl::{phy, stations};
use std::collections::{BTreeMap, HashMap, VecDeque};

const REPORT_SEC: f64 = 0.25;
const MAX_MESSAGES: usize = 500;
const SHOW_MESSAGES: usize = 200;
const MAX_AIRCRAFT: usize = 10_000;
const MAX_TRACK: usize = 24;
const DEFAULT_CENTER: f64 = 8.9e6;

/// One decoded SPDU or LPDU.
#[derive(Clone, Debug, Default)]
pub struct Message {
    pub time_sec: f64,
    pub freq_hz: f64,
    pub squitter: bool,
    pub uplink: bool,
    pub gs_id: i32,
    pub ac_id: i32,
    pub icao: u32,
    pub kind: String,
    pub hfnpdu: String,
    pub summary: String,
    pub detail: String,
    pub reg: String,
    pub flight: String,
    pub pos: Option<(f64, f64)>,
    pub alt_ft: Option<i32>,
    pub pos_kind: String,
    pub acars: Option<acars::Acars>,
    pub utc_sync: bool,
    pub frame_index: i32,
    pub active_khz: Vec<i32>,
    pub snr_db: f32,
    pub level_db: f32,
    pub cfo_hz: f64,
    pub bps: i32,
    pub slots: i32,
}

fn text(b: &[u8]) -> String {
    String::from_utf8_lossy(b).into_owned()
}

/// The messages of a decoded PDU (C++ `hfdlParsePdu` and `hfdlReadAcars`); empty when no check sequence is right.
pub fn parse_pdu(pdu: &[u8]) -> Vec<Message> {
    let mut msgs = vec![Msg::default(); 32];
    let Some(n) = parse::parse_pdu(pdu, &mut msgs) else {
        return Vec::new();
    };
    msgs[..n]
        .iter()
        .map(|m| {
            let mut o = Message {
                squitter: m.squitter != 0,
                uplink: m.uplink != 0,
                gs_id: m.gs_id,
                ac_id: m.ac_id,
                icao: m.icao,
                kind: text(m.kind.as_bytes()),
                hfnpdu: text(m.hfnpdu.as_bytes()),
                summary: text(m.summary.as_bytes()),
                detail: text(m.detail.as_bytes()),
                flight: text(m.flight.as_bytes()).trim().to_owned(),
                pos: (m.has_pos != 0).then_some((m.lat, m.lon)),
                pos_kind: text(m.pos_kind.as_bytes()),
                utc_sync: m.utc_sync != 0,
                frame_index: m.frame_index,
                active_khz: m.active_khz[..(m.active_n.clamp(0, 20) as usize)].to_vec(),
                ..Default::default()
            };
            if m.acars != 0 && m.acars_at >= 0 {
                let a0 = m.acars_at as usize;
                let a1 = (a0 + m.acars_len.max(0) as usize).min(pdu.len());
                let a = acars::read(&pdu[a0.min(a1)..a1]);
                o.hfnpdu = "ACARS".into();
                o.summary = a.summary.clone();
                o.detail.push_str(&a.detail);
                o.reg = a.reg.trim_start_matches('.').to_owned();
                if o.flight.is_empty() {
                    o.flight = a.flight.clone();
                }
                if a.pos.is_some() {
                    o.pos = a.pos;
                    o.alt_ft = a.alt_ft;
                    o.pos_kind = a.pos_kind.clone();
                }
                o.acars = Some(a);
            }
            o
        })
        .collect()
}

/// An aircraft in the table.
#[derive(Clone, Debug, Default)]
pub struct Aircraft {
    pub key: u32,
    pub icao: u32,
    pub ac_id: i32,
    pub gs_id: i32,
    pub reg: String,
    pub flight: String,
    pub logged_on: bool,
    pub pos: Option<(f64, f64)>,
    pub alt_ft: Option<i32>,
    pub pos_kind: String,
    pub track: Vec<(f64, f64, f64)>,
    pub messages: u64,
    pub freq_hz: f64,
    pub level_db: f32,
    pub last: f64,
}

/// A ground station in the table.
#[derive(Clone, Debug, Default)]
pub struct Station {
    pub id: i32,
    pub name: String,
    pub pos: Option<(f64, f64)>,
    pub squitters: u64,
    pub messages: u64,
    pub freq_hz: f64,
    pub utc_sync: bool,
    pub frame_index: i32,
    pub active_khz: Vec<i32>,
    pub level_db: f32,
    pub last: f64,
}

/// The HFDL dials (Hz) of the station table whose carriers lie within `half` Hz of `center`.
pub fn channels_near(center: f64, half: f64) -> Vec<f64> {
    let mut o: Vec<f64> = Vec::new();
    for s in stations::STATIONS.iter() {
        for &k in s.khz {
            let f = k as f64 * 1e3;
            if (f + CARRIER_HZ - center).abs() <= half && !o.contains(&f) {
                o.push(f);
            }
        }
    }
    o.sort_by(f64::total_cmp);
    o
}

/// The HFDL receiver.
pub struct HfdlRx {
    rs: Option<Resampler>,
    tmp: Vec<Complex32>,
    buf: Vec<Complex32>,
    center: f64,
    want: Vec<f64>,
    chans: Vec<Chan>,
    chans_t0: f64,
    rebuild: bool,
    n_in: u64,
    bursts: Vec<Burst>,
    messages: VecDeque<Message>,
    aircraft: Vec<Aircraft>,
    stations: BTreeMap<i32, Station>,
    ac_icao: HashMap<u32, u32>,
    expiry: f64,
    good: u64,
    bad: u64,
    squitters: u64,
    positions: u64,
    acars_msgs: u64,
    by_rate: [u64; 4],
    last_good: f64,
    last_burst: f64,
    snr: f32,
    level: f32,
    next_report: f64,
    decodes: u64,
}

impl HfdlRx {
    pub fn new(fs: f64) -> HfdlRx {
        let rs = ((fs / IN_RATE - 1.0).abs() > 1e-9 && fs > 0.0)
            .then(|| Resampler::with_passband(fs, IN_RATE, 0.9));
        HfdlRx {
            rs,
            tmp: Vec::new(),
            buf: Vec::new(),
            center: DEFAULT_CENTER,
            want: Vec::new(),
            chans: Vec::new(),
            chans_t0: 0.0,
            rebuild: true,
            n_in: 0,
            bursts: Vec::new(),
            messages: VecDeque::new(),
            aircraft: Vec::new(),
            stations: BTreeMap::new(),
            ac_icao: HashMap::new(),
            expiry: 6.0 * 3600.0,
            good: 0,
            bad: 0,
            squitters: 0,
            positions: 0,
            acars_msgs: 0,
            by_rate: [0; 4],
            last_good: -1e9,
            last_burst: -1e9,
            snr: 0.0,
            level: -120.0,
            next_report: 0.0,
            decodes: 0,
        }
    }
    pub fn now(&self) -> f64 {
        self.n_in as f64 / IN_RATE
    }
    pub fn messages(&self) -> &VecDeque<Message> {
        &self.messages
    }
    pub fn aircraft(&self) -> &[Aircraft] {
        &self.aircraft
    }
    pub fn stations(&self) -> &BTreeMap<i32, Station> {
        &self.stations
    }
    pub fn good(&self) -> u64 {
        self.good
    }
    pub fn bad(&self) -> u64 {
        self.bad
    }
    /// The channels received now (dial Hz).
    pub fn channel_dials(&mut self) -> Vec<f64> {
        self.setup();
        self.chans.iter().map(|c| c.dial).collect()
    }
    /// Receive only these dials (Hz); empty: every table channel in band.
    pub fn set_channels(&mut self, dials: &[f64]) {
        self.want = dials.to_vec();
        self.rebuild = true;
    }

    fn setup(&mut self) {
        if !self.rebuild {
            return;
        }
        self.rebuild = false;
        let half = IN_RATE / 2.0 - 3000.0;
        let list = if self.want.is_empty() {
            channels_near(self.center, half)
        } else {
            self.want
                .iter()
                .copied()
                .filter(|f| (f + CARRIER_HZ - self.center).abs() <= half)
                .collect()
        };
        self.chans = list
            .iter()
            .map(|&f| {
                let khz = (f / 1e3).round() as i32;
                let gs = if (f - khz as f64 * 1e3).abs() < 1.0 {
                    stations::station_on_khz(khz)
                } else {
                    0
                };
                Chan::new(f, f + CARRIER_HZ - self.center, gs)
            })
            .collect();
        self.chans_t0 = self.now();
    }

    fn station(&mut self, id: i32) -> &mut Station {
        self.stations.entry(id).or_insert_with(|| {
            let s = stations::station(id);
            Station {
                id,
                name: s.map(|s| text(stations::name_of(s))).unwrap_or_default(),
                pos: s.map(|s| (s.lat, s.lon)),
                ..Default::default()
            }
        })
    }

    fn note(&mut self, m: &mut Message) {
        let now = m.time_sec;
        let dial = m.freq_hz;
        if m.squitter {
            self.squitters += 1;
            let g = self.station(m.gs_id);
            g.squitters += 1;
            g.freq_hz = dial;
            g.last = now;
            g.level_db = m.level_db;
            g.utc_sync = m.utc_sync;
            g.frame_index = m.frame_index;
            g.active_khz = m.active_khz.clone();
            return;
        }
        if m.gs_id != 0 {
            let up = m.uplink;
            let g = self.station(m.gs_id);
            g.messages += 1;
            if up {
                g.last = now;
                g.freq_hz = dial;
            }
        }
        let slot = ((m.gs_id as u32) << 8) | (m.ac_id as u32 & 0xFF);
        if (m.kind == "Logon confirm" || m.kind == "Logon resume confirm")
            && m.icao != 0
            && m.ac_id >= 0
            && self.ac_icao.len() < MAX_AIRCRAFT
        {
            self.ac_icao.insert(slot, m.icao);
        }
        if m.icao == 0
            && m.ac_id > 0
            && let Some(&ic) = self.ac_icao.get(&slot)
        {
            m.icao = ic;
        }
        if m.acars.is_some() {
            self.acars_msgs += 1;
        }
        if m.icao == 0 && m.ac_id <= 0 && m.reg.is_empty() {
            return;
        }
        let key = if m.icao != 0 {
            m.icao
        } else {
            0x100_0000 | slot
        };
        let mut idx = self.aircraft.iter().position(|a| a.key == key);
        if idx.is_none() && m.icao != 0 {
            idx = self
                .aircraft
                .iter()
                .position(|a| a.key == 0x100_0000 | slot);
            if let Some(i) = idx {
                self.aircraft[i].key = key;
            }
        }
        let i = match idx {
            Some(i) => i,
            None => {
                self.aircraft.push(Aircraft {
                    key,
                    ..Default::default()
                });
                self.aircraft.len() - 1
            }
        };
        let a = &mut self.aircraft[i];
        if m.icao != 0 {
            a.icao = m.icao;
        }
        if m.ac_id > 0 {
            a.ac_id = m.ac_id;
        }
        a.gs_id = m.gs_id;
        if !m.reg.is_empty() {
            a.reg = m.reg.clone();
        }
        if !m.flight.is_empty() {
            a.flight = m.flight.clone();
        }
        a.messages += 1;
        a.freq_hz = dial;
        a.last = now;
        if !m.uplink {
            a.level_db = m.level_db;
        }
        if m.kind == "Logon confirm" {
            a.logged_on = true;
        }
        if m.kind == "Logoff request" || m.kind == "Logon denied" {
            a.logged_on = false;
        }
        if let Some((la, lo)) = m.pos {
            self.positions += 1;
            a.pos = Some((la, lo));
            a.pos_kind = m.pos_kind.clone();
            if m.alt_ft.is_some() {
                a.alt_ft = m.alt_ft;
            }
            a.track.push((la, lo, now));
            if a.track.len() > MAX_TRACK {
                a.track.remove(0);
            }
        }
        // most recently heard first
        let a = self.aircraft.remove(i);
        self.aircraft.insert(0, a);
        self.aircraft.truncate(MAX_AIRCRAFT);
    }

    fn handle(&mut self, dial: f64, b: Burst, out: &mut RxOutput) {
        self.last_burst = b.t_start;
        if !b.ok {
            self.bad += 1;
            return;
        }
        let msgs = parse_pdu(&b.pdu);
        if msgs.is_empty() {
            self.bad += 1;
            return;
        }
        self.good += 1;
        self.by_rate[b.m1 & 3] += 1;
        self.last_good = b.t_start;
        self.snr = b.snr_db;
        let r = phy::rate(b.m1 as i32);
        for mut m in msgs {
            m.time_sec = b.t_start;
            m.freq_hz = dial;
            m.snr_db = b.snr_db;
            m.level_db = b.level_db;
            m.cfo_hz = b.cfo_hz;
            m.bps = r.bps;
            m.slots = if r.two_slots != 0 { 2 } else { 1 };
            self.note(&mut m);
            out.decodes.push(self.decode_of(&m));
            self.decodes += 1;
            self.messages.push_front(m);
            self.messages.truncate(MAX_MESSAGES);
        }
    }

    fn decode_of(&self, m: &Message) -> Decode {
        let mut d = Decode::new(crate::HFDL, m.summary.clone())
            .field("kind", &m.kind)
            .field("direction", if m.uplink { "uplink" } else { "downlink" })
            .field("freq_khz", format!("{:.0}", m.freq_hz / 1e3))
            .field("gs_id", m.gs_id)
            .field("bps", m.bps)
            .field("snr_db", format!("{:.1}", m.snr_db))
            .field("cfo_hz", format!("{:.1}", m.cfo_hz));
        if let Some(s) = self.stations.get(&m.gs_id) {
            d = d.field("ground_station", &s.name);
        }
        if !m.hfnpdu.is_empty() {
            d = d.field("hfnpdu", &m.hfnpdu);
        }
        if m.ac_id >= 0 && !m.squitter {
            d = d.field("aircraft_id", m.ac_id);
        }
        if m.icao != 0 {
            d = d.field("icao", format!("{:06X}", m.icao));
        }
        if !m.reg.is_empty() {
            d = d.field("registration", &m.reg);
        }
        if !m.flight.is_empty() {
            d = d.field("flight", &m.flight);
        }
        if let Some(a) = &m.acars {
            d = d.field("label", &a.label).field("text", &a.text);
        }
        if let Some(a) = m.alt_ft {
            d = d.field("altitude_ft", a);
        }
        if !m.pos_kind.is_empty() {
            d = d.field("position_kind", &m.pos_kind);
        }
        d = d.field("detail", m.detail.trim_end());
        if let Some((la, lo)) = m.pos {
            d = d.at(la, lo);
        } else if m.squitter
            && let Some((la, lo)) = self.stations.get(&m.gs_id).and_then(|s| s.pos)
        {
            d = d.at(la, lo);
        }
        d
    }

    fn report(&self, now: f64, out: &mut RxOutput) {
        let cols = |v: &[&str]| v.iter().map(|s| (*s).to_owned()).collect::<Vec<_>>();
        let opt = |v: Option<String>| v.unwrap_or_default();
        out.tables.push(TableOut {
            key: "messages".into(),
            title: "HFDL messages".into(),
            columns: cols(&[
                "time s",
                "kHz",
                "ground station",
                "dir",
                "kind",
                "aircraft",
                "summary",
                "bit/s",
                "SNR dB",
            ]),
            rows: self
                .messages
                .iter()
                .take(SHOW_MESSAGES)
                .map(|m| {
                    vec![
                        format!("{:.1}", m.time_sec),
                        format!("{:.0}", m.freq_hz / 1e3),
                        m.gs_id.to_string(),
                        if m.uplink { "up" } else { "down" }.into(),
                        m.kind.clone(),
                        if m.icao != 0 {
                            format!("{:06X}", m.icao)
                        } else if m.ac_id > 0 && !m.squitter {
                            format!("id {}", m.ac_id)
                        } else {
                            String::new()
                        },
                        m.summary.clone(),
                        m.bps.to_string(),
                        format!("{:.1}", m.snr_db),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "aircraft".into(),
            title: "Aircraft".into(),
            columns: cols(&[
                "ICAO",
                "id",
                "registration",
                "flight",
                "ground station",
                "logged on",
                "position",
                "altitude ft",
                "position from",
                "messages",
                "kHz",
                "level dB",
                "age s",
            ]),
            rows: self
                .aircraft
                .iter()
                .map(|a| {
                    vec![
                        if a.icao != 0 {
                            format!("{:06X}", a.icao)
                        } else {
                            String::new()
                        },
                        if a.ac_id > 0 {
                            a.ac_id.to_string()
                        } else {
                            String::new()
                        },
                        a.reg.clone(),
                        a.flight.clone(),
                        a.gs_id.to_string(),
                        if a.logged_on { "yes" } else { "" }.into(),
                        opt(a.pos.map(|(la, lo)| format!("{la:.4} {lo:.4}"))),
                        opt(a.alt_ft.map(|v| v.to_string())),
                        a.pos_kind.clone(),
                        a.messages.to_string(),
                        format!("{:.0}", a.freq_hz / 1e3),
                        format!("{:.1}", a.level_db),
                        format!("{:.0}", now - a.last),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "stations".into(),
            title: "Ground stations".into(),
            columns: cols(&[
                "id",
                "name",
                "position",
                "heard on kHz",
                "squitters",
                "messages",
                "UTC",
                "frame",
                "frequencies in use",
                "level dB",
                "age s",
            ]),
            rows: self
                .stations
                .values()
                .map(|g| {
                    vec![
                        g.id.to_string(),
                        g.name.clone(),
                        opt(g.pos.map(|(la, lo)| format!("{la:.1} {lo:.1}"))),
                        if g.freq_hz > 0.0 {
                            format!("{:.0}", g.freq_hz / 1e3)
                        } else {
                            String::new()
                        },
                        g.squitters.to_string(),
                        g.messages.to_string(),
                        if g.squitters > 0 {
                            if g.utc_sync { "yes" } else { "no" }
                        } else {
                            ""
                        }
                        .into(),
                        if g.squitters > 0 {
                            g.frame_index.to_string()
                        } else {
                            String::new()
                        },
                        g.active_khz
                            .iter()
                            .map(|k| k.to_string())
                            .collect::<Vec<_>>()
                            .join(" "),
                        format!("{:.1}", g.level_db),
                        if g.last > 0.0 {
                            format!("{:.0}", now - g.last)
                        } else {
                            String::new()
                        },
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "channels".into(),
            title: "Channels".into(),
            columns: cols(&[
                "kHz",
                "ground station",
                "bursts",
                "good",
                "bad",
                "level dB",
                "SNR dB",
                "offset Hz",
                "noise dB",
                "last bit/s",
            ]),
            rows: self
                .chans
                .iter()
                .map(|c| {
                    vec![
                        format!("{:.0}", c.dial / 1e3),
                        if c.gs_id > 0 {
                            c.gs_id.to_string()
                        } else {
                            String::new()
                        },
                        c.info.bursts.to_string(),
                        c.info.good.to_string(),
                        c.info.bad.to_string(),
                        format!("{:.1}", c.info.level_db),
                        format!("{:.1}", c.info.snr_db),
                        format!("{:.1}", c.info.cfo_hz),
                        format!("{:.1}", c.info.noise_db),
                        if c.info.last_bps > 0 {
                            c.info.last_bps.to_string()
                        } else {
                            String::new()
                        },
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for HfdlRx {
    fn mode(&self) -> ModeId {
        crate::HFDL
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.setup();
        self.buf.clear();
        self.buf.extend(iq.iter().map(|&v| clean(v)));
        let e: f64 = self
            .buf
            .iter()
            .step_by(16)
            .map(|v| v.norm_sqr() as f64)
            .sum();
        self.level = db(e / self.buf.len().div_ceil(16) as f64);
        let x = if let Some(r) = &mut self.rs {
            r.process(&self.buf, &mut self.tmp);
            std::mem::take(&mut self.tmp)
        } else {
            std::mem::take(&mut self.buf)
        };
        let mut bursts = std::mem::take(&mut self.bursts);
        let t0 = self.chans_t0;
        let mut found: Vec<(f64, Burst)> = Vec::new();
        for c in self.chans.iter_mut() {
            bursts.clear();
            c.feed(&x, t0, &mut bursts);
            let dial = c.dial;
            found.extend(bursts.drain(..).map(|b| (dial, b)));
        }
        self.bursts = bursts;
        self.n_in += x.len() as u64;
        if self.rs.is_some() {
            self.tmp = x;
        } else {
            self.buf = x;
        }
        // in time order, whatever the channel
        found.sort_by(|a, b| a.1.t_start.total_cmp(&b.1.t_start));
        for (dial, b) in found {
            self.handle(dial, b, out);
        }
        let now = self.now();
        if now >= self.next_report {
            self.next_report = now + REPORT_SEC;
            let e = self.expiry;
            self.aircraft.retain(|a| now - a.last <= e);
            self.report(now, out);
        }
    }
    fn status(&self) -> RxStatus {
        let now = self.now();
        let locked = now - self.last_good < 120.0;
        RxStatus {
            locked,
            level_db: self.level,
            snr_db: locked.then_some(self.snr),
            text: format!(
                "{} channels, {} ground stations, {} aircraft, {} with position, {} good / {} bad bursts",
                self.chans.len(),
                self.stations.values().filter(|s| s.squitters > 0).count(),
                self.aircraft.len(),
                self.aircraft.iter().filter(|a| a.pos.is_some()).count(),
                self.good,
                self.bad
            ),
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.rebuild = true;
        if let Some(r) = &mut self.rs {
            r.reset();
        }
        self.last_good = -1e9;
        self.last_burst = -1e9;
    }
    fn params(&self) -> Vec<Param> {
        let ch: Vec<String> = self
            .want
            .iter()
            .map(|f| format!("{:.0}", f / 1e3))
            .collect();
        vec![
            Param::text(
                "channels",
                "Channels (kHz, empty: every station channel in band)",
                &ch.join(" "),
            ),
            Param::float(
                "expiry_s",
                "Aircraft leave the table after (s)",
                self.expiry,
                60.0,
                7.0 * 86400.0,
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> onair_core::Result<()> {
        match key {
            "channels" => {
                let mut v = Vec::new();
                for t in value.split([' ', ',', ';']).filter(|t| !t.is_empty()) {
                    match t.parse::<f64>() {
                        Ok(k) if k.is_finite() && (1000.0..=30000.0).contains(&k) => {
                            v.push(k * 1e3)
                        }
                        _ => {
                            return Err(onair_core::Error::Format(format!(
                                "\"{t}\": not a frequency in kHz (1000 to 30000)"
                            )));
                        }
                    }
                }
                self.set_channels(&v);
                Ok(())
            }
            "expiry_s" => {
                self.params()[1].kind.check(value)?;
                self.expiry = value.trim().parse().unwrap_or(self.expiry);
                Ok(())
            }
            _ => Err(onair_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            ))),
        }
    }
    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        if f.is_finite() && f > 0.0 && (f - self.center).abs() > 0.5 {
            self.center = f;
            self.rebuild = true;
        }
    }
}
