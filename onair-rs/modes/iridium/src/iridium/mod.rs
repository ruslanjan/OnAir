// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Iridium: burst detection over the L-band channel set, DQPSK demodulation, frames (ring alert, broadcast, sync, paging,
//! messaging, data, voice), pager messages, short burst data with ACARS and SafetyCast. Port of `core/src/iridium`.
//!
//! The C++ runs the demodulator on a worker thread fed from a ring of samples; here everything runs in `process`, in sample
//! order, so the decodes never depend on timing or on the block size.

pub mod frame;
pub mod phy;
pub mod sbd;
pub mod synth;

#[cfg(test)]
mod tests;

use crate::acarspos::{decode_text, label_text, parse_text_position};
use crate::util::{clean, cut, utc_text};
use frame::{BurstBits, Frame, FrameType, MsgAssembler, decode_burst};
use onair_core::{
    Complex32 as C, Decode, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use phy::{
    BurstDemod, BurstDetector, DetectedBurst, MAX_SYMBOLS_NORMAL, MAX_SYMBOLS_SIMPLEX,
    SIMPLEX_MIN_HZ,
};
use sbd::{IdaAssembler, IdaPacket, acars_reg, parse_sbd, safetycast_from_sbd};
use std::collections::{BTreeMap, VecDeque};

pub const ID: ModeId = ModeId("iridium");
/// Input rate: an RTL-SDR's 2.4 MS/s on 1626.25 MHz covers the simplex channels (ring alerts, pager) and the duplex
/// channels from 1625.2 MHz. The receiver works at any rate (the C++ default is 10 MS/s for the whole band).
pub const RATE: f64 = 2.4e6;
pub const DEFAULT_HZ: f64 = 1626.25e6;

const MAX_LIST: usize = 100;
const QUEUE_CAP: usize = 256;

#[derive(Clone, Default)]
struct SatInfo {
    frames: u64,
    beams: Vec<i32>,
    pos: Option<(f64, f64, f64)>,
    last_heard: f64,
    last_decode: f64,
    last_time_decode: f64,
    ira: u64,
    ibc: u64,
}

#[derive(Clone)]
struct AcarsMsg {
    time: f64,
    downlink: bool,
    reg: String,
    label: String,
    block_id: char,
    flight: String,
    text: String,
    more: bool,
    updated: f64,
    keys: Vec<String>,
    repeats: u32,
    crc: i32,
    freq_hz: f64,
    emitted: bool,
}

#[derive(Clone, Default)]
struct Aircraft {
    reg: String,
    icao: u32,
    flight: String,
    messages: u32,
    last_label: String,
    last_heard: f64,
    pos: Option<(f64, f64)>,
    alt_ft: Option<i32>,
}

#[derive(Clone)]
struct Recent {
    t: f64,
    f: f64,
    level: f32,
}

/// The Iridium receiver.
pub struct IridiumRx {
    rate: f64,
    center_hz: f64,
    thr_db: f64,
    soft: bool,
    det: BurstDetector,
    demod: BurstDemod,
    ring: Vec<C>,
    mask: u64,
    written: u64,
    found: Vec<DetectedBurst>,
    waiting: VecDeque<DetectedBurst>,
    recent: VecDeque<Recent>,
    pager: MsgAssembler,
    ida: IdaAssembler,
    // statistics
    bursts: u64,
    demodulated: u64,
    uw_ok: u64,
    frames_ok: u64,
    frames_bad: u64,
    dropped: u64,
    duplicates: u64,
    type_count: BTreeMap<String, u64>,
    snr_sum: f64,
    snr_n: u64,
    snr_db: Option<f32>,
    level_db: f32,
    last_ok: f64,
    decodes: u64,
    next_report: u64,
    // tables
    sats: BTreeMap<i32, SatInfo>,
    ring_alerts: VecDeque<Vec<String>>,
    pager_msgs: VecDeque<Vec<String>>,
    acars: Vec<AcarsMsg>,
    acars_repeats: u64,
    aircraft: Vec<Aircraft>,
    safetycast: Vec<(sbd::SafetyCast, u32, f64)>,
    packets: u64,
    iridium_utc: Option<(f64, f64)>,
}

impl Default for IridiumRx {
    fn default() -> Self {
        Self::new()
    }
}

impl IridiumRx {
    pub fn new() -> IridiumRx {
        Self::with_rate(RATE)
    }
    pub fn with_rate(rate: f64) -> IridiumRx {
        let rate = if rate.is_finite() && rate >= 100e3 {
            rate
        } else {
            RATE
        };
        // 0.15 s of input or more: the longest burst with its margins and the detector's delay
        let mut n = 1usize << 16;
        while (n as f64) < 0.15 * rate {
            n <<= 1;
        }
        IridiumRx {
            rate,
            center_hz: DEFAULT_HZ,
            thr_db: 13.0,
            soft: true,
            det: BurstDetector::new(rate, 13.0),
            demod: BurstDemod::new(rate),
            ring: vec![C::default(); n],
            mask: n as u64 - 1,
            written: 0,
            found: Vec::new(),
            waiting: VecDeque::new(),
            recent: VecDeque::new(),
            pager: MsgAssembler::default(),
            ida: IdaAssembler::default(),
            bursts: 0,
            demodulated: 0,
            uw_ok: 0,
            frames_ok: 0,
            frames_bad: 0,
            dropped: 0,
            duplicates: 0,
            type_count: BTreeMap::new(),
            snr_sum: 0.0,
            snr_n: 0,
            snr_db: None,
            level_db: -100.0,
            last_ok: -1e9,
            decodes: 0,
            next_report: (rate) as u64,
            sats: BTreeMap::new(),
            ring_alerts: VecDeque::new(),
            pager_msgs: VecDeque::new(),
            acars: Vec::new(),
            acars_repeats: 0,
            aircraft: Vec::new(),
            safetycast: Vec::new(),
            packets: 0,
            iridium_utc: None,
        }
    }

    fn now(&self) -> f64 {
        self.written as f64 / self.rate
    }

    fn push_decode(&mut self, out: &mut RxOutput, d: Decode) {
        self.decodes += 1;
        out.decodes.push(d);
    }

    fn handle_burst(&mut self, b: DetectedBurst, out: &mut RxOutput) {
        let len = b.end.saturating_sub(b.start);
        let size = self.ring.len() as u64;
        if self.written.saturating_sub(b.start) > size || len > size / 2 || len == 0 {
            self.dropped += 1;
            return;
        }
        let seg: Vec<C> = (b.start..b.end)
            .map(|i| self.ring[(i & self.mask) as usize])
            .collect();
        let t_burst = b.start as f64 / self.rate;
        let abs_hz = self.center_hz + b.freq_hz;
        let max_sym = if abs_hz >= SIMPLEX_MIN_HZ - 40e3 {
            MAX_SYMBOLS_SIMPLEX
        } else {
            MAX_SYMBOLS_NORMAL
        };
        let mut d = self.demod.demod(&seg, b.freq_hz, max_sym);
        if d.found {
            self.demodulated += 1;
        }
        if !d.uw_ok {
            return;
        }
        let t_uw = t_burst + d.uw_time;
        if self.recent.iter().any(|q| {
            (q.t - t_uw).abs() < 2e-4
                && ((q.f - d.freq_hz).abs() < 3e3
                    || ((q.f - d.freq_hz).abs() < 110e3 && q.level > d.level_db + 15.0))
        }) {
            self.duplicates += 1;
            return;
        }
        self.recent.push_back(Recent {
            t: t_uw,
            f: d.freq_hz,
            level: d.level_db,
        });
        if self.recent.len() > 64 {
            self.recent.pop_front();
        }
        self.uw_ok += 1;
        self.snr_sum += d.snr_db as f64;
        self.snr_n += 1;
        self.level_db = d.level_db;
        let bb = BurstBits {
            bits: std::mem::take(&mut d.bits),
            downlink: d.downlink,
            freq_hz: self.center_hz + d.freq_hz,
            time_sec: t_uw,
            level_db: d.level_db as f64,
            confidence: d.confidence as f64,
            snr_db: d.snr_db as f64,
            ref_unix: 0.0,
            rel: if self.soft {
                std::mem::take(&mut d.rel)
            } else {
                Vec::new()
            },
        };
        let f = decode_burst(&bb);
        *self.type_count.entry(f.type_name.clone()).or_insert(0) += 1;
        if f.ok {
            self.frames_ok += 1;
            self.last_ok = t_uw;
        } else if f.ftype != FrameType::Voice {
            self.frames_bad += 1;
        }
        if f.ok {
            self.frame_ok(&f, &bb, out);
        }
    }

    fn frame_ok(&mut self, f: &Frame, bb: &BurstBits, out: &mut RxOutput) {
        let t = bb.time_sec;
        if f.sat_id >= 0 && f.sat_id < 128 {
            let s = self.sats.entry(f.sat_id).or_insert_with(|| SatInfo {
                last_decode: -1e9,
                last_time_decode: -1e9,
                ..Default::default()
            });
            s.frames += 1;
            s.last_heard = t;
            if (0..64).contains(&f.beam_id) && !s.beams.contains(&f.beam_id) && s.beams.len() < 48 {
                s.beams.push(f.beam_id);
                s.beams.sort_unstable();
            }
        }
        match f.ftype {
            FrameType::Ira => self.ring_alert(f, bb, out),
            FrameType::Ibc => {
                let Some(s) = self.sats.get_mut(&f.sat_id) else {
                    return;
                };
                s.ibc += 1;
                if f.has_time {
                    self.iridium_utc = Some((f.unix_time, t));
                    if t - s.last_time_decode >= 60.0 {
                        s.last_time_decode = t;
                        let d = Decode::new(
                            ID,
                            format!(
                                "IBC sat {} beam {}: Iridium time {} UTC",
                                f.sat_id,
                                f.beam_id,
                                utc_text(f.unix_time)
                            ),
                        )
                        .field("type", "IBC")
                        .field("satellite", f.sat_id)
                        .field("beam", f.beam_id)
                        .field("iridium_time", utc_text(f.unix_time))
                        .field("frame_counter", f.lbfc)
                        .field("freq_mhz", format!("{:.4}", bb.freq_hz / 1e6));
                        self.push_decode(out, d);
                    }
                }
            }
            FrameType::Msg => {
                for m in self.pager.feed(f, t) {
                    let d = Decode::new(
                        ID,
                        format!(
                            "Pager {}{}: {}",
                            m.ric,
                            if m.complete { "" } else { " (incomplete)" },
                            cut(&m.text, 120)
                        ),
                    )
                    .field("type", "MSG")
                    .field("ric", m.ric)
                    .field("seq", m.seq)
                    .field("format", if m.fmt == 5 { "ASCII" } else { "BCD" })
                    .field("complete", m.complete)
                    .field("text", &m.text);
                    self.pager_msgs.push_back(vec![
                        format!("{:.1}", m.time_sec),
                        m.ric.to_string(),
                        m.seq.to_string(),
                        if m.complete { "yes" } else { "no" }.into(),
                        cut(&m.text, 200),
                    ]);
                    if self.pager_msgs.len() > MAX_LIST {
                        self.pager_msgs.pop_front();
                    }
                    self.push_decode(out, d);
                }
            }
            FrameType::Ida => {
                let packets = self.ida.feed(f, bb.downlink, bb.freq_hz, t);
                for p in packets {
                    self.packet(p, out);
                }
            }
            _ => {}
        }
    }

    fn ring_alert(&mut self, f: &Frame, bb: &BurstBits, out: &mut RxOutput) {
        let t = bb.time_sec;
        let satellite = f.alt_km > 100.0;
        let tm: Vec<String> = f.tmsis.iter().map(|x| format!("{x:08x}")).collect();
        self.ring_alerts.push_back(vec![
            format!("{t:.2}"),
            f.sat_id.to_string(),
            f.beam_id.to_string(),
            format!("{:.3}", f.lat),
            format!("{:.3}", f.lon),
            format!("{:.0}", f.alt_km),
            tm.join(" "),
        ]);
        if self.ring_alerts.len() > 30 {
            self.ring_alerts.pop_front();
        }
        let Some(s) = self.sats.get_mut(&f.sat_id) else {
            return;
        };
        s.ira += 1;
        if satellite {
            s.pos = Some((f.lat, f.lon, f.alt_km));
        }
        // a ring alert is sent every 90 ms per beam: one decode per satellite every 5 s (all of them in the table)
        if t - s.last_decode >= 5.0 {
            s.last_decode = t;
            let what = if satellite {
                "satellite"
            } else {
                "beam centre"
            };
            let mut d = Decode::new(
                ID,
                format!(
                    "IRA sat {} beam {}: {what} {:.2} {:.2}{}{}",
                    f.sat_id,
                    f.beam_id,
                    f.lat,
                    f.lon,
                    if satellite {
                        format!(" {:.0} km", f.alt_km)
                    } else {
                        String::new()
                    },
                    if tm.is_empty() {
                        String::new()
                    } else {
                        format!(", paging {}", tm.join(" "))
                    }
                ),
            )
            .field("type", "IRA")
            .field("satellite", f.sat_id)
            .field("beam", f.beam_id)
            .field("position_of", what)
            .field("lat", format!("{:.4}", f.lat))
            .field("lon", format!("{:.4}", f.lon))
            .field("alt_km", format!("{:.0}", f.alt_km))
            .field("paged", f.paged)
            .field("freq_mhz", format!("{:.4}", bb.freq_hz / 1e6))
            .at(f.lat, f.lon);
            if !tm.is_empty() {
                d = d.field("tmsi", tm.join(" "));
            }
            self.push_decode(out, d);
        }
    }

    fn packet(&mut self, p: IdaPacket, out: &mut RxOutput) {
        if !p.complete {
            return;
        }
        self.packets += 1;
        let Some(sbd) = parse_sbd(&p.data, p.downlink) else {
            let d = Decode::new(ID, format!("SBD packet, {} bytes (not SBD)", p.data.len()))
                .field("type", "IDA packet")
                .field("hex", crate::util::hex(&p.data));
            self.push_decode(out, d);
            return;
        };
        if let Some(a) = &sbd.acars {
            self.acars_ingest(a, &p, out);
            return;
        }
        if let Some(m) = safetycast_from_sbd(&sbd) {
            if let Some(e) = self.safetycast.iter_mut().rev().find(|e| {
                e.0.msg_id == m.msg_id && e.0.c2 == m.c2 && e.0.c3 == m.c3 && e.0.text == m.text
            }) {
                e.1 += 1;
                return;
            }
            let mut d = Decode::new(
                ID,
                format!(
                    "SafetyCast {} {} {}: {}",
                    m.priority,
                    m.service,
                    m.area,
                    cut(&m.text, 100)
                ),
            )
            .field("type", "SafetyCast")
            .field("priority", &m.priority)
            .field("service", &m.service)
            .field("c2", m.c2)
            .field("address", &m.c3)
            .field("area", &m.area)
            .field("repetition", m.c4)
            .field("msg_id", m.msg_id)
            .field("test", m.test)
            .field("text", &m.text)
            .field("note", "carrier inferred (SBD), not verified on air");
            if m.area_kind >= 3 {
                d = d.at(m.lat, m.lon);
            }
            self.safetycast.push((m, 0, p.time_sec));
            if self.safetycast.len() > MAX_LIST {
                self.safetycast.remove(0);
            }
            self.push_decode(out, d);
            return;
        }
        let d = Decode::new(
            ID,
            format!(
                "SBD type {:04x}, {} payload bytes",
                sbd.sbd_type,
                sbd.payload.len()
            ),
        )
        .field("type", "SBD")
        .field("sbd_type", format!("{:04x}", sbd.sbd_type))
        .field("header", crate::util::hex(&sbd.header))
        .field("payload", crate::util::hex(&sbd.payload))
        .field("text", crate::util::printable7(&sbd.payload));
        self.push_decode(out, d);
    }

    fn acars_ingest(&mut self, a: &sbd::SbdAcars, p: &IdaPacket, out: &mut RxOutput) {
        let (kind, reg, icao) = acars_reg(&a.reg);
        let mut label = a.label.clone();
        if label.len() == 2 && label.ends_with('?') {
            label = format!("{}d", &label[..1]);
        }
        let key = format!("{}:{}:{}:{}", a.block_id, a.seq, a.flight, a.text);
        let t = p.time_sec;
        // a retransmission of a listed block
        for m in self.acars.iter_mut().rev().take(120) {
            if m.downlink == p.downlink
                && m.reg == reg
                && m.label == label
                && t - m.updated <= 180.0
                && m.keys.contains(&key)
            {
                m.repeats += 1;
                self.acars_repeats += 1;
                return;
            }
        }
        let mut idx = None;
        for (i, m) in self.acars.iter().enumerate().rev().take(60) {
            if m.more
                && m.downlink == p.downlink
                && m.reg == reg
                && m.label == label
                && m.block_id != a.block_id
                && t >= m.updated
                && t - m.updated <= 60.0
            {
                idx = Some(i);
                break;
            }
        }
        let i = match idx {
            Some(i) => {
                let m = &mut self.acars[i];
                m.text.push_str(&a.text);
                m.text = cut(&m.text, 4000);
                m.block_id = a.block_id;
                i
            }
            None => {
                self.acars.push(AcarsMsg {
                    time: t,
                    downlink: p.downlink,
                    reg: reg.clone(),
                    label: label.clone(),
                    block_id: a.block_id,
                    flight: a.flight.trim().to_string(),
                    text: a.text.clone(),
                    more: a.more,
                    updated: t,
                    keys: Vec::new(),
                    repeats: 0,
                    crc: a.crc,
                    freq_hz: p.freq_hz,
                    emitted: false,
                });
                if self.acars.len() > 200 {
                    self.acars.remove(0);
                }
                self.acars.len() - 1
            }
        };
        let m = &mut self.acars[i];
        m.updated = t;
        m.more = a.more;
        if m.keys.len() < 8 {
            m.keys.push(key);
        }
        m.crc = m.crc.max(a.crc);
        if m.more || m.emitted {
            return;
        }
        m.emitted = true;
        let m = m.clone();
        let from_aircraft = !p.downlink;
        let pos = if from_aircraft {
            parse_text_position(&m.label, &m.text)
        } else {
            None
        };
        let lt = label_text(&m.label);
        let dec = decode_text(&m.label, &m.text);
        let mut d = Decode::new(
            ID,
            format!(
                "ACARS {} {} {}{}: {}",
                if from_aircraft { "from" } else { "to" },
                if m.reg.is_empty() { "?" } else { &m.reg },
                m.label,
                if m.flight.is_empty() {
                    String::new()
                } else {
                    format!(" {}", m.flight)
                },
                cut(&m.text, 100)
            ),
        )
        .field("type", "ACARS")
        .field(
            "direction",
            if from_aircraft {
                "from aircraft"
            } else {
                "to aircraft"
            },
        )
        .field("registration", &m.reg)
        .field("label", &m.label)
        .field("label_text", &lt)
        .field("block_id", m.block_id)
        .field("flight", &m.flight)
        .field("text", &m.text)
        .field(
            "crc",
            ["not present", "ok", "bad"][m.crc.clamp(0, 2) as usize],
        )
        .field("freq_mhz", format!("{:.4}", m.freq_hz / 1e6));
        if !dec.is_empty() {
            d = d.field("decoded", &dec);
        }
        if kind == 2 {
            d = d.field("icao", format!("{icao:06X}"));
        }
        if let Some(pp) = &pos {
            d = d.field("position", &pp.kind).at(pp.lat, pp.lon);
            if let Some(a) = pp.alt_ft {
                d = d.field("alt_ft", a);
            }
        }
        // the aircraft list
        if !reg.is_empty() {
            let ac = match self.aircraft.iter().position(|x| x.reg == reg) {
                Some(j) => &mut self.aircraft[j],
                None => {
                    if self.aircraft.len() >= 200 {
                        self.aircraft.remove(0);
                    }
                    self.aircraft.push(Aircraft {
                        reg: reg.clone(),
                        icao,
                        ..Default::default()
                    });
                    self.aircraft.last_mut().expect("just pushed")
                }
            };
            ac.messages += 1;
            ac.last_label = m.label.clone();
            ac.last_heard = t;
            if from_aircraft && !m.flight.is_empty() {
                ac.flight = m.flight.clone();
            }
            if let Some(pp) = &pos {
                ac.pos = Some((pp.lat, pp.lon));
                ac.alt_ft = pp.alt_ft;
            }
        }
        self.push_decode(out, d);
    }

    fn report(&mut self, out: &mut RxOutput) {
        if self.snr_n > 0 {
            self.snr_db = Some((self.snr_sum / self.snr_n as f64) as f32);
            self.snr_sum = 0.0;
            self.snr_n = 0;
        }
        let mut sats = TableOut {
            key: "iridium_sats".into(),
            title: "Iridium satellites".into(),
            columns: [
                "sat",
                "frames",
                "ring alerts",
                "broadcasts",
                "beams",
                "lat",
                "lon",
                "alt km",
                "last heard s",
            ]
            .map(String::from)
            .to_vec(),
            rows: Vec::new(),
        };
        for (id, s) in &self.sats {
            let (la, lo, al) = s
                .pos
                .map(|p| {
                    (
                        format!("{:.2}", p.0),
                        format!("{:.2}", p.1),
                        format!("{:.0}", p.2),
                    )
                })
                .unwrap_or_default();
            sats.rows.push(vec![
                id.to_string(),
                s.frames.to_string(),
                s.ira.to_string(),
                s.ibc.to_string(),
                s.beams.len().to_string(),
                la,
                lo,
                al,
                format!("{:.1}", s.last_heard),
            ]);
        }
        out.tables.push(sats);
        let mut types = TableOut {
            key: "iridium_types".into(),
            title: "Iridium frames".into(),
            columns: ["type", "count"].map(String::from).to_vec(),
            rows: self
                .type_count
                .iter()
                .map(|(k, v)| vec![k.clone(), v.to_string()])
                .collect(),
        };
        for (k, v) in [
            ("bursts", self.bursts),
            ("demodulated", self.demodulated),
            ("unique word ok", self.uw_ok),
            ("frames ok", self.frames_ok),
            ("frames failed", self.frames_bad),
            ("duplicates", self.duplicates),
            ("dropped", self.dropped),
            ("SBD packets", self.packets),
            ("ACARS repeats", self.acars_repeats),
        ] {
            types.rows.push(vec![k.into(), v.to_string()]);
        }
        out.tables.push(types);
        out.tables.push(TableOut {
            key: "iridium_ring_alerts".into(),
            title: "Ring alerts".into(),
            columns: ["time s", "sat", "beam", "lat", "lon", "alt km", "paged"]
                .map(String::from)
                .to_vec(),
            rows: self.ring_alerts.iter().rev().cloned().collect(),
        });
        out.tables.push(TableOut {
            key: "iridium_pager".into(),
            title: "Pager messages".into(),
            columns: ["time s", "ric", "seq", "complete", "text"]
                .map(String::from)
                .to_vec(),
            rows: self.pager_msgs.iter().rev().cloned().collect(),
        });
        out.tables.push(TableOut {
            key: "iridium_acars".into(),
            title: "Iridium ACARS".into(),
            columns: [
                "time s",
                "dir",
                "registration",
                "label",
                "block",
                "flight",
                "repeats",
                "text",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .acars
                .iter()
                .rev()
                .take(MAX_LIST)
                .map(|m| {
                    vec![
                        format!("{:.1}", m.time),
                        if m.downlink { "to" } else { "from" }.into(),
                        m.reg.clone(),
                        m.label.clone(),
                        m.block_id.to_string(),
                        m.flight.clone(),
                        m.repeats.to_string(),
                        cut(&m.text, 200),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "iridium_aircraft".into(),
            title: "Aircraft (Iridium ACARS)".into(),
            columns: [
                "registration",
                "icao",
                "flight",
                "messages",
                "last label",
                "lat",
                "lon",
                "alt ft",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .aircraft
                .iter()
                .map(|a| {
                    let (la, lo) = a
                        .pos
                        .map(|p| (format!("{:.3}", p.0), format!("{:.3}", p.1)))
                        .unwrap_or_default();
                    vec![
                        a.reg.clone(),
                        if a.icao != 0 {
                            format!("{:06X}", a.icao)
                        } else {
                            String::new()
                        },
                        a.flight.clone(),
                        a.messages.to_string(),
                        a.last_label.clone(),
                        la,
                        lo,
                        a.alt_ft.map(|v| v.to_string()).unwrap_or_default(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "iridium_safetycast".into(),
            title: "SafetyCast (carrier inferred, not verified on air)".into(),
            columns: [
                "time s", "priority", "service", "area", "id", "repeats", "text",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .safetycast
                .iter()
                .rev()
                .map(|(m, r, t)| {
                    vec![
                        format!("{t:.1}"),
                        m.priority.clone(),
                        m.service.clone(),
                        m.area.clone(),
                        m.msg_id.to_string(),
                        r.to_string(),
                        cut(&m.text, 200),
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for IridiumRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[C], out: &mut RxOutput) {
        for chunk in iq.chunks(32768) {
            let start = self.written;
            for (i, &x) in chunk.iter().enumerate() {
                self.ring[((start + i as u64) & self.mask) as usize] = clean(x);
            }
            let cleaned: Vec<C> = (0..chunk.len())
                .map(|i| self.ring[((start + i as u64) & self.mask) as usize])
                .collect();
            self.found.clear();
            // the detector sees the samples in pieces of at most one FFT frame: the bursts that end come out in order
            let mut found = std::mem::take(&mut self.found);
            self.det.feed(&cleaned, &mut found);
            self.bursts += found.len() as u64;
            for b in found.drain(..) {
                if self.waiting.len() >= QUEUE_CAP {
                    self.dropped += 1;
                } else {
                    self.waiting.push_back(b);
                }
            }
            self.found = found;
            self.written += chunk.len() as u64;
            while let Some(b) = self.waiting.front().copied() {
                if b.end > self.written {
                    break;
                }
                self.waiting.pop_front();
                self.handle_burst(b, out);
            }
            if self.written >= self.next_report {
                self.next_report = self.written + self.rate as u64;
                let t = self.now();
                for m in self.pager.expire(t) {
                    let d = Decode::new(
                        ID,
                        format!("Pager {} (incomplete): {}", m.ric, cut(&m.text, 120)),
                    )
                    .field("type", "MSG")
                    .field("ric", m.ric)
                    .field("complete", false)
                    .field("text", &m.text);
                    self.push_decode(out, d);
                }
                self.report(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let now = self.now();
        let locked = now - self.last_ok < 2.0;
        let mut text = format!(
            "{} bursts, {} frames ok, {} satellites",
            self.bursts,
            self.frames_ok,
            self.sats.len()
        );
        if let Some((u, at)) = self.iridium_utc {
            text += &format!(", Iridium time {}", utc_text(u + (now - at)));
        }
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: self.snr_db,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let (c, thr, soft) = (self.center_hz, self.thr_db, self.soft);
        *self = IridiumRx::with_rate(self.rate);
        self.center_hz = c;
        self.thr_db = thr;
        self.soft = soft;
        self.det.set_threshold(thr);
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(
                "threshold",
                "Burst threshold (dB over noise)",
                self.thr_db,
                6.0,
                30.0,
            ),
            Param::bool("soft", "Soft repair of BCH blocks", self.soft),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| onair_core::Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        match key {
            "threshold" => {
                self.thr_db = value.trim().parse().unwrap_or(13.0);
                self.det.set_threshold(self.thr_db);
            }
            _ => self.soft = value == "true",
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let c = center + offset;
        if c.is_finite() && c > 0.0 {
            self.center_hz = c;
        }
    }
}
