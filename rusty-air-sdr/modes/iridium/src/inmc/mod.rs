// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat-C: the 1200 symbol/s BPSK TDM channel (NCS common channel or an LES TDM), its 8.64 s frames and the EGC messages
//! (SafetyNET: NAVAREA / METAREA warnings, forecasts, SAR; FleetNET). Port of `core/src/inmc`.
//!
//! The channel is decoded at the tuned frequency, with a carrier search of +-20 kHz. The C++ also searches the rest of the capture
//! for up to three more TDM channels; here the "Inmarsat (all carriers)" mode does that.

pub mod code;
pub mod pkt;
pub mod rx;
pub mod synth;

#[cfg(test)]
mod tests;

use crate::util::{clean, cut};
use rusty_air_sdr_core::{
    Complex32 as C, Decode, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use pkt::{Message, les_name, priority_name, sat_name, service_name};
use rx::Chan;
use std::collections::{BTreeMap, VecDeque};

pub const ID: ModeId = ModeId("inmarsat_c");
pub const RATE: f64 = 96000.0;
pub const DEFAULT_HZ: f64 = 1537.1e6;
const MAX_ROWS: usize = 150;

struct Row {
    time: f64,
    chan: u32,
    msg: Message,
}

/// One or more Inmarsat-C channels on one input, with the merged message list.
pub struct InmcCore {
    id: ModeId,
    prefix: &'static str,
    rate: f64,
    samples: u64,
    tick_len: u64,
    next_tick: u64,
    /// (channel number, channel)
    pub chans: Vec<(u32, Chan)>,
    next_no: u32,
    rows: VecDeque<Row>,
    pub decodes: u64,
    /// a message heard complete on another channel within the hour: counted, decoded once
    pub repeats: u64,
}

impl InmcCore {
    pub fn new(id: ModeId, prefix: &'static str, rate: f64) -> InmcCore {
        let rate = if rate.is_finite() && rate >= 48000.0 {
            rate
        } else {
            RATE
        };
        let tick_len = (rate / 4.0) as u64;
        InmcCore {
            id,
            prefix,
            rate,
            samples: 0,
            tick_len,
            next_tick: tick_len,
            chans: Vec::new(),
            next_no: 0,
            rows: VecDeque::new(),
            decodes: 0,
            repeats: 0,
        }
    }

    pub fn now(&self) -> f64 {
        self.samples as f64 / self.rate
    }

    /// A channel at `offset_hz` from 0 Hz of the input; returns its number.
    pub fn add_channel(&mut self, offset_hz: f64) -> u32 {
        let no = self.next_no;
        self.next_no += 1;
        self.chans.push((no, Chan::new(self.rate, offset_hz)));
        no
    }

    pub fn remove_channel(&mut self, no: u32) {
        self.chans.retain(|c| c.0 != no);
    }

    pub fn reset_channels(&mut self) {
        let offs: Vec<f64> = self.chans.iter().map(|c| c.1.offset_hz).collect();
        self.chans.clear();
        for o in offs {
            self.add_channel(o);
        }
    }

    /// Feed cleaned samples; decodes go to `out`.
    pub fn process(&mut self, x: &[C], out: &mut RxOutput) {
        let mut i = 0;
        while i < x.len() {
            let m = ((self.next_tick - self.samples) as usize).min(x.len() - i);
            for (no, c) in self.chans.iter_mut() {
                c.feed(&x[i..i + m]);
                let done = c.take_done();
                let no = *no;
                for msg in done {
                    let t = self.samples as f64 / self.rate;
                    if self.rows.iter().any(|r| {
                        r.chan != no
                            && t - r.time < 3600.0
                            && r.msg.service == msg.service
                            && r.msg.text == msg.text
                    }) {
                        self.repeats += 1;
                        continue;
                    }
                    let d = decode_of(self.id, &msg, no);
                    self.decodes += 1;
                    out.decodes.push(d);
                    self.rows.push_back(Row {
                        time: t,
                        chan: no,
                        msg,
                    });
                    while self.rows.len() > MAX_ROWS {
                        self.rows.pop_front();
                    }
                }
            }
            self.samples += m as u64;
            i += m;
            if self.samples >= self.next_tick {
                self.next_tick += self.tick_len;
                for (_, c) in self.chans.iter_mut() {
                    c.tick(0.25);
                }
            }
        }
    }

    pub fn locked(&self) -> bool {
        self.chans.iter().any(|c| c.1.state() == 2)
    }

    pub fn best_ebn0(&self) -> Option<f32> {
        self.chans
            .iter()
            .filter(|c| c.1.state() >= 1)
            .filter_map(|c| c.1.ebn0_db())
            .reduce(f32::max)
    }

    pub fn status_text(&self) -> String {
        let Some((_, c)) = self.chans.first() else {
            return "no channel".into();
        };
        let st = ["searching", "carrier locked", "frames decoding"][c.state() as usize];
        let mut s = format!(
            "{st}, {} frames ok, {} bad, {} messages",
            self.chans.iter().map(|c| c.1.stats.frames_ok).sum::<u64>(),
            self.chans.iter().map(|c| c.1.stats.frames_bad).sum::<u64>(),
            self.rows.len()
        );
        if c.parser.ncs.valid {
            s += &format!(
                ", {} {}, frame {}",
                sat_name(c.parser.ncs.sat),
                c.parser.ncs.channel_type_name,
                c.parser.ncs.frame_no
            );
        }
        if c.acquired {
            s += &format!(", carrier {:+.0} Hz", c.cfo_hz());
        }
        s
    }

    pub fn tables(&self, out: &mut RxOutput) {
        let p = self.prefix;
        let cols = |c: &[&str]| c.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        // the newest state of each message: the parser of a live channel knows how often it was seen
        let live = |r: &Row| -> Message {
            self.chans
                .iter()
                .find(|c| c.0 == r.chan)
                .and_then(|c| {
                    c.1.parser
                        .messages()
                        .into_iter()
                        .find(|m| m.id == r.msg.id && m.service == r.msg.service)
                        .cloned()
                })
                .filter(|m| m.text.starts_with(&r.msg.text[..r.msg.text.len().min(40)]))
                .unwrap_or_else(|| r.msg.clone())
        };
        out.tables.push(TableOut {
            key: format!("{p}_messages"),
            title: "Inmarsat-C EGC messages".into(),
            columns: cols(&[
                "time s", "channel", "id", "service", "priority", "area", "subject", "number",
                "station", "packets", "seen", "address", "text",
            ]),
            rows: self
                .rows
                .iter()
                .rev()
                .map(|r| {
                    let m = live(r);
                    vec![
                        format!("{:.1}", r.time),
                        r.chan.to_string(),
                        m.id.to_string(),
                        service_name(m.service).into(),
                        priority_name(m.priority).into(),
                        m.info.area.clone(),
                        m.info.subject.clone(),
                        m.info.ident.clone(),
                        les_name(m.sat, m.les_id).into(),
                        m.packets.to_string(),
                        m.seen.to_string(),
                        m.area_hex.clone(),
                        cut(&m.text.replace('\n', " "), 400),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: format!("{p}_channels"),
            title: "Inmarsat-C channels".into(),
            columns: cols(&[
                "channel",
                "kHz",
                "state",
                "Eb/N0 dB",
                "carrier Hz",
                "frame",
                "frames ok",
                "frames bad",
                "UW errors",
                "symbol errors",
                "slips",
                "region",
                "station",
                "type",
                "services",
            ]),
            rows: self
                .chans
                .iter()
                .map(|(no, c)| {
                    let n = &c.parser.ncs;
                    vec![
                        no.to_string(),
                        format!("{:+.3}", c.carrier_hz() / 1000.0),
                        ["searching", "carrier locked", "frames decoding"][c.state() as usize]
                            .into(),
                        c.ebn0_db().map(|v| format!("{v:.1}")).unwrap_or_default(),
                        if c.acquired {
                            format!("{:+.0}", c.cfo_hz())
                        } else {
                            String::new()
                        },
                        if n.valid {
                            format!("{} ({})", n.frame_no, pkt::frame_time_text(n.frame_no))
                        } else {
                            String::new()
                        },
                        c.stats.frames_ok.to_string(),
                        c.stats.frames_bad.to_string(),
                        format!("{:.1}", c.stats.uw_errors_avg),
                        format!("{:.3}", c.stats.symbol_error_rate),
                        c.stats.polarity_slips.to_string(),
                        if n.valid {
                            sat_name(n.sat).into()
                        } else {
                            String::new()
                        },
                        if n.valid {
                            les_name(n.sat, n.les_id).into()
                        } else {
                            String::new()
                        },
                        if n.valid {
                            n.channel_type_name.into()
                        } else {
                            String::new()
                        },
                        if n.valid {
                            pkt::services_text(n.services)
                        } else {
                            String::new()
                        },
                    ]
                })
                .collect(),
        });
        let mut counts: BTreeMap<u8, (u64, u64)> = BTreeMap::new();
        for (_, c) in &self.chans {
            for (d, n) in &c.parser.pkt_ok {
                counts.entry(*d).or_default().0 += n;
            }
            for (d, n) in &c.parser.pkt_bad {
                counts.entry(*d).or_default().1 += n;
            }
        }
        out.tables.push(TableOut {
            key: format!("{p}_packets"),
            title: "Inmarsat-C packets".into(),
            columns: cols(&["descriptor", "name", "ok", "bad"]),
            rows: counts
                .iter()
                .map(|(d, (o, b))| {
                    vec![
                        format!("{d:02X}"),
                        descriptor_name(*d).into(),
                        o.to_string(),
                        b.to_string(),
                    ]
                })
                .collect(),
        });
    }
}

pub fn descriptor_name(d: u8) -> &'static str {
    match d {
        0x27 => "Logical channel clear",
        0x2A => "Inbound message ack",
        0x08 => "Acknowledgement request",
        0x6C => "Signalling channel",
        0x7D => "Bulletin board",
        0x81 => "Announcement",
        0x83 => "Logical channel assignment",
        0x91 => "Distress alert ack",
        0x92 => "Login ack",
        0x9A => "Enhanced data report ack",
        0xA0 => "Distress test request",
        0xA3 => "Individual poll",
        0xA8 => "Confirmation",
        0xAA => "Message",
        0xAB => "LES list",
        0xAC => "Request status",
        0xAD => "Test result",
        0xB1 => "EGC double header 1",
        0xB2 => "EGC double header 2",
        0xBD => "Multiframe packet",
        0xBE => "Multiframe continuation",
        _ => "Other",
    }
}

fn decode_of(id: ModeId, m: &Message, chan: u32) -> Decode {
    let mut head = String::from("Inmarsat-C ");
    if !m.info.area.is_empty() {
        head += &m.info.area;
        head.push(' ');
    }
    head += if m.info.subject.is_empty() {
        service_name(m.service)
    } else {
        &m.info.subject
    };
    if !m.info.ident.is_empty() {
        head += &format!(" {}", m.info.ident);
    }
    let first = m
        .text
        .lines()
        .map(str::trim)
        .filter(|l| !l.is_empty())
        .collect::<Vec<_>>()
        .join(" ");
    let mut d = Decode::new(id, format!("{head}: {}", cut(&first, 120)))
        .field("type", "EGC")
        .field("id", m.id)
        .field("service", service_name(m.service))
        .field("priority", priority_name(m.priority))
        .field("packets", m.packets)
        .field("channel", chan)
        .field("text", &m.text);
    for (k, v) in [
        ("area", &m.info.area),
        ("subject", &m.info.subject),
        ("number", &m.info.ident),
    ] {
        if !v.is_empty() {
            d = d.field(k, v);
        }
    }
    let st = les_name(m.sat, m.les_id);
    if !st.is_empty() {
        d = d.field("station", st);
    }
    d
}

/// The Inmarsat-C receiver: one channel at the tuned frequency.
pub struct InmcRx {
    core: InmcCore,
    written: u64,
    next_report: u64,
    level_db: f32,
    buf: Vec<C>,
}

impl Default for InmcRx {
    fn default() -> Self {
        Self::new()
    }
}

impl InmcRx {
    pub fn new() -> InmcRx {
        let mut core = InmcCore::new(ID, "inmc", RATE);
        core.add_channel(0.0);
        InmcRx {
            core,
            written: 0,
            next_report: RATE as u64,
            level_db: -100.0,
            buf: Vec::new(),
        }
    }
    pub fn core(&self) -> &InmcCore {
        &self.core
    }
}

impl Receiver for InmcRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[C], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            let m = ((self.next_report - self.written) as usize).min(iq.len() - i);
            self.buf.clear();
            self.buf.extend(iq[i..i + m].iter().map(|&x| clean(x)));
            if m > 0 {
                let p = self.buf.iter().map(|x| x.norm_sqr() as f64).sum::<f64>() / m as f64;
                self.level_db = 0.9 * self.level_db + 0.1 * (10.0 * p.max(1e-12).log10()) as f32;
            }
            let buf = std::mem::take(&mut self.buf);
            self.core.process(&buf, out);
            self.buf = buf;
            self.written += m as u64;
            i += m;
            if self.written >= self.next_report {
                self.next_report += RATE as u64;
                self.core.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.core.locked(),
            level_db: self.level_db,
            snr_db: self.core.best_ebn0(),
            text: self.core.status_text(),
            decodes: self.core.decodes,
        }
    }

    fn reset(&mut self) {
        self.core.reset_channels();
    }

    fn params(&self) -> Vec<Param> {
        Vec::new()
    }

    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(rusty_air_sdr_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }
}
