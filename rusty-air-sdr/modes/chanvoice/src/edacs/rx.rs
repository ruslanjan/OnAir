// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The EDACS control channel receiver: FM front end at 76.8 kHz (8 samples per bit), frame sync on the 48 sync bits (either
//! polarity), then the two messages are voted and their BCH bits checked. Calls are followed from the assignments.

use super::ID;
use super::proto::*;
use crate::fsk::{FmFront, Ring, Tracker};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::HashMap;

const RATE: f64 = 76_800.0;
const SPS: f64 = 8.0;
const MAX_DISAGREE: u32 = 4;
const CALL_HOLD_S: f64 = 4.0;
/// A call's grant decode is given again after this long while its assignments go on (the trunking follower holds the call).
const GRANT_REPEAT_S: f64 = 3.0;

#[derive(Clone)]
struct Call {
    lcn: i32,
    gid: i32,
    lid: i32,
    group: bool,
    emergency: bool,
    digital: bool,
    start_s: f64,
    last_s: f64,
    grant_s: f64,
}

pub struct EdacsRx {
    front: FmFront,
    ring: Ring,
    tr: Tracker,
    layout: Layout,
    n: u64,
    bad: u32,
    good_frames: u64,
    last_good_s: f64,
    calls: Vec<Call>,
    site: Option<(i32, i32)>,
    adjacent: Vec<i32>,
    recent: HashMap<(u32, u32), f64>,
    talkgroups: HashMap<i32, (u32, i32, i32)>,
    level_db: f32,
    decodes: u64,
    last_table_s: f64,
    out: Vec<Decode>,
}

impl Default for EdacsRx {
    fn default() -> Self {
        Self::new()
    }
}

fn sync_pattern() -> Vec<f32> {
    (0..SYNC_BITS)
        .map(|i| {
            if (SYNC >> (SYNC_BITS - 1 - i)) & 1 == 1 {
                1.0
            } else {
                -1.0
            }
        })
        .collect()
}

impl EdacsRx {
    pub fn new() -> EdacsRx {
        let mut tr = Tracker::new(vec![sync_pattern()], SPS, 0.85, FRAME_BITS as f64, 240.0);
        tr.max_bad = 0;
        tr.max_miss = 3;
        EdacsRx {
            front: FmFront::new(RATE, 6500.0, 6000.0, 4000.0),
            ring: Ring::new(14),
            tr,
            layout: Layout::default(),
            n: 0,
            bad: 0,
            good_frames: 0,
            last_good_s: -10.0,
            calls: Vec::new(),
            site: None,
            adjacent: Vec::new(),
            recent: HashMap::new(),
            talkgroups: HashMap::new(),
            level_db: -200.0,
            decodes: 0,
            last_table_s: -1.0,
            out: Vec::new(),
        }
    }
    fn now(&self) -> f64 {
        self.n as f64 / RATE
    }
    fn emit(&mut self, d: Decode) {
        self.decodes += 1;
        self.out.push(d);
    }

    fn end_call(&mut self, i: usize, why: &str) {
        let c = self.calls.remove(i);
        let dur = (c.last_s - c.start_s).max(0.0);
        let d = Decode::new(
            ID,
            format!(
                "EDACS {} call {} {}{} on LCN {}{}{}, {:.1} s",
                if c.group { "group" } else { "individual" },
                if c.group { "group" } else { "to unit" },
                c.gid,
                if c.lid >= 0 {
                    format!(" from unit {}", c.lid)
                } else {
                    String::new()
                },
                c.lcn,
                if c.emergency { ", emergency" } else { "" },
                if c.digital {
                    ", digital (ProVoice)"
                } else {
                    ""
                },
                dur
            ),
        )
        .field("type", "call")
        .field("group", c.group)
        .field("gid", c.gid)
        .field("lid", c.lid)
        .field("lcn", c.lcn)
        .field("emergency", c.emergency)
        .field("digital", c.digital)
        .field("duration_s", format!("{dur:.2}"))
        .field("ended_by", why);
        self.emit(d);
    }

    /// The voice grant of a call, for the trunking follower (Scan > Trunking). The LCN needs the channel plan.
    fn grant_decode(&mut self, i: usize) {
        let now = self.now();
        self.calls[i].grant_s = now;
        let c = self.calls[i].clone();
        let d = Decode::new(
            ID,
            format!(
                "EDACS {} grant {} {}{} to LCN {}{}{}",
                if c.group { "group" } else { "individual" },
                if c.group { "group" } else { "to unit" },
                c.gid,
                if c.lid >= 0 {
                    format!(" from unit {}", c.lid)
                } else {
                    String::new()
                },
                c.lcn,
                if c.emergency { ", emergency" } else { "" },
                if c.digital {
                    ", digital (ProVoice)"
                } else {
                    ""
                },
            ),
        )
        .field("type", "grant")
        .field("group", c.group)
        .field("gid", c.gid)
        .field("lid", c.lid)
        .field("lcn", c.lcn)
        .field("emergency", c.emergency)
        .field("digital", c.digital);
        self.emit(d);
    }

    fn handle(&mut self, a: u32, b: u32) {
        let m = parse(a, b, &self.layout);
        let now = self.now();
        match m.typ {
            MsgType::GroupAssign | MsgType::IndividualAssign => {
                let group = m.typ == MsgType::GroupAssign;
                let lid = if m.lid >= 0 { m.lid } else { m.source };
                if let Some(i) = self.calls.iter().position(|c| c.lcn == m.lcn) {
                    let c = &mut self.calls[i];
                    if c.gid == m.gid && c.group == group {
                        c.last_s = now;
                        c.emergency |= m.emergency;
                        c.digital = m.digital;
                        if now - c.grant_s >= GRANT_REPEAT_S {
                            self.grant_decode(i);
                        }
                        return;
                    }
                    self.end_call(i, "replaced");
                }
                if group {
                    let t = self.talkgroups.entry(m.gid).or_insert((0, -1, -1));
                    t.0 += 1;
                    t.1 = lid;
                    t.2 = m.lcn;
                }
                self.calls.push(Call {
                    lcn: m.lcn,
                    gid: m.gid,
                    lid,
                    group,
                    emergency: m.emergency,
                    digital: m.digital,
                    start_s: now,
                    last_s: now,
                    grant_s: now,
                });
                self.grant_decode(self.calls.len() - 1);
            }
            MsgType::CallEnd => {
                if let Some(i) = self.calls.iter().position(|c| c.lcn == m.lcn) {
                    self.calls[i].last_s = now;
                    self.end_call(i, "call end message");
                }
            }
            MsgType::SiteId => {
                let k = (m.site, m.area);
                if self.site != Some(k) {
                    self.site = Some(k);
                    let d = Decode::new(ID, format!("EDACS {}", describe(&m)))
                        .field("type", "site")
                        .field("site", m.site)
                        .field("area", m.area)
                        .field("control_lcn", m.lcn)
                        .field("priority", m.priority)
                        .field("failsoft", m.failsoft);
                    self.emit(d);
                }
            }
            MsgType::AdjacentSite => {
                if !self.adjacent.contains(&m.site) && self.adjacent.len() < 64 {
                    self.adjacent.push(m.site);
                    let d = Decode::new(ID, format!("EDACS {}", describe(&m)))
                        .field("type", "adjacent_site")
                        .field("site", m.site)
                        .field("lcn", m.lcn);
                    self.emit(d);
                }
            }
            MsgType::Unknown => {}
            _ => {
                // other commands: once per word pair within 2 s (they repeat)
                self.recent.retain(|_, t| now - *t < 2.0);
                if self.recent.insert((a, b), now).is_none() {
                    let d = Decode::new(ID, format!("EDACS {}", describe(&m)))
                        .field("type", type_name(m.typ))
                        .field("word1", format!("{a:07X}"))
                        .field("word2", format!("{b:07X}"));
                    self.emit(d);
                }
            }
        }
    }

    fn frame(&mut self, fs: f64, cal: crate::fsk::Cal) -> bool {
        let sign = self.tr.sign();
        let mut bits = [0u8; 240];
        for (i, b) in bits.iter_mut().enumerate() {
            *b = u8::from(cal.level(self.ring.interp(fs + (i + 1) as f64 * SPS)) * sign > 0.0);
        }
        let (va, ea) = vote(&bits[..120]);
        let (vb, eb) = vote(&bits[120..]);
        if !(bch_ok(va) && ea <= MAX_DISAGREE) {
            return false;
        }
        let a = ((va >> 12) & 0xFFF_FFFF) as u32;
        let b = if bch_ok(vb) && eb <= MAX_DISAGREE {
            ((vb >> 12) & 0xFFF_FFFF) as u32
        } else {
            0
        };
        self.good_frames += 1;
        self.last_good_s = self.now();
        self.handle(a, b);
        true
    }

    fn table(&self) -> TableOut {
        let mut rows: Vec<(i32, Vec<String>)> = self
            .talkgroups
            .iter()
            .map(|(g, t)| {
                let active = self.calls.iter().any(|c| c.group && c.gid == *g);
                (
                    *g,
                    vec![
                        g.to_string(),
                        t.0.to_string(),
                        t.1.to_string(),
                        t.2.to_string(),
                        if active {
                            "active".into()
                        } else {
                            String::new()
                        },
                    ],
                )
            })
            .collect();
        rows.sort_by_key(|r| r.0);
        TableOut {
            key: "talkgroups".into(),
            title: "EDACS talkgroups".into(),
            columns: ["Group", "Calls", "Last unit", "Last LCN", "State"]
                .map(String::from)
                .to_vec(),
            rows: rows.into_iter().map(|r| r.1).collect(),
        }
    }
}

impl Receiver for EdacsRx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let y = self.front.push(x);
            self.ring.push(y);
            self.n += 1;
            if let Some(f) = self.tr.step(&self.ring) {
                let ok = self.frame(f.fs, f.cal);
                if f.first && !ok {
                    self.tr.unlock();
                } else {
                    self.bad = if ok { 0 } else { self.bad + 1 };
                    if self.bad >= 4 {
                        self.tr.unlock();
                        self.bad = 0;
                    }
                }
            }
            if self.n.is_multiple_of(7680) {
                if let Some(l) = self.front.take_level_db() {
                    self.level_db = l;
                }
                let now = self.now();
                while let Some(i) = self.calls.iter().position(|c| now - c.last_s > CALL_HOLD_S) {
                    self.end_call(i, "no more assignments");
                }
            }
        }
        out.decodes.append(&mut self.out);
        if self.now() - self.last_table_s >= 1.0 && !self.talkgroups.is_empty() {
            self.last_table_s = self.now();
            out.tables.push(self.table());
        }
    }
    fn status(&self) -> RxStatus {
        let locked = self.now() - self.last_good_s < 2.0;
        let mut text = if locked {
            "control channel".to_string()
        } else {
            "searching".to_string()
        };
        if let Some((s, a)) = self.site {
            text += &format!(", site {s}");
            if a >= 0 {
                text += &format!(", area {a}");
            }
        }
        text += &format!(", {} calls active", self.calls.len());
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        let (l, e) = (self.layout.extended, self.layout.esk);
        *self = EdacsRx::new();
        self.layout = Layout {
            extended: l,
            esk: e,
        };
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice(
                "layout",
                "Message layout",
                if self.layout.extended {
                    "extended"
                } else {
                    "standard"
                },
                &["standard", "extended"],
            ),
            Param::choice(
                "esk",
                "ESK",
                if self.layout.esk != 0 { "A0" } else { "off" },
                &["off", "A0"],
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match (key, value) {
            ("layout", "standard" | "extended") => self.layout.extended = value == "extended",
            ("esk", "off" | "A0") => self.layout.esk = if value == "A0" { 0xA0 } else { 0 },
            ("layout" | "esk", _) => {
                return Err(Error::Format(format!(
                    "\"{value}\": not one of the choices"
                )));
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }
}
