// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SCADA radio telemetry, the protocol side (port of `core/src/x40/scada_proto.cpp`). Receive only: Modbus RTU and DNP3
//! frames are read out of byte bursts, requests are paired with responses, the masters and outstations seen are kept with
//! the points they reported. Frames it does not know (proprietary framings, DNP3 Secure Authentication) are kept as raw
//! bytes and named as such; nothing is guessed. Written from the public descriptions of the protocols (Modbus Application
//! Protocol V1.1b3, Modbus over Serial Line V1.02; IEEE 1815 / DNP3).

use std::collections::{BTreeMap, VecDeque};

#[derive(Clone, Debug, Default)]
pub struct Message {
    pub id: u64,
    /// Stream time of the frame's last byte.
    pub time_sec: f64,
    /// The physical layer and framing it came on, e.g. "Bell 202 AFSK 1200 Bd, 8E1".
    pub link: String,
    pub proto: Option<Proto>,
    pub from: String,
    pub to: String,
    pub func: String,
    pub summary: String,
    /// 1 OK, 0 failed, -1 not applicable (unknown framing).
    pub crc: i32,
    /// 1 request, 2 response, 3 unsolicited, 0 other.
    pub dir: i32,
    /// The id of the message it answers or that answers it (0 none).
    pub pair: u64,
    pub rtt_ms: f64,
    pub encrypted: bool,
    pub raw: Vec<u8>,
}

#[derive(Clone, Debug, Default)]
pub struct Point {
    pub value: String,
    pub time_sec: f64,
}

#[derive(Clone, Debug)]
pub struct Device {
    pub proto: Proto,
    /// Modbus: slave address (the master is -1); DNP3: link address.
    pub addr: i32,
    pub role: String,
    pub first_sec: f64,
    pub last_sec: f64,
    pub last_poll_sec: f64,
    pub polls: u32,
    pub replies: u32,
    pub exceptions: u32,
    pub crc_bad: u32,
    pub unanswered: u32,
    pub unsolicited: u32,
    pub rtt_sum_ms: f64,
    pub rtt_n: u32,
    pub last_iin: String,
    pub peers: Vec<i32>,
    pub points: BTreeMap<(i32, i32), Point>,
}

impl Device {
    fn set_point(&mut self, table: i32, idx: i32, v: String, t: f64) {
        if self.points.len() < MAX_POINTS || self.points.contains_key(&(table, idx)) {
            self.points.insert(
                (table, idx),
                Point {
                    value: v,
                    time_sec: t,
                },
            );
        }
    }
    pub fn point(&self, table: i32, idx: i32) -> String {
        self.points
            .get(&(table, idx))
            .map(|p| p.value.clone())
            .unwrap_or_else(|| "-".into())
    }
}

/// What the receiver gives the tracker: one frame (or one burst not recognised).
#[derive(Clone, Debug, Default)]
pub struct Frame {
    pub time_sec: f64,
    pub link: String,
    pub proto: Option<Proto>,
    pub crc_ok: bool,
    pub bad_block: i32,
    pub bytes: Vec<u8>,
    /// For an unknown burst: how it was read.
    pub note: String,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Counts {
    pub modbus: u64,
    pub dnp3: u64,
    pub unknown: u64,
    pub crc_bad: u64,
    pub paired: u64,
    pub encrypted: u64,
}

pub const MAX_MESSAGES: usize = 5000;
pub const MAX_POINTS: usize = 4096;
const MAX_DEVICES: usize = 512;
const MAX_PENDING: usize = 4096;

#[derive(Clone, Default)]
struct PendingMb {
    id: u64,
    fc: i32,
    t: f64,
    start: i32,
    qty: i32,
    bytes: Vec<u8>,
}

#[derive(Clone, Copy, Default)]
struct PendingDnp {
    id: u64,
    t: f64,
}

type Pair = (i32, i32);

#[derive(Default)]
pub struct Tracker {
    msgs: VecDeque<Message>,
    dev: BTreeMap<(Proto, i32), Device>,
    mb_pending: BTreeMap<i32, PendingMb>,
    dnp_app: BTreeMap<(Pair, i32), PendingDnp>,
    dnp_link: BTreeMap<Pair, PendingDnp>,
    dnp_transport: BTreeMap<Pair, Vec<u8>>,
    dnp_tseq: BTreeMap<Pair, i32>,
    next_id: u64,
    pub counts: Counts,
}

impl Tracker {
    pub fn new() -> Self {
        Tracker {
            next_id: 1,
            ..Default::default()
        }
    }
    pub fn clear(&mut self) {
        let n = self.next_id;
        *self = Tracker::new();
        self.next_id = n;
    }
    /// Oldest first.
    pub fn messages(&self) -> &VecDeque<Message> {
        &self.msgs
    }
    pub fn devices(&self) -> Vec<Device> {
        self.dev.values().cloned().collect()
    }
    pub fn device_count(&self) -> usize {
        self.dev.len()
    }
    pub fn find(&self, id: u64) -> Option<&Message> {
        let f = self.msgs.front()?.id;
        if id < f {
            return None;
        }
        self.msgs.get((id - f) as usize).filter(|m| m.id == id)
    }
    /// The same frame came through a stricter framing: name that link.
    pub fn relabel(&mut self, id: u64, link: &str) {
        if let Some(m) = self.msgs.iter_mut().rev().find(|m| m.id == id) {
            m.link = link.to_owned();
        }
    }
    fn push(&mut self, mut m: Message) -> u64 {
        m.id = self.next_id;
        self.next_id += 1;
        let id = m.id;
        self.msgs.push_back(m);
        while self.msgs.len() > MAX_MESSAGES {
            self.msgs.pop_front();
        }
        id
    }
    fn device(&mut self, proto: Proto, addr: i32, role: &str, t: f64) -> &mut Device {
        if !self.dev.contains_key(&(proto, addr)) && self.dev.len() >= MAX_DEVICES {
            // full: forget the device heard least recently
            if let Some(k) = self
                .dev
                .iter()
                .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                .map(|(k, _)| *k)
            {
                self.dev.remove(&k);
            }
        }
        let d = self.dev.entry((proto, addr)).or_insert_with(|| Device {
            proto,
            addr,
            role: String::new(),
            first_sec: t,
            last_sec: t,
            last_poll_sec: -1.0,
            polls: 0,
            replies: 0,
            exceptions: 0,
            crc_bad: 0,
            unanswered: 0,
            unsolicited: 0,
            rtt_sum_ms: 0.0,
            rtt_n: 0,
            last_iin: String::new(),
            peers: Vec::new(),
            points: BTreeMap::new(),
        });
        if d.role.is_empty() {
            d.role = role.into();
            d.first_sec = t;
        } else if d.role != role && role != "?" && d.role != "?" {
            if !d.role.contains(role) {
                d.role += &format!(" and {role}");
            }
        } else if d.role == "?" {
            d.role = role.into();
        }
        d.last_sec = t;
        d
    }

    /// Returns the message id (0 when nothing was added, e.g. a DNP3 segment that only starts a fragment).
    pub fn add(&mut self, f: &Frame) -> u64 {
        let mut m = Message {
            time_sec: f.time_sec,
            link: f.link.clone(),
            proto: f.proto,
            raw: f.bytes.clone(),
            rtt_ms: -1.0,
            ..Default::default()
        };
        let Some(proto) = f.proto.filter(|p| *p != Proto::Unknown) else {
            self.counts.unknown += 1;
            m.proto = Some(Proto::Unknown);
            m.from = "?".into();
            m.to = "?".into();
            m.crc = -1;
            m.func = "not recognised".into();
            m.summary = format!(
                "{}{}{} bytes: unknown, proprietary or encrypted framing (for example MDS or MOSCAD); shown raw, not decoded",
                f.note,
                if f.note.is_empty() { "" } else { ", " },
                f.bytes.len()
            );
            return self.push(m);
        };
        m.crc = f.crc_ok as i32;
        if !f.crc_ok {
            self.counts.crc_bad += 1;
        }
        if f.bytes.len() < if proto == Proto::Dnp3 { 10 } else { 4 } {
            return 0;
        }
        if proto == Proto::Modbus {
            self.counts.modbus += 1;
            self.add_modbus(f, &mut m);
        } else {
            self.counts.dnp3 += 1;
            self.add_dnp(f, &mut m);
        }
        if m.func.is_empty() {
            return 0;
        }
        let pair_with = m.pair;
        let id = self.push(m);
        if pair_with != 0 {
            // a response keeps its request; its confirm points to it
            if let Some(q) = self.msgs.iter_mut().rev().find(|q| q.id == pair_with)
                && q.pair == 0
            {
                q.pair = id;
            }
            self.counts.paired += 1;
        }
        id
    }
}

mod dnp;
mod dnp_app;
mod frames;
mod modbus;
mod names;
mod objects;
pub use frames::*;
pub use names::*;
use objects::*;
