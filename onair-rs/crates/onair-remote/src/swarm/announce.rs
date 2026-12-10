// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The discovery packet ("OASWARM1" then key=value lines) and the table of
//! the nodes seen. Pure logic: no sockets and no clock.

use super::{is_hex_lower, parse_double, printable};
use std::collections::{BTreeMap, HashSet};

/// What a node tells the local network about itself.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Announce {
    /// 16 lowercase hexadecimal characters, random per install.
    pub id: String,
    /// At most 32 printable characters.
    pub name: String,
    /// For example "RTL-SDR" or "none".
    pub radio: String,
    /// The current mode.
    pub mode: String,
    /// At most 80 characters.
    pub summary: String,
    /// The range the radio can tune; `lo_hz <= hi_hz`.
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// 0..100.
    pub load: i32,
    /// The pairing and control port; 0 = no pairing.
    pub ctl_port: u16,
}

/// The largest packet a node accepts.
pub const MAX_ANNOUNCE_BYTES: usize = 512;
const MAGIC: &[u8] = b"OASWARM1\n";

/// Control characters and '=' become spaces; at most `max_len` bytes.
fn clean(s: &str, max_len: usize) -> String {
    let mut o = String::new();
    for c in s.chars() {
        if o.len() + c.len_utf8() > max_len {
            break;
        }
        o.push(if (c as u32) < 0x20 || c == '\u{7f}' || c == '=' {
            ' '
        } else {
            c
        });
    }
    o
}

/// The packet text.
pub fn encode_announce(a: &Announce) -> String {
    format!(
        "OASWARM1\nid={}\nname={}\nradio={}\nmode={}\nsummary={}\nlo={:.0}\nhi={:.0}\nload={}\nport={}\n",
        a.id,
        clean(&a.name, 32),
        clean(&a.radio, 32),
        clean(&a.mode, 32),
        clean(&a.summary, 80),
        a.lo_hz,
        a.hi_hz,
        a.load,
        a.ctl_port
    )
}

/// Strict parse of a received packet. Every problem is an error: an unknown
/// or repeated key, a missing field, a control character, a value out of
/// range.
pub fn parse_announce(p: &[u8]) -> Result<Announce, &'static str> {
    if p.len() < 10 || p.len() > MAX_ANNOUNCE_BYTES {
        return Err("size");
    }
    if p.contains(&0) {
        return Err("NUL byte");
    }
    if !p.starts_with(MAGIC) {
        return Err("magic");
    }
    if p.last() != Some(&b'\n') {
        return Err("no final newline");
    }
    let mut a = Announce::default();
    let mut seen: HashSet<&[u8]> = HashSet::new();
    let body = &p[MAGIC.len()..p.len() - 1];
    if body.is_empty() {
        return Err("missing field");
    }
    for line in body.split(|c| *c == b'\n') {
        let eq = line
            .iter()
            .position(|c| *c == b'=')
            .filter(|e| *e > 0)
            .ok_or("bad line")?;
        let (k, raw) = (&line[..eq], &line[eq + 1..]);
        if !seen.insert(k) {
            return Err("duplicate key");
        }
        let v = String::from_utf8_lossy(raw);
        // The length limits count the bytes of the packet, as in the C++ node.
        let text = |max: usize, allow_empty: bool| {
            raw.len() <= max && printable(&v, usize::MAX, allow_empty)
        };
        let num = |lo: f64, hi: f64| parse_double(&v).filter(|d| *d >= lo && *d <= hi);
        match k {
            b"id" => {
                if !is_hex_lower(&v, 16) {
                    return Err("id");
                }
                a.id = v.into_owned();
            }
            b"name" => {
                if !text(32, false) {
                    return Err("name");
                }
                a.name = v.into_owned();
            }
            b"radio" => {
                if !text(32, true) {
                    return Err("radio");
                }
                a.radio = v.into_owned();
            }
            b"mode" => {
                if !text(32, true) {
                    return Err("mode");
                }
                a.mode = v.into_owned();
            }
            b"summary" => {
                if !text(80, true) {
                    return Err("summary");
                }
                a.summary = v.into_owned();
            }
            b"lo" => a.lo_hz = num(0.0, 1e12).ok_or("lo")?,
            b"hi" => a.hi_hz = num(0.0, 1e12).ok_or("hi")?,
            b"load" => a.load = num(0.0, 100.0).ok_or("load")? as i32,
            b"port" => a.ctl_port = num(0.0, 65535.0).ok_or("port")? as u16,
            _ => return Err("unknown key"),
        }
    }
    if a.id.is_empty()
        || a.name.is_empty()
        || !seen.contains(&b"lo"[..])
        || !seen.contains(&b"hi"[..])
    {
        return Err("missing field");
    }
    if a.hi_hz < a.lo_hz {
        return Err("range");
    }
    Ok(a)
}

/// What the user sees before the announcing is switched on.
pub fn announce_preview(a: &Announce) -> String {
    format!(
        "Name: {}\nRadio: {}\nTunable range: {:.3} - {:.3} MHz\nMode: {}\nLoad: {}%\nSummary: {}\nControl port: {}\n\
         Sent as a small text packet to this local network only (never the internet). No IQ, no audio, no positions.",
        clean(&a.name, 32),
        clean(&a.radio, 32),
        a.lo_hz / 1e6,
        a.hi_hz / 1e6,
        clean(&a.mode, 32),
        a.load,
        clean(&a.summary, 80),
        if a.ctl_port != 0 {
            "open for pairing"
        } else {
            "closed"
        }
    )
}

/// 10/8, 172.16/12, 192.168/16, 169.254/16, 127/8 (host order).
pub fn is_private_ipv4(ip: u32) -> bool {
    let (a, b) = (ip >> 24, (ip >> 16) & 255);
    a == 10
        || a == 127
        || (a == 172 && (16..=31).contains(&b))
        || (a == 192 && b == 168)
        || (a == 169 && b == 254)
}

/// True when `src` is on the subnet of `local`. The mask must be a contiguous
/// prefix of at least /8.
pub fn on_local_subnet(src: u32, local: u32, mask: u32) -> bool {
    let inv = !mask;
    if inv & inv.wrapping_add(1) != 0 || mask < 0xFF00_0000 {
        return false;
    }
    if src == 0 || src == 0xFFFF_FFFF || (src >> 28) == 0xE {
        return false;
    }
    (src & mask) == (local & mask)
}

/// A node of the swarm view.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Node {
    pub info: Announce,
    pub ip: u32,
    pub last_seen_ms: i64,
}

/// What [`NodeTable::update`] did with an announce.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TableResult {
    Accepted,
    BadSource,
    WrongSubnet,
    RateLimited,
    Spoofed,
    TableFull,
    SelfId,
}

/// The nodes seen. One packet a second per source, at most four node ids per
/// source address, and a live node id cannot move to another address.
#[derive(Debug, Clone)]
pub struct NodeTable {
    own: String,
    expire_ms: i64,
    max: usize,
    nodes: BTreeMap<String, Node>,
    last_from_ip: BTreeMap<u32, i64>,
}

impl NodeTable {
    pub fn new(own_id: &str) -> NodeTable {
        NodeTable::with_limits(own_id, 30_000, 64)
    }

    pub fn with_limits(own_id: &str, expire_ms: i64, max_nodes: usize) -> NodeTable {
        NodeTable {
            own: own_id.to_string(),
            expire_ms,
            max: max_nodes,
            nodes: BTreeMap::new(),
            last_from_ip: BTreeMap::new(),
        }
    }

    pub fn update(
        &mut self,
        a: &Announce,
        src: u32,
        local: u32,
        mask: u32,
        now: i64,
    ) -> TableResult {
        if !self.own.is_empty() && a.id == self.own {
            return TableResult::SelfId;
        }
        if !is_private_ipv4(src) {
            return TableResult::BadSource;
        }
        if !on_local_subnet(src, local, mask) {
            return TableResult::WrongSubnet;
        }
        if let Some(last) = self.last_from_ip.get(&src)
            && now - last < 1000
            && now >= *last
        {
            return TableResult::RateLimited;
        }
        if self.last_from_ip.len() > 512 {
            self.expire(now);
        }
        if self.last_from_ip.len() <= 512 {
            self.last_from_ip.insert(src, now);
        }
        match self.nodes.get(&a.id) {
            Some(n) => {
                if n.ip != src && now - n.last_seen_ms < self.expire_ms {
                    return TableResult::Spoofed;
                }
            }
            None => {
                if self.nodes.len() >= self.max
                    || self.nodes.values().filter(|n| n.ip == src).count() >= 4
                {
                    return TableResult::TableFull;
                }
            }
        }
        self.nodes.insert(
            a.id.clone(),
            Node {
                info: a.clone(),
                ip: src,
                last_seen_ms: now,
            },
        );
        TableResult::Accepted
    }

    pub fn expire(&mut self, now: i64) {
        let keep = self.expire_ms;
        self.nodes.retain(|_, n| now - n.last_seen_ms <= keep);
        self.last_from_ip.retain(|_, t| now - *t <= 5000);
    }

    /// Sorted by name, then id.
    pub fn list(&self) -> Vec<Node> {
        let mut v: Vec<Node> = self.nodes.values().cloned().collect();
        v.sort_by(|a, b| (&a.info.name, &a.info.id).cmp(&(&b.info.name, &b.info.id)));
        v
    }

    pub fn len(&self) -> usize {
        self.nodes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }
}
