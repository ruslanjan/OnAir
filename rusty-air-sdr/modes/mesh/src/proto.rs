// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The packet layers of the five protocols on top of rust/rusty_air_sdr_mesh (parsing and texts) and rusty_air_sdr_ax25 (the APRS information
//! field), with the key-dependent parts that the C++ kept: the channel tables, Meshtastic AES-CTR with the default and user keys,
//! MeshCore AES-ECB / HMAC group channels and Ed25519 advert signatures. Also the packet builders of the test signal.
//! Port of core/src/mesh/mesh_proto*.cpp (Meshtastic / MeshCore direct messages with the user's own private key are not ported).

use crate::crypto;
use crate::presets::MESHTASTIC_DEFAULT_CHANNELS;
use rusty_air_sdr_mesh::abi::{Message, Node};
use rusty_air_sdr_mesh::{aprs, lorawan, meshcore, meshtastic, tables};

/// MeshCore Public channel secret (examples/companion_radio/MyMesh.cpp: "izOH6cXN6mrJ5e26oRXNcg==").
pub const MESHCORE_PUBLIC: [u8; 16] = [
    0x8b, 0x33, 0x87, 0xe9, 0xc5, 0xcd, 0xea, 0x6a, 0xc9, 0xe5, 0xed, 0xba, 0xa1, 0x15, 0xcd, 0x72,
];

fn st<const N: usize>(s: &rusty_air_sdr_mesh::abi::Str<N>) -> String {
    String::from_utf8_lossy(s.as_bytes()).into_owned()
}

/// What a packet says about a node.
#[derive(Clone, Debug, PartialEq)]
pub struct NodeUpdate {
    pub id: String,
    pub long_name: String,
    pub short_name: String,
    pub hw: String,
    pub role: String,
    pub public_key: String,
    /// Latitude, longitude, altitude (m).
    pub pos: Option<(f64, f64, f64)>,
    /// -1 = not in this packet.
    pub battery_pct: f64,
    pub voltage: f64,
    pub channel_util_pct: f64,
    pub air_util_tx_pct: f64,
    pub uptime_s: i64,
    pub env: Option<(f64, f64, f64)>,
    pub signature_ok: Option<bool>,
}

impl NodeUpdate {
    fn from_abi(id: String, n: &Node) -> Self {
        NodeUpdate {
            id,
            long_name: st(&n.long_name),
            short_name: st(&n.short_name),
            hw: st(&n.hw_model),
            role: st(&n.role),
            public_key: st(&n.public_key),
            pos: (n.has_position != 0).then_some((n.lat, n.lon, n.alt_m)),
            battery_pct: n.battery_pct,
            voltage: n.voltage,
            channel_util_pct: n.channel_util_pct,
            air_util_tx_pct: n.air_util_tx_pct,
            uptime_s: n.uptime_s,
            env: (n.has_env != 0).then_some((n.temp_c, n.humidity, n.pressure_hpa)),
            signature_ok: (n.signature_checked != 0).then_some(n.signature_ok != 0),
        }
    }
}

/// A text message.
#[derive(Clone, Debug, PartialEq)]
pub struct TextMsg {
    pub channel: String,
    pub from: String,
    pub to: String,
    pub text: String,
    pub hops: i32,
    pub packet_id: u32,
    pub sender_time: u32,
}

impl TextMsg {
    fn from_abi(channel: &str, m: &Message) -> Self {
        TextMsg {
            channel: channel.to_owned(),
            from: st(&m.from),
            to: st(&m.to),
            text: st(&m.text),
            hops: m.hops,
            packet_id: m.packet_id,
            sender_time: m.sender_time,
        }
    }
}

/// One decoded packet.
#[derive(Clone, Debug, Default)]
pub struct Packet {
    /// The packet parsed as this protocol (even when it could not be decrypted).
    pub ok: bool,
    pub kind: String,
    pub from: String,
    pub to: String,
    pub channel: String,
    pub packet_id: u32,
    /// Hops taken (-1 unknown).
    pub hops: i32,
    pub decrypted: bool,
    pub note: String,
    pub detail: String,
    pub fields: Vec<(String, String)>,
    pub nodes: Vec<NodeUpdate>,
    pub messages: Vec<TextMsg>,
    pub position: Option<(f64, f64)>,
}

impl Packet {
    fn field(&mut self, k: &str, v: impl ToString) {
        let v = v.to_string();
        if !v.is_empty() {
            self.fields.push((k.to_owned(), v));
        }
    }
}

struct MtChannel {
    name: String,
    key: Vec<u8>,
    hash: u8,
    user: bool,
}

struct McChannel {
    name: String,
    secret: [u8; 32],
    hash: u8,
    user: bool,
}

/// The channel keys the receiver tries.
pub struct Keys {
    mt: Vec<MtChannel>,
    mc: Vec<McChannel>,
}

impl Default for Keys {
    fn default() -> Self {
        Self::new()
    }
}

fn mc_channel(name: &str, secret: &[u8]) -> Option<McChannel> {
    if secret.len() != 16 && secret.len() != 32 {
        return None;
    }
    let mut s = [0u8; 32];
    s[..secret.len()].copy_from_slice(secret);
    // BaseChatMesh::addChannel: hash over the key length
    Some(McChannel {
        name: name.to_owned(),
        secret: s,
        hash: crypto::sha256(secret)[0],
        user: false,
    })
}

/// The key of a MeshCore hashtag channel: the first 16 bytes of SHA-256 of its name (app convention).
pub fn hashtag_secret(name: &str) -> [u8; 16] {
    let h = crypto::sha256(name.as_bytes());
    let mut s = [0u8; 16];
    s.copy_from_slice(&h[..16]);
    s
}

// ---------------------------------------------------------------- LoRa APRS, MeshCom, LoRaWAN

fn base_call(c: &str) -> &str {
    c.split('-').next().unwrap_or(c)
}

fn clean(b: &[u8]) -> String {
    let mut s = rusty_air_sdr_mesh::abi::S2048::default();
    s.write(|w| aprs::clean_text(w, b));
    st(&s)
}

/// The APRS information field: type, summary, position.
fn aprs_info(dest: &str, info: &[u8], r: &mut Packet) -> bool {
    use rusty_air_sdr_ax25::aprs as ax;
    let mut buf = vec![0u8; 4096];
    let mut inf = ax::Info::default();
    let ok = {
        let mut a = rusty_air_sdr_ax25::arena::Arena::new(&mut buf);
        ax::parse(base_call(dest).as_bytes(), info, &mut inf, &mut a)
    };
    if !ok {
        return false;
    }
    let span = |s: rusty_air_sdr_ax25::arena::Span| {
        let (o, n) = (s.off as usize, s.len as usize);
        buf.get(o..o + n).map(clean).unwrap_or_default()
    };
    r.kind = ax::TYPE_NAMES
        .get(inf.kind as usize)
        .copied()
        .unwrap_or("APRS")
        .to_owned();
    r.detail = span(inf.summary);
    if inf.has_pos {
        r.position = Some((inf.lat, inf.lon));
    }
    let comment = span(inf.comment);
    if !comment.is_empty() {
        r.field("comment", comment);
    }
    if inf.kind == ax::T_MESSAGE && !inf.is_ack && !inf.is_rej {
        r.messages.push(TextMsg {
            channel: "APRS".into(),
            from: r.from.clone(),
            to: span(inf.name).trim().to_owned(),
            text: span(inf.text),
            hops: -1,
            packet_id: 0,
            sender_time: 0,
        });
    }
    true
}

pub fn decode_lora_aprs(p: &[u8]) -> Packet {
    let mut r = Packet {
        hops: -1,
        ..Packet::default()
    };
    let a = aprs::lora_aprs(p);
    if a.ok == 0 {
        r.note = st(&a.note);
        return r;
    }
    r.ok = true;
    r.decrypted = true;
    r.from = st(&a.src);
    r.to = st(&a.dest);
    let path = st(&a.path);
    r.field("path", &path);
    let info = a.info.as_bytes().to_vec();
    r.field("info", clean(&info));
    if !aprs_info(&r.to.clone(), &info, &mut r) {
        r.kind = "APRS?".into();
        r.detail = clean(&info[..info.len().min(80)]);
    }
    r
}

pub fn decode_meshcom(p: &[u8]) -> Packet {
    let mut r = Packet {
        hops: -1,
        ..Packet::default()
    };
    let m = aprs::meshcom(p);
    r.note = st(&m.note);
    if m.ok == 0 {
        return r;
    }
    r.ok = true;
    r.decrypted = true;
    r.kind = st(&m.type_name);
    r.packet_id = m.packet_id;
    r.field("id", format!("{:08x}", m.packet_id));
    if m.hop_limit >= 0 {
        r.field("hop limit", m.hop_limit);
    }
    if m.has_aprs == 0 {
        r.detail = st(&m.detail);
        return r;
    }
    r.from = st(&m.src);
    r.to = st(&m.dest_call);
    let path = st(&m.aprs_path);
    r.field("path", path);
    match m.kind {
        aprs::MC_TEXT => {
            r.detail = st(&m.detail);
            r.messages.push(TextMsg {
                channel: st(&m.channel),
                from: r.from.clone(),
                to: r.to.clone(),
                text: st(&m.text),
                hops: -1,
                packet_id: m.packet_id,
                sender_time: 0,
            });
        }
        aprs::MC_POSITION => {
            let info = m.aprs_info.as_bytes().to_vec();
            let to = r.to.clone();
            let mut q = Packet::default();
            let pos_ok = aprs_info(&to, &info, &mut q) && q.position.is_some();
            r.position = q.position;
            let mut d = match q.position {
                Some((la, lo)) if pos_ok => format!("{la:.5} {lo:.5}"),
                _ => "position not readable".into(),
            };
            if m.battery_pct >= 0 {
                d += &format!(", battery {} %", m.battery_pct);
                r.field("battery %", m.battery_pct);
            }
            d += &format!(" ({})", st(&m.tail));
            r.detail = d;
        }
        _ => r.detail = st(&m.detail),
    }
    r
}

pub fn decode_lorawan(p: &[u8]) -> Packet {
    let mut r = Packet {
        hops: -1,
        ..Packet::default()
    };
    let l = lorawan::decode(p);
    r.kind = st(&l.type_name);
    r.note = st(&l.note);
    r.from = st(&l.from);
    r.to = st(&l.to);
    r.detail = st(&l.detail);
    r.packet_id = l.packet_id;
    if l.ok == 0 {
        return r;
    }
    r.ok = true;
    if l.net_id_type >= 0 {
        r.field("DevAddr", format!("{:08X}", l.dev_addr));
        r.field("network", st(&l.network));
        r.field("FCnt", l.fcnt);
    }
    if l.fport >= 0 {
        r.field("FPort", l.fport);
        r.field("FRMPayload bytes", l.frm_len);
    }
    for i in 0..(l.mac_count as usize).min(16) {
        r.field("MAC", st(&l.mac_names[i]));
    }
    r.field("MAC detail", st(&l.mac_detail));
    if l.mtype == 0 {
        r.field("JoinEUI", format!("{:016X}", l.join_eui));
        r.field("DevEUI", format!("{:016X}", l.dev_eui));
        r.field("DevNonce", l.dev_nonce);
        r.field("vendor", st(&l.vendor));
    }
    r.field("MIC", format!("{:08X}", l.mic));
    r
}

mod build;
mod keys;
pub use build::*;

#[cfg(test)]
mod tests;
