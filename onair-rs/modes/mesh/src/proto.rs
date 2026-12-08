// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The packet layers of the five protocols on top of rust/onair_mesh (parsing and texts) and onair_ax25 (the APRS information
//! field), with the key-dependent parts that the C++ kept: the channel tables, Meshtastic AES-CTR with the default and user keys,
//! MeshCore AES-ECB / HMAC group channels and Ed25519 advert signatures. Also the packet builders of the test signal.
//! Port of core/src/mesh/mesh_proto*.cpp (Meshtastic / MeshCore direct messages with the user's own private key are not ported).

use crate::crypto;
use crate::presets::MESHTASTIC_DEFAULT_CHANNELS;
use onair_mesh::abi::{Message, Node};
use onair_mesh::{aprs, lorawan, meshcore, meshtastic, tables};

/// MeshCore Public channel secret (examples/companion_radio/MyMesh.cpp: "izOH6cXN6mrJ5e26oRXNcg==").
pub const MESHCORE_PUBLIC: [u8; 16] = [
    0x8b, 0x33, 0x87, 0xe9, 0xc5, 0xcd, 0xea, 0x6a, 0xc9, 0xe5, 0xed, 0xba, 0xa1, 0x15, 0xcd, 0x72,
];

fn st<const N: usize>(s: &onair_mesh::abi::Str<N>) -> String {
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

impl Keys {
    /// The published default keys: each Meshtastic preset name with the default key, the MeshCore Public channel.
    pub fn new() -> Self {
        let mt = MESHTASTIC_DEFAULT_CHANNELS
            .iter()
            .map(|n| MtChannel {
                name: (*n).to_owned(),
                key: tables::DEFAULT_PSK.to_vec(),
                hash: tables::channel_hash(n.as_bytes(), &tables::DEFAULT_PSK),
                user: false,
            })
            .collect();
        let mc = mc_channel("Public", &MESHCORE_PUBLIC).into_iter().collect();
        Keys { mt, mc }
    }

    pub fn clear_user(&mut self) {
        self.mt.retain(|c| !c.user);
        self.mc.retain(|c| !c.user);
    }

    /// A Meshtastic channel: key in base64 or hex, expanded as the firmware does (one byte N = default key + N - 1, 0 = none).
    pub fn add_meshtastic(&mut self, name: &str, psk: &str) -> bool {
        let Some(raw) = crypto::base64_decode(psk).or_else(|| crypto::hex_decode(psk)) else {
            return false;
        };
        let mut k = [0u8; 32];
        let Some(len) = tables::expand_psk(&raw, &mut k) else {
            return false;
        };
        let key = k[..len].to_vec();
        if self.mt.iter().any(|c| c.name == name && c.key == key) {
            return true;
        }
        if self.mt.len() >= 64 {
            return false;
        }
        let hash = tables::channel_hash(name.as_bytes(), &key);
        self.mt.push(MtChannel {
            name: name.to_owned(),
            key,
            hash,
            user: true,
        });
        true
    }

    /// A MeshCore channel: secret in hex (32 or 64 digits) or base64; a "#name" with no secret derives the key from the name.
    pub fn add_meshcore(&mut self, name: &str, secret: &str) -> bool {
        let raw = if secret.is_empty() && name.starts_with('#') {
            hashtag_secret(name).to_vec()
        } else {
            let t: String = secret.chars().filter(|c| *c != ' ' && *c != ':').collect();
            if t.len() == 32 || t.len() == 64 {
                match crypto::hex_decode(&t) {
                    Some(v) => v,
                    None => match crypto::base64_decode(&t) {
                        Some(v) => v,
                        None => return false,
                    },
                }
            } else {
                match crypto::base64_decode(&t) {
                    Some(v) => v,
                    None => return false,
                }
            }
        };
        let Some(mut c) = mc_channel(name, &raw) else {
            return false;
        };
        if let Some(e) = self
            .mc
            .iter_mut()
            .find(|e| e.hash == c.hash && e.secret == c.secret)
        {
            e.name = name.to_owned();
            return true;
        }
        if self.mc.len() >= 8192 {
            return false;
        }
        c.user = true;
        self.mc.push(c);
        true
    }

    pub fn meshcore_count(&self) -> usize {
        self.mc.len()
    }

    // ---------------------------------------------------------------- Meshtastic

    pub fn decode_meshtastic(&self, p: &[u8]) -> Packet {
        let mut r = Packet {
            hops: -1,
            ..Packet::default()
        };
        let Some(h) = meshtastic::parse_header(p) else {
            r.note = "too short for a Meshtastic header".into();
            return r;
        };
        let node_str = |v: u32| {
            if v == 0xFFFF_FFFF {
                "^all".to_owned()
            } else {
                format!("!{v:08x}")
            }
        };
        r.ok = true;
        r.from = node_str(h.from);
        r.to = node_str(h.to);
        r.packet_id = h.id;
        let hop_limit = (h.flags & 7) as i32;
        let hop_start = (h.flags >> 5) as i32;
        if hop_start > 0 && hop_start >= hop_limit {
            r.hops = hop_start - hop_limit;
        }
        r.channel = format!("0x{:02x}", h.channel);
        r.field("id", format!("{:08x}", h.id));
        r.field("hop limit", hop_limit);
        r.field("hop start", hop_start);
        if h.flags & 8 != 0 {
            r.field("want ack", "yes");
        }
        if h.flags & 0x10 != 0 {
            r.field("via MQTT", "yes");
        }
        if h.relay != 0 {
            r.field("relay", format!("{:02x}", h.relay));
        }
        let body = &p[16..];
        if body.is_empty() {
            r.kind = "EMPTY".into();
            r.note = "no payload".into();
            return r;
        }
        let mut hash_matched = false;
        let mut plain = vec![0u8; body.len()];
        for pass in 0..2 {
            for c in &self.mt {
                let matched = c.hash == h.channel;
                if (pass == 0) != matched {
                    continue;
                }
                hash_matched |= matched;
                plain.copy_from_slice(body);
                if !c.key.is_empty()
                    && !crypto::aes_ctr(&c.key, &crypto::meshtastic_nonce(h.id, h.from), &mut plain)
                {
                    continue;
                }
                let Some(data) = meshtastic::parse_data(&plain) else {
                    continue;
                };
                let ctx = meshtastic::Ctx {
                    from: h.from,
                    to: h.to,
                    hop_start,
                    hop_limit,
                    packet_id: h.id,
                };
                let d = meshtastic::decode_port(&data, &ctx);
                r.decrypted = true;
                let mut tn = onair_mesh::abi::S64::default();
                tn.write(|w| meshtastic::port_name(w, data.portnum));
                r.kind = st(&tn);
                if matched {
                    r.channel = c.name.clone();
                } else {
                    r.note = format!(
                        "decrypted with the key of channel {} (header hash differs)",
                        c.name
                    );
                }
                r.detail = st(&d.detail);
                if let Some(m) = d.message {
                    r.messages.push(TextMsg::from_abi(&r.channel, &m));
                }
                if let Some(n) = d.node {
                    let u = NodeUpdate::from_abi(r.from.clone(), &n);
                    if let Some((la, lo, _)) = u.pos {
                        r.position = Some((la, lo));
                    }
                    r.nodes.push(u);
                }
                return r;
            }
        }
        r.kind = "ENCRYPTED".into();
        r.note = if h.channel == 0 && h.to != 0xFFFF_FFFF && !hash_matched {
            "encrypted (direct)".into()
        } else if hash_matched {
            "wrong key or damaged payload".into()
        } else {
            format!("unknown channel 0x{:02x}", h.channel)
        };
        r
    }

    // ---------------------------------------------------------------- MeshCore

    pub fn decode_meshcore(&self, p: &[u8]) -> Packet {
        let mut r = Packet {
            hops: -1,
            ..Packet::default()
        };
        let h = match meshcore::parse_header(p) {
            Ok(h) => h,
            Err(e) => {
                r.note = String::from_utf8_lossy(e).into_owned();
                return r;
            }
        };
        r.ok = true;
        r.kind = st(&h.type_name);
        r.hops = h.hcnt as i32;
        let path = st(&h.path);
        if !path.is_empty() {
            r.field("path", &path);
        }
        r.field(
            "route",
            ["flood+transport", "flood", "direct", "direct+transport"][h.route as usize & 3],
        );
        let (po, pa, m) = (h.path_off as usize, h.pay_off as usize, h.m as usize);
        let plen = h.hcnt as usize * h.hsz as usize;
        if po + plen > p.len() || pa + m > p.len() {
            r.ok = false;
            return r;
        }
        let pay = &p[pa..pa + m];
        let mut sig_ok = false;
        if h.kind == 4 && m > 100 {
            // ADVERT: the signature covers public key, time and the app data (at most 32 bytes)
            let al = (m - 100).min(32);
            let mut msg = pay[..36].to_vec();
            msg.extend_from_slice(&pay[100..100 + al]);
            sig_ok = crypto::ed25519_verify(&pay[..32], &msg, &pay[36..100]);
        }
        let o = meshcore::decode(&h, &p[po..po + plen], pay, sig_ok);
        if o.from.len != 0 {
            r.from = st(&o.from);
        }
        if o.to.len != 0 {
            r.to = st(&o.to);
        }
        r.decrypted = o.decrypted != 0;
        r.note = st(&o.note);
        r.detail = st(&o.detail);
        if o.has_node != 0 {
            let u = NodeUpdate::from_abi(r.from.clone(), &o.node);
            if let Some((la, lo, _)) = u.pos {
                r.position = Some((la, lo));
            }
            r.nodes.push(u);
        }
        if o.need_crypto != 0 {
            let via = h.via.as_bytes().to_vec();
            let kind = if h.kind == 5 || h.kind == 6 {
                h.kind
            } else {
                5
            };
            if !self.meshcore_group(kind, h.hcnt, &via, pay, &mut r) && h.kind != 5 && h.kind != 6 {
                r.note = "encrypted (direct)".into();
                r.detail = format!(
                    "to {} from {}{}",
                    r.to,
                    r.from,
                    String::from_utf8_lossy(&via)
                );
            }
        }
        r
    }

    /// GRP_TXT / GRP_DATA: the channel whose hash matches the first byte and whose MAC fits decrypts it.
    fn meshcore_group(&self, kind: u8, hcnt: u8, via: &[u8], pay: &[u8], r: &mut Packet) -> bool {
        if pay.len() < 4 {
            return false;
        }
        let hash = pay[0];
        r.channel = format!("0x{hash:02x}");
        let mut any = false;
        for c in self.mc.iter().filter(|c| c.hash == hash) {
            any = true;
            let src = &pay[1..];
            let enc = &src[2..];
            if enc.is_empty() || !enc.len().is_multiple_of(16) {
                continue;
            }
            let mac = crypto::hmac_sha256(&c.secret, enc);
            if mac[..2] != src[..2] {
                continue;
            }
            let mut k16 = [0u8; 16];
            k16.copy_from_slice(&c.secret[..16]);
            let d = crypto::aes128_ecb_decrypt(&k16, enc);
            let g = meshcore::group_plain(kind, hcnt, via, &d);
            r.decrypted = true;
            r.channel = c.name.clone();
            r.kind = st(&g.type_name);
            r.note = st(&g.note);
            r.detail = st(&g.detail);
            if g.has_message != 0 {
                let t = TextMsg::from_abi(&c.name, &g.message);
                r.from = t.from.clone();
                r.to = c.name.clone();
                r.messages.push(t);
            }
            return true;
        }
        r.note = st(&meshcore::group_fail_note(hash, any));
        false
    }
}

// ---------------------------------------------------------------- LoRa APRS, MeshCom, LoRaWAN

fn base_call(c: &str) -> &str {
    c.split('-').next().unwrap_or(c)
}

fn clean(b: &[u8]) -> String {
    let mut s = onair_mesh::abi::S2048::default();
    s.write(|w| aprs::clean_text(w, b));
    st(&s)
}

/// The APRS information field: type, summary, position.
fn aprs_info(dest: &str, info: &[u8], r: &mut Packet) -> bool {
    use onair_ax25::aprs as ax;
    let mut buf = vec![0u8; 4096];
    let mut inf = ax::Info::default();
    let ok = {
        let mut a = onair_ax25::arena::Arena::new(&mut buf);
        ax::parse(base_call(dest).as_bytes(), info, &mut inf, &mut a)
    };
    if !ok {
        return false;
    }
    let span = |s: onair_ax25::arena::Span| {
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

// ---------------------------------------------------------------- builders (test signal)

/// A minimal protobuf writer.
#[derive(Default)]
pub struct PbWriter(pub Vec<u8>);

impl PbWriter {
    fn raw_varint(&mut self, mut v: u64) {
        while v >= 0x80 {
            self.0.push((v as u8) | 0x80);
            v >>= 7;
        }
        self.0.push(v as u8);
    }
    pub fn varint(&mut self, f: u32, v: u64) {
        self.raw_varint((f as u64) << 3);
        self.raw_varint(v);
    }
    pub fn bytes(&mut self, f: u32, b: &[u8]) {
        self.raw_varint((f as u64) << 3 | 2);
        self.raw_varint(b.len() as u64);
        self.0.extend_from_slice(b);
    }
    pub fn fixed32(&mut self, f: u32, v: u32) {
        self.raw_varint((f as u64) << 3 | 5);
        self.0.extend_from_slice(&v.to_le_bytes());
    }
    pub fn float(&mut self, f: u32, v: f32) {
        self.fixed32(f, v.to_bits());
    }
}

/// The Data protobuf (portnum, payload, reply id, bitfield 0).
pub fn meshtastic_data(port: u32, payload: &[u8], reply_id: u32) -> Vec<u8> {
    let mut w = PbWriter::default();
    w.varint(1, port as u64);
    if !payload.is_empty() {
        w.bytes(2, payload);
    }
    if reply_id != 0 {
        w.fixed32(7, reply_id);
    }
    w.varint(9, 0);
    w.0
}

/// Header + AES-CTR(key) of the Data protobuf, on the channel `channel` (its hash goes into the header).
#[allow(clippy::too_many_arguments)]
pub fn meshtastic_packet(
    from: u32,
    to: u32,
    id: u32,
    hop_limit: u8,
    hop_start: u8,
    channel: &str,
    key: &[u8],
    data: &[u8],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(16 + data.len());
    out.extend_from_slice(&to.to_le_bytes());
    out.extend_from_slice(&from.to_le_bytes());
    out.extend_from_slice(&id.to_le_bytes());
    out.push((hop_limit & 7) | (hop_start & 7) << 5);
    out.push(tables::channel_hash(channel.as_bytes(), key));
    out.push(0);
    out.push(from as u8);
    let mut body = data[..data.len().min(255 - 16)].to_vec();
    if !key.is_empty() {
        crypto::aes_ctr(key, &crypto::meshtastic_nonce(id, from), &mut body);
    }
    out.extend_from_slice(&body);
    out
}

/// A Meshtastic test node.
#[derive(Clone, Debug)]
pub struct MtNode {
    pub num: u32,
    pub long_name: &'static str,
    pub short_name: &'static str,
    pub hw: i32,
    pub lat: f64,
    pub lon: f64,
    pub alt: f64,
}

pub fn mt_user(n: &MtNode) -> Vec<u8> {
    let mut u = PbWriter::default();
    u.bytes(1, format!("!{:08x}", n.num).as_bytes());
    u.bytes(2, n.long_name.as_bytes());
    u.bytes(3, n.short_name.as_bytes());
    u.varint(5, n.hw as u64);
    u.0
}

pub fn mt_position(n: &MtNode, unix: u32) -> Vec<u8> {
    let mut w = PbWriter::default();
    w.fixed32(1, (n.lat * 1e7).round() as i32 as u32);
    w.fixed32(2, (n.lon * 1e7).round() as i32 as u32);
    w.varint(3, n.alt.round() as i64 as u64);
    w.fixed32(4, unix);
    w.varint(5, 2);
    w.varint(19, 8);
    w.varint(23, 32);
    w.0
}

pub fn mt_telemetry(battery: u32, voltage: f32, ch_util: f32, air_tx: f32, uptime: u32) -> Vec<u8> {
    let mut dm = PbWriter::default();
    dm.varint(1, battery as u64);
    dm.float(2, voltage);
    dm.float(3, ch_util);
    dm.float(4, air_tx);
    dm.varint(5, uptime as u64);
    let mut t = PbWriter::default();
    t.bytes(2, &dm.0);
    t.0
}

pub fn mt_env(temp: f32, hum: f32, hpa: f32) -> Vec<u8> {
    let mut em = PbWriter::default();
    em.float(1, temp);
    em.float(2, hum);
    em.float(3, hpa);
    let mut t = PbWriter::default();
    t.bytes(3, &em.0);
    t.0
}

/// MeshCore test key pair: seed = SHA-256("mctest" + seed byte).
pub fn meshcore_keys(seed: u8) -> ([u8; 32], [u8; 32]) {
    let s = crypto::sha256(&[b'm', b'c', b't', b'e', b's', b't', seed]);
    (s, crypto::ed25519_public(&s))
}

/// ADVERT, flood, no path (AdvertDataBuilder::encodeTo: flags, position, name).
pub fn meshcore_advert(
    seed: u8,
    name: &str,
    lat: f64,
    lon: f64,
    repeater: bool,
    unix: u32,
) -> Vec<u8> {
    let (sk, pk) = meshcore_keys(seed);
    let mut app =
        vec![(if repeater { 2 } else { 1 }) | 0x10 | if name.is_empty() { 0 } else { 0x80 }];
    app.extend_from_slice(&((lat * 1e6) as i32).to_le_bytes());
    app.extend_from_slice(&((lon * 1e6) as i32).to_le_bytes());
    let room = 32 - app.len();
    app.extend_from_slice(&name.as_bytes()[..name.len().min(room)]);
    let mut msg = pk.to_vec();
    msg.extend_from_slice(&unix.to_le_bytes());
    msg.extend_from_slice(&app);
    let sig = crypto::ed25519_sign(&sk, &msg);
    let mut out = vec![(4 << 2) | 1, 0];
    out.extend_from_slice(&pk);
    out.extend_from_slice(&unix.to_le_bytes());
    out.extend_from_slice(&sig);
    out.extend_from_slice(&app);
    out
}

/// GRP_TXT on a channel secret: time, flags, "name: text", AES-128-ECB, 2 byte HMAC.
pub fn meshcore_group_text(
    secret16: &[u8; 16],
    from: &str,
    unix: u32,
    text: &str,
    path: &[u8],
) -> Vec<u8> {
    let mut plain = unix.to_le_bytes().to_vec();
    plain.push(0);
    plain.extend_from_slice(format!("{from}: {text}").as_bytes());
    plain.truncate((184 - 3) / 16 * 16);
    let ct = crypto::aes128_ecb_encrypt(secret16, &plain);
    let mut key32 = [0u8; 32];
    key32[..16].copy_from_slice(secret16);
    let mac = crypto::hmac_sha256(&key32, &ct);
    let mut out = vec![(5 << 2) | 1, (path.len().min(63)) as u8];
    out.extend_from_slice(&path[..path.len().min(63)]);
    out.push(crypto::sha256(secret16)[0]);
    out.extend_from_slice(&mac[..2]);
    out.extend_from_slice(&ct);
    out
}

pub fn lora_aprs_frame(tnc2: &str) -> Vec<u8> {
    let mut v = vec![0x3C, 0xFF, 0x01];
    v.extend_from_slice(tnc2.as_bytes());
    v
}

/// A MeshCom frame (encodeAPRS: type, id, flags, "SRC>DEST" + type + payload, 0, hw, mod, 16 bit sum, fw, last hw, sub version, 0x7E).
pub fn meshcom_frame(kind: u8, id: u32, src: &str, dest: &str, payload: &str) -> Vec<u8> {
    let mut b = vec![kind];
    b.extend_from_slice(&id.to_le_bytes());
    b.push(5 | 0x10);
    b.extend_from_slice(src.as_bytes());
    b.push(b'>');
    b.extend_from_slice(dest.as_bytes());
    b.push(kind);
    b.extend_from_slice(payload.as_bytes());
    b.push(0);
    b.push(4);
    b.push(3);
    let sum: u32 = b.iter().map(|&c| c as u32).sum();
    b.push((sum >> 8) as u8);
    b.push(sum as u8);
    b.extend_from_slice(&[35, 0x84, b'a', 0x7E]);
    b
}

/// A LoRaWAN data frame (MIC not computed: it needs the device's key and is not checked).
pub fn lorawan_data(
    mtype: u8,
    dev_addr: u32,
    adr: bool,
    fcnt: u16,
    fopts: &[u8],
    fport: Option<u8>,
    frm: &[u8],
    mic: u32,
) -> Vec<u8> {
    let mut v = vec![(mtype & 7) << 5];
    v.extend_from_slice(&dev_addr.to_le_bytes());
    let fl = fopts.len().min(15);
    v.push(if adr { 0x80 } else { 0 } | fl as u8);
    v.extend_from_slice(&fcnt.to_le_bytes());
    v.extend_from_slice(&fopts[..fl]);
    if let Some(port) = fport {
        v.push(port);
        v.extend_from_slice(frm);
    }
    v.extend_from_slice(&mic.to_be_bytes());
    v
}

pub fn lorawan_join(join_eui: u64, dev_eui: u64, nonce: u16, mic: u32) -> Vec<u8> {
    let mut v = vec![0u8];
    v.extend_from_slice(&join_eui.to_le_bytes());
    v.extend_from_slice(&dev_eui.to_le_bytes());
    v.extend_from_slice(&nonce.to_le_bytes());
    v.extend_from_slice(&mic.to_be_bytes());
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    fn node() -> MtNode {
        MtNode {
            num: 0x2a123456,
            long_name: "Test Base",
            short_name: "TB",
            hw: 4,
            lat: 54.6872,
            lon: 25.2797,
            alt: 112.0,
        }
    }

    #[test]
    fn meshtastic_round_trip() {
        let k = Keys::new();
        let n = node();
        let text = meshtastic_data(1, b"hello mesh", 0);
        let p = meshtastic_packet(
            n.num,
            0xFFFF_FFFF,
            77,
            3,
            3,
            "LongFast",
            &tables::DEFAULT_PSK,
            &text,
        );
        let r = k.decode_meshtastic(&p);
        assert!(r.ok && r.decrypted, "{r:?}");
        assert_eq!(r.channel, "LongFast");
        assert_eq!(r.messages.len(), 1);
        assert_eq!(r.messages[0].text, "hello mesh");
        let pos = meshtastic_packet(
            n.num,
            0xFFFF_FFFF,
            78,
            3,
            3,
            "LongFast",
            &tables::DEFAULT_PSK,
            &meshtastic_data(3, &mt_position(&n, 1_791_360_000), 0),
        );
        let r = k.decode_meshtastic(&pos);
        let (la, lo) = r.position.unwrap();
        assert!((la - 54.6872).abs() < 1e-5 && (lo - 25.2797).abs() < 1e-5);
        let ni = meshtastic_packet(
            n.num,
            0xFFFF_FFFF,
            79,
            3,
            3,
            "LongFast",
            &tables::DEFAULT_PSK,
            &meshtastic_data(4, &mt_user(&n), 0),
        );
        let r = k.decode_meshtastic(&ni);
        assert_eq!(r.nodes[0].long_name, "Test Base");
        // a user channel
        let mut k2 = Keys::new();
        let key = [7u8; 16];
        let pk = meshtastic_packet(n.num, 0xFFFF_FFFF, 80, 3, 3, "Secret", &key, &text);
        assert!(!k2.decode_meshtastic(&pk).decrypted);
        assert!(k2.add_meshtastic("Secret", "BwcHBwcHBwcHBwcHBwcHBw=="));
        assert!(k2.decode_meshtastic(&pk).decrypted);
    }

    #[test]
    fn meshcore_round_trip() {
        let k = Keys::new();
        let adv = meshcore_advert(11, "Base One", 54.68, 25.28, false, 1_791_360_000);
        let r = k.decode_meshcore(&adv);
        assert!(r.ok, "{r:?}");
        assert_eq!(r.kind, "ADVERT");
        assert_eq!(r.nodes[0].long_name, "Base One");
        assert_eq!(r.nodes[0].signature_ok, Some(true));
        assert!(r.position.is_some());
        let mut bad = adv.clone();
        bad[50] ^= 1;
        assert_eq!(k.decode_meshcore(&bad).nodes[0].signature_ok, Some(false));
        let g = meshcore_group_text(
            &MESHCORE_PUBLIC,
            "Base One",
            1_791_360_000,
            "hi all",
            &[0x12],
        );
        let r = k.decode_meshcore(&g);
        assert!(r.decrypted, "{r:?}");
        assert_eq!(r.messages[0].text, "hi all");
        assert_eq!(r.messages[0].from, "Base One");
        // hashtag channel
        let h = meshcore_group_text(&hashtag_secret("#test"), "X", 1, "tag", &[]);
        assert!(!k.decode_meshcore(&h).decrypted);
        let mut k2 = Keys::new();
        assert!(k2.add_meshcore("#test", ""));
        assert_eq!(k2.decode_meshcore(&h).messages[0].text, "tag");
    }

    #[test]
    fn aprs_meshcom_lorawan() {
        let r = decode_lora_aprs(&lora_aprs_frame(
            "LY1AB-7>APLRT1,WIDE1-1:!5441.23N/02516.78E>Tracker",
        ));
        assert!(r.ok, "{r:?}");
        let (la, lo) = r.position.unwrap();
        assert!((la - 54.6872).abs() < 1e-3 && (lo - 25.2797).abs() < 1e-3);
        let r = decode_meshcom(&meshcom_frame(
            b':',
            0x1234,
            "LY1MC-1",
            "*",
            "Hello MeshCom",
        ));
        assert!(r.ok, "{r:?}");
        assert_eq!(r.messages[0].text, "Hello MeshCom");
        let r = decode_meshcom(&meshcom_frame(
            b'!',
            0x1235,
            "LY1MC-1",
            "*",
            "5441.23N/02516.78E#/B=085",
        ));
        assert!(r.ok && r.position.is_some(), "{r:?}");
        let r = decode_lorawan(&lorawan_data(
            2,
            0x260B1A2C,
            true,
            1200,
            &[],
            Some(1),
            &[1, 2, 3],
            0xdeadbeef,
        ));
        assert!(r.ok, "{r:?}");
        assert!(
            r.fields
                .iter()
                .any(|(k, v)| k == "network" && v.contains("Things")),
            "{:?}",
            r.fields
        );
        let r = decode_lorawan(&lorawan_join(0xA840410000000101, 0xA84041000181C61A, 7, 1));
        assert!(r.ok && r.kind.contains("Join"), "{r:?}");
    }
}
