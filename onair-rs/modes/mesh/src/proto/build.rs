// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Frame builders for the test signals: Meshtastic, MeshCore, LoRa APRS, MeshCom and LoRaWAN.

use super::*;

// ---------------------------------------------------------------- builders (test signal)

/// A minimal protobuf writer.
#[derive(Default)]
pub struct PbWriter(pub Vec<u8>);

impl PbWriter {
    pub(super) fn raw_varint(&mut self, mut v: u64) {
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
