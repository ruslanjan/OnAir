// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Bluetooth LE advertising: the link-layer pieces of the advertising physical channel (Core spec vol 6 part B) and the advertising data
// structures (Core Specification Supplement part A), as scanner apps show them. Receive side only: a CONNECT_IND is shown as a
// connection request and never followed. Port of core/src/ble/ble_proto.cpp.

use super::*;

// ---------------------------------------------------------------- building

/// Builder of advertising data (the test signal).
#[derive(Default, Clone)]
pub struct AdBuilder {
    pub b: Vec<u8>,
}

impl AdBuilder {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn add(mut self, typ: u8, v: &[u8]) -> Self {
        self.b.push(v.len() as u8 + 1);
        self.b.push(typ);
        self.b.extend_from_slice(v);
        self
    }
    pub fn flags(self, f: u8) -> Self {
        self.add(0x01, &[f])
    }
    pub fn name(self, s: &str) -> Self {
        self.add(0x09, s.as_bytes())
    }
    pub fn tx_power(self, dbm: i8) -> Self {
        self.add(0x0A, &[dbm as u8])
    }
    pub fn uuid16(self, u: &[u16]) -> Self {
        let v: Vec<u8> = u.iter().flat_map(|x| x.to_le_bytes()).collect();
        self.add(0x03, &v)
    }
    pub fn mfr(self, company: u16, v: &[u8]) -> Self {
        let mut w = company.to_le_bytes().to_vec();
        w.extend_from_slice(v);
        self.add(0xFF, &w)
    }
    pub fn service_data16(self, uuid: u16, v: &[u8]) -> Self {
        let mut w = uuid.to_le_bytes().to_vec();
        w.extend_from_slice(v);
        self.add(0x16, &w)
    }
    pub fn ibeacon(self, uuid: &[u8; 16], major: u16, minor: u16, power: i8) -> Self {
        let mut v = vec![0x02, 0x15];
        v.extend_from_slice(uuid);
        v.extend_from_slice(&major.to_be_bytes());
        v.extend_from_slice(&minor.to_be_bytes());
        v.push(power as u8);
        self.mfr(0x004C, &v)
    }
    pub fn eddystone_url(self, power: i8, scheme: u8, encoded: &[u8]) -> Self {
        let mut v = vec![0x10, power as u8, scheme];
        v.extend_from_slice(encoded);
        self.uuid16(&[0xFEAA]).service_data16(0xFEAA, &v)
    }
    pub fn eddystone_uid(self, power: i8, ns: &[u8; 10], inst: &[u8; 6]) -> Self {
        let mut v = vec![0x00, power as u8];
        v.extend_from_slice(ns);
        v.extend_from_slice(inst);
        v.extend_from_slice(&[0, 0]);
        self.uuid16(&[0xFEAA]).service_data16(0xFEAA, &v)
    }
    pub fn eddystone_tlm(self, mv: u16, temp_c: f64, adv_count: u32, sec_tenths: u32) -> Self {
        let t = (temp_c * 256.0).round() as i16;
        let mut v = vec![0x20, 0x00];
        v.extend_from_slice(&mv.to_be_bytes());
        v.extend_from_slice(&t.to_be_bytes());
        v.extend_from_slice(&adv_count.to_be_bytes());
        v.extend_from_slice(&sec_tenths.to_be_bytes());
        self.uuid16(&[0xFEAA]).service_data16(0xFEAA, &v)
    }
    pub fn exposure(self, rpi: &[u8; 16], meta: &[u8; 4]) -> Self {
        let mut v = rpi.to_vec();
        v.extend_from_slice(meta);
        self.flags(0x1A)
            .uuid16(&[0xFD6F])
            .service_data16(0xFD6F, &v)
    }
}

/// Header + payload: the PDU before whitening; payload already holds AdvA and the rest.
pub fn make_pdu(typ: i32, tx_random: bool, payload: &[u8], rx_random: bool) -> Vec<u8> {
    let mut p = vec![
        (typ as u8 & 0x0F) | if tx_random { 0x40 } else { 0 } | if rx_random { 0x80 } else { 0 },
        payload.len() as u8,
    ];
    p.extend_from_slice(payload);
    p
}

/// AdvA + data.
pub fn adv_payload(adv: &[u8; 6], data: &[u8]) -> Vec<u8> {
    let mut v = adv.to_vec();
    v.extend_from_slice(data);
    v
}

/// The bits on the air, LSB first: preamble, access address, whitened PDU and CRC.
pub fn packet_bits(pdu: &[u8], channel: i32) -> Vec<u8> {
    packet_bits_aa(pdu, channel, ADV_ACCESS, ADV_CRC_INIT)
}

/// The same with any access address and CRC init (the periodic and isochronous channels).
pub fn packet_bits_aa(pdu: &[u8], channel: i32, aa: u32, crc_init: u32) -> Vec<u8> {
    let mut air = pdu.to_vec();
    let c = crc24(pdu, crc_init);
    air.extend_from_slice(&[c as u8, (c >> 8) as u8, (c >> 16) as u8]);
    whiten(&mut air, channel);
    let pre: u8 = if aa & 1 != 0 { 0x55 } else { 0xAA };
    let mut bits = Vec::with_capacity(40 + air.len() * 8);
    bits.extend((0..8).map(|i| pre >> i & 1));
    bits.extend((0..32).map(|i| (aa >> i & 1) as u8));
    for v in air {
        bits.extend((0..8).map(|i| v >> i & 1));
    }
    bits
}
