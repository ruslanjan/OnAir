// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ADS-L 4 SRD-860 (EASA, Issue 2): the air format of the European light-aviation iConspicuity link.
//!
//! * M-band 868.2 / 868.4 MHz: GFSK BT 0.5, +-50 kHz, 100 kchip/s, Manchester (1 = chips 01) over sync and packet.
//! * O-band LDR 869.525 MHz: GFSK BT 1.0, +-12.5 kHz, 38.4 kchip/s, a fixed legacy header, the packet, CRC-8.
//! * O-band HDR 869.525 MHz: GMSK BT 0.5, 200 kchip/s.
//!
//! Packet = length, network header (version, signature flag, key index, parity type), ADS-L data, parity. The data is XXTEA scrambled
//! with the published all-zero key (key index 0) or sent clear (3); 1 and 2 are reserved. Integers are little endian, bit offsets count
//! from the least significant bit; the CRC-24 goes on air most significant byte first.

use crate::rs::Rs;
use std::sync::OnceLock;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Band {
    M0 = 0,
    M1 = 1,
    Ldr = 2,
    Hdr = 3,
}

pub const BANDS: [Band; 4] = [Band::M0, Band::M1, Band::Ldr, Band::Hdr];

impl Band {
    pub fn freq(self) -> f64 {
        [868.2e6, 868.4e6, 869.525e6, 869.525e6][self as usize]
    }
    pub fn chip_rate(self) -> f64 {
        [100e3, 100e3, 38400.0, 200e3][self as usize]
    }
    pub fn deviation(self) -> f64 {
        [50e3, 50e3, 12500.0, 50e3][self as usize]
    }
    pub fn bt(self) -> f64 {
        [0.5, 0.5, 1.0, 0.5][self as usize]
    }
    pub fn name(self) -> &'static str {
        ["M0 868.2", "M1 868.4", "O LDR 869.525", "O HDR 869.525"][self as usize]
    }
    pub fn manchester(self) -> bool {
        matches!(self, Band::M0 | Band::M1)
    }
    /// The sync word after Manchester decoding (M-band) or as chips.
    pub fn sync(self) -> u32 {
        match self {
            Band::M0 | Band::M1 => SYNC_M,
            Band::Ldr => SYNC_LDR,
            Band::Hdr => SYNC_HDR,
        }
    }
}

/// Four preamble 1s, the 0101 of the "1001 1001" tail, sync 0x72 0x4B.
pub const SYNC_M: u32 = 0xF5724B;
/// Eight preamble chips, sync 0xB4 0x2B.
pub const SYNC_LDR: u32 = 0xAAB42B;
/// Eight preamble chips, sync 0x2D 0xD4.
pub const SYNC_HDR: u32 = 0xAA2DD4;
pub const SYNC_BITS: u32 = 24;
pub const LDR_HEADER: [u8; 6] = [0x00, 0x00, 0x00, 0x00, 0x18, 0x71];
pub const TRAFFIC_NET_BYTES: usize = 24;
pub const STATUS_NET_BYTES: usize = 16;
pub const MAX_TARGETS: usize = 10;
pub const RS_PARITY: usize = 32;

pub const TYPE_TRAFFIC: u8 = 2;
pub const TYPE_STATUS: u8 = 3;
pub const TYPE_UPLINK: u8 = 4;
pub const TYPE_FISB: u8 = 5;
pub const TYPE_REMOTE_ID: u8 = 6;

pub const AMT_RANDOM: u8 = 0;
pub const AMT_ICAO: u8 = 5;
pub const AMT_FLARM: u8 = 6;
pub const AMT_OGN: u8 = 7;
pub const AMT_FANET: u8 = 8;

fn get_bits(d: &[u8], off: usize, n: usize) -> u32 {
    let mut v = 0;
    for i in 0..n {
        let b = off + i;
        if d.get(b >> 3).is_some_and(|x| (x >> (b & 7)) & 1 != 0) {
            v |= 1 << i;
        }
    }
    v
}

fn set_bits(d: &mut [u8], off: usize, n: usize, v: u32) {
    for i in 0..n {
        let b = off + i;
        if let Some(x) = d.get_mut(b >> 3) {
            *x = (*x & !(1 << (b & 7))) | ((((v >> i) & 1) as u8) << (b & 7));
        }
    }
}

const DELTA: u32 = 0x9e37_79b9;

/// XXTEA (Corrected Block TEA) with a fixed round count, as in the FLARM and ADS-L code.
pub fn btea(v: &mut [u32], encrypt: bool, key: &[u32; 4], rounds: u32) {
    let n = v.len();
    if n < 2 {
        return;
    }
    let mx = |z: u32, y: u32, sum: u32, p: usize, e: u32| {
        ((z >> 5 ^ y << 2).wrapping_add(y >> 3 ^ z << 4))
            ^ ((sum ^ y).wrapping_add(key[(p & 3) ^ e as usize] ^ z))
    };
    let r = if rounds > 0 {
        rounds
    } else {
        6 + 52 / n as u32
    };
    if encrypt {
        let mut sum = 0u32;
        let mut z = v[n - 1];
        for _ in 0..r {
            sum = sum.wrapping_add(DELTA);
            let e = (sum >> 2) & 3;
            for p in 0..n - 1 {
                let y = v[p + 1];
                v[p] = v[p].wrapping_add(mx(z, y, sum, p, e));
                z = v[p];
            }
            let y = v[0];
            v[n - 1] = v[n - 1].wrapping_add(mx(z, y, sum, n - 1, e));
            z = v[n - 1];
        }
    } else {
        let mut sum = r.wrapping_mul(DELTA);
        let mut y = v[0];
        for _ in 0..r {
            let e = (sum >> 2) & 3;
            for p in (1..n).rev() {
                let z = v[p - 1];
                v[p] = v[p].wrapping_sub(mx(z, y, sum, p, e));
                y = v[p];
            }
            let z = v[n - 1];
            v[0] = v[0].wrapping_sub(mx(z, y, sum, 0, e));
            y = v[0];
            sum = sum.wrapping_sub(DELTA);
        }
    }
}

/// The data scrambling: XXTEA, the all-zero key, 6 rounds, over whole little-endian words.
fn scramble(b: &mut [u8], encrypt: bool) {
    let words = b.len() / 4;
    if words < 2 {
        return;
    }
    let mut w: Vec<u32> = (0..words)
        .map(|i| u32::from_le_bytes([b[4 * i], b[4 * i + 1], b[4 * i + 2], b[4 * i + 3]]))
        .collect();
    btea(&mut w, encrypt, &[0; 4], 6);
    for (i, x) in w.iter().enumerate() {
        b[4 * i..4 * i + 4].copy_from_slice(&x.to_le_bytes());
    }
}

/// The specification's CRC-24 routine (the Mode S polynomial): the 3 low bytes.
pub fn crc24(d: &[u8]) -> u32 {
    let mut crc = 0u32;
    let mut pass = |input: u8| {
        crc |= input as u32;
        for _ in 0..8 {
            if crc & 0x8000_0000 != 0 {
                crc ^= 0xFFFA_0480;
            }
            crc <<= 1;
        }
    };
    for &x in d {
        pass(x);
    }
    pass(0);
    pass(0);
    pass(0);
    crc >> 8
}

/// O-band LDR CRC-8, start 0x71.
pub fn crc8(d: &[u8]) -> u8 {
    let mut crc = 0x71u8;
    for &x in d {
        crc ^= x;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0x07
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Reed-Solomon of ADS-L: GF(256) with 0x11D, primitive element 11, first root 121, 32 parity bytes.
pub fn rs() -> &'static Rs {
    static R: OnceLock<Rs> = OnceLock::new();
    R.get_or_init(|| Rs::new(0x11D, RS_PARITY, 121, 11))
}

/// Exponential fields: N is the width of the base, two exponent bits on top.
pub fn exp_decode(raw: u32, n: u32) -> u32 {
    let e = (raw >> n) & 3;
    let base = raw & ((1 << n) - 1);
    (((1 << n) + base) << e) - (1 << n)
}

fn exp_encode_full(v: u32, n: u32) -> u32 {
    let mut e = 3u32;
    while e > 0 && v < (1 << (n + e)) - (1 << n) {
        e -= 1;
    }
    let base = ((v + (1 << n)).saturating_sub(1 << (n + e))) >> e;
    (e << n) | base.min((1 << n) - 1)
}

/// Clamps to the largest code below the all-ones "invalid" one.
pub fn exp_encode(v: u32, n: u32) -> u32 {
    let r = exp_encode_full(v, n);
    if r == (4 << n) - 1 { r - 1 } else { r }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Traffic {
    pub amt: u8,
    pub addr: u32,
    pub relay: bool,
    /// Quarter seconds, 0 - 59.
    pub time_q: u32,
    /// 0 undefined, 1 ground, 2 airborne.
    pub flight_state: u32,
    pub category: u32,
    pub emergency: u32,
    pub pos: Option<(f64, f64)>,
    /// Metres above the WGS-84 ellipsoid.
    pub alt_m: Option<i32>,
    pub speed_ms: Option<f64>,
    pub climb_ms: Option<f64>,
    pub track_deg: Option<f64>,
    pub sil: u32,
    pub design: u32,
    pub nic: u32,
    pub h_acc: u32,
    pub v_acc: u32,
    pub vel_acc: u32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Status {
    pub max_version: u32,
    pub m_rx: u32,
    pub ldr_rx: u32,
    pub hdr_rx: u32,
    pub mobile: u32,
    pub econ_rx: u32,
    pub econ_tx: u32,
    pub xpdr: u32,
    pub traffic_client: bool,
    pub fis_client: bool,
}

pub fn pack_traffic(t: &Traffic) -> [u8; 15] {
    let mut p = [0u8; 15];
    set_bits(&mut p, 0, 6, t.time_q & 63);
    set_bits(&mut p, 6, 2, t.flight_state & 3);
    set_bits(&mut p, 8, 5, t.category & 31);
    set_bits(&mut p, 13, 3, t.emergency & 7);
    let (mut la, mut lo) = (0x800000u32, 0x800000u32);
    if let Some((lat, lon)) = t.pos {
        la = ((lat * 93206.0).round().clamp(-8388607.0, 8388607.0) as i32 as u32) & 0xFFFFFF;
        lo = ((lon * 46603.0).round().clamp(-8388607.0, 8388607.0) as i32 as u32) & 0xFFFFFF;
    }
    set_bits(&mut p, 16, 24, la);
    set_bits(&mut p, 40, 24, lo);
    set_bits(
        &mut p,
        64,
        8,
        t.speed_ms
            .map(|s| exp_encode((s.max(0.0) * 4.0).round() as u32, 6))
            .unwrap_or(0xFF),
    );
    set_bits(
        &mut p,
        72,
        14,
        t.alt_m
            .map(|a| exp_encode((a + 320).max(0) as u32, 12))
            .unwrap_or(0x3FFF),
    );
    let mut cl = 0x1FF;
    if let Some(c) = t.climb_ms {
        let q = (c * 8.0).round() as i32;
        cl = exp_encode_full(q.unsigned_abs(), 6);
        if q < 0 {
            if cl == 0xFF {
                cl = 0xFE;
            }
            cl |= 0x100;
        }
    }
    set_bits(&mut p, 86, 9, cl);
    let tr = t
        .track_deg
        .map(|d| ((d + 360.0) % 360.0 * 512.0 / 360.0).round() as u32 & 511)
        .unwrap_or(0);
    set_bits(&mut p, 95, 9, tr);
    set_bits(&mut p, 104, 2, t.sil);
    set_bits(&mut p, 106, 2, t.design);
    set_bits(&mut p, 108, 4, t.nic);
    set_bits(&mut p, 112, 3, t.h_acc);
    set_bits(&mut p, 115, 2, t.v_acc);
    set_bits(&mut p, 117, 2, t.vel_acc);
    p
}

pub fn unpack_traffic(p: &[u8], amt: u8, addr: u32, relay: bool) -> Traffic {
    let mut o = Traffic {
        amt,
        addr,
        relay,
        ..Traffic::default()
    };
    o.time_q = get_bits(p, 0, 6);
    o.flight_state = get_bits(p, 6, 2);
    o.category = get_bits(p, 8, 5);
    o.emergency = get_bits(p, 13, 3);
    let (la, lo) = (get_bits(p, 16, 24), get_bits(p, 40, 24));
    if la != 0x800000 && lo != 0x800000 {
        let lat = ((la << 8) as i32 >> 8) as f64 / 93206.0;
        let lon = ((lo << 8) as i32 >> 8) as f64 / 46603.0;
        if lat.abs() <= 90.0 && lon.abs() <= 180.0 {
            o.pos = Some((lat, lon));
        }
    }
    let sp = get_bits(p, 64, 8);
    if sp != 0xFF {
        o.speed_ms = Some(exp_decode(sp, 6) as f64 * 0.25);
    }
    let al = get_bits(p, 72, 14);
    if al != 0x3FFF {
        o.alt_m = Some(exp_decode(al, 12) as i32 - 320);
    }
    let cl = get_bits(p, 86, 9);
    // 0x1FF invalid (Issue 2); 0x100 ("minus zero") is what OGN and SoftRF trackers send for "no climb rate"
    if cl != 0x1FF && cl != 0x100 {
        let s = if cl & 0x100 != 0 { -1.0 } else { 1.0 };
        o.climb_ms = Some(exp_decode(cl & 0xFF, 6) as f64 * 0.125 * s);
    }
    if sp != 0xFF && sp != 0 {
        o.track_deg = Some(get_bits(p, 95, 9) as f64 * 360.0 / 512.0);
    }
    o.sil = get_bits(p, 104, 2);
    o.design = get_bits(p, 106, 2);
    o.nic = get_bits(p, 108, 4);
    o.h_acc = get_bits(p, 112, 3);
    o.v_acc = get_bits(p, 115, 2);
    o.vel_acc = get_bits(p, 117, 2);
    o
}

pub fn pack_status(s: &Status) -> [u8; 7] {
    let mut p = [0u8; 7];
    set_bits(&mut p, 0, 4, s.max_version);
    set_bits(&mut p, 4, 2, s.m_rx);
    set_bits(&mut p, 6, 2, s.ldr_rx);
    set_bits(&mut p, 8, 2, s.hdr_rx);
    set_bits(&mut p, 10, 2, s.mobile);
    set_bits(&mut p, 12, 8, s.econ_rx);
    set_bits(&mut p, 20, 8, s.econ_tx);
    set_bits(&mut p, 28, 2, s.xpdr);
    set_bits(&mut p, 30, 1, s.traffic_client as u32);
    set_bits(&mut p, 31, 1, s.fis_client as u32);
    p
}

pub fn unpack_status(p: &[u8]) -> Status {
    Status {
        max_version: get_bits(p, 0, 4),
        m_rx: get_bits(p, 4, 2),
        ldr_rx: get_bits(p, 6, 2),
        hdr_rx: get_bits(p, 8, 2),
        mobile: get_bits(p, 10, 2),
        econ_rx: get_bits(p, 12, 8),
        econ_tx: get_bits(p, 20, 8),
        xpdr: get_bits(p, 28, 2),
        traffic_client: get_bits(p, 30, 1) != 0,
        fis_client: get_bits(p, 31, 1) != 0,
    }
}

/// ADS-L Data = type, sender address, payload (clear text).
pub fn make_data(typ: u8, amt: u8, addr: u32, relay: bool, payload: &[u8]) -> Vec<u8> {
    let mut d = vec![0u8; 5 + payload.len()];
    d[0] = typ;
    set_bits(&mut d, 8, 6, (amt & 63) as u32);
    set_bits(&mut d, 14, 24, addr & 0xFFFFFF);
    set_bits(&mut d, 39, 1, relay as u32);
    d[5..].copy_from_slice(payload);
    d
}

/// Network packet = header, scrambled data, parity. `key_index` 0 scrambles, 3 does not. `fec`: Reed-Solomon parity instead of the CRC.
pub fn make_network(data: &[u8], version: u8, key_index: u8, fec: bool) -> Vec<u8> {
    let mut net = vec![(version & 15) | (key_index & 3) << 5 | if fec { 0x80 } else { 0 }];
    net.extend_from_slice(data);
    if key_index == 0 {
        scramble(&mut net[1..], true);
    }
    if fec {
        let par = rs().encode(&net);
        net.extend_from_slice(&par);
    } else {
        let c = crc24(&net);
        net.extend_from_slice(&[(c >> 16) as u8, (c >> 8) as u8, c as u8]);
    }
    net
}

pub fn traffic_net(t: &Traffic, version: u8, key_index: u8, fec: bool) -> Vec<u8> {
    make_network(
        &make_data(TYPE_TRAFFIC, t.amt, t.addr, t.relay, &pack_traffic(t)),
        version,
        key_index,
        fec,
    )
}

#[derive(Clone, Debug, PartialEq)]
pub enum Kind {
    Bad,
    Reserved,
    Encrypted,
    Traffic,
    Status,
    Uplink,
    Other,
}

#[derive(Clone, Debug)]
pub struct Parsed {
    pub kind: Kind,
    pub version: u8,
    pub key_index: u8,
    pub typ: u8,
    pub signature: bool,
    pub fec: bool,
    pub relay: bool,
    pub amt: u8,
    pub addr: u32,
    pub targets: Vec<Traffic>,
    pub status: Status,
}

/// A network packet (net[0] = network header) whose parity already checked.
pub fn parse_network(net: &[u8]) -> Parsed {
    let mut o = Parsed {
        kind: Kind::Bad,
        version: 0,
        key_index: 0,
        typ: 0,
        signature: false,
        fec: false,
        relay: false,
        amt: 0,
        addr: 0,
        targets: Vec::new(),
        status: Status::default(),
    };
    let Some(&h) = net.first() else { return o };
    o.version = h & 15;
    o.signature = (h >> 4) & 1 != 0;
    o.key_index = (h >> 5) & 3;
    o.fec = h & 0x80 != 0;
    let parity = if o.fec { RS_PARITY } else { 3 };
    if net.len() < 1 + parity {
        return o;
    }
    let data_bytes = net.len() - 1 - parity;
    if data_bytes < 5 || !data_bytes.is_multiple_of(4) {
        o.kind = Kind::Reserved;
        return o;
    }
    if o.key_index == 1 || o.key_index == 2 {
        o.kind = Kind::Encrypted;
        return o;
    }
    let mut d = net[1..1 + data_bytes].to_vec();
    if o.key_index == 0 {
        scramble(&mut d, false);
    }
    o.typ = d[0];
    o.amt = get_bits(&d, 8, 6) as u8;
    o.addr = get_bits(&d, 14, 24);
    o.relay = get_bits(&d, 39, 1) != 0;
    let pay = &d[5..];
    match o.typ {
        TYPE_TRAFFIC if pay.len() >= 15 => {
            o.targets
                .push(unpack_traffic(&pay[..15], o.amt, o.addr, o.relay));
            o.kind = Kind::Traffic;
        }
        TYPE_STATUS if pay.len() >= 7 => {
            o.status = unpack_status(&pay[..7]);
            o.kind = Kind::Status;
        }
        TYPE_UPLINK if pay.len() >= 19 => {
            for e in pay.chunks_exact(19).take(MAX_TARGETS) {
                let amt = get_bits(e, 0, 6) as u8;
                let addr = get_bits(e, 6, 24);
                let t = unpack_traffic(&e[4..], amt, addr, true);
                if addr != 0 || t.pos.is_some() {
                    o.targets.push(t);
                }
            }
            o.kind = Kind::Uplink;
        }
        _ => o.kind = Kind::Other,
    }
    o
}

/// A good CRC, or Reed-Solomon when the header asks for it (corrects `net` in place). Returns the bytes corrected.
pub fn check_parity(net: &mut [u8]) -> Option<usize> {
    let n = net.len();
    if n < 4 {
        return None;
    }
    let c = (net[n - 3] as u32) << 16 | (net[n - 2] as u32) << 8 | net[n - 1] as u32;
    if crc24(&net[..n - 3]) == c {
        return Some(0);
    }
    if net[0] & 0x80 != 0 && n > RS_PARITY && n <= 255 {
        return rs().decode(net);
    }
    None
}

fn syndrome(net: &[u8]) -> u32 {
    let b = TRAFFIC_NET_BYTES - 3;
    crc24(&net[..b]) ^ ((net[b] as u32) << 16 | (net[b + 1] as u32) << 8 | net[b + 2] as u32)
}

/// Tries every error pattern over the given weakest bits of a Traffic-sized CRC packet, each with one more free bit; `net` is left
/// corrected. Returns the bits flipped.
pub fn correct_crc(net: &mut [u8], weak: &[usize]) -> Option<usize> {
    if net.len() != TRAFFIC_NET_BYTES {
        return None;
    }
    static SYN: OnceLock<Vec<u32>> = OnceLock::new();
    let syn = SYN.get_or_init(|| {
        (0..TRAFFIC_NET_BYTES * 8)
            .map(|b| {
                let mut v = [0u8; TRAFFIC_NET_BYTES];
                v[b >> 3] = 0x80 >> (b & 7);
                syndrome(&v)
            })
            .collect()
    });
    let s0 = syndrome(net);
    if s0 == 0 {
        return Some(0);
    }
    let weak = &weak[..weak.len().min(4)];
    for m in 0..(1usize << weak.len()) {
        let mut s = s0;
        let mut flips = 0;
        for (i, &w) in weak.iter().enumerate() {
            if m >> i & 1 != 0 && w < syn.len() {
                s ^= syn[w];
                flips += 1;
            }
        }
        let mut extra = None;
        if s != 0 {
            extra = syn.iter().position(|&x| x == s);
            if extra.is_none() {
                continue;
            }
        }
        for (i, &w) in weak.iter().enumerate() {
            if m >> i & 1 != 0 && w < syn.len() {
                net[w >> 3] ^= 0x80 >> (w & 7);
            }
        }
        if let Some(e) = extra {
            net[e >> 3] ^= 0x80 >> (e & 7);
            flips += 1;
        }
        return Some(flips);
    }
    None
}

fn push_bytes(c: &mut Vec<u8>, b: &[u8], manchester: bool) {
    for &x in b {
        for k in (0..8).rev() {
            let bit = (x >> k) & 1;
            if manchester {
                c.push(bit ^ 1);
                c.push(bit);
            } else {
                c.push(bit);
            }
        }
    }
}

/// A whole frame as chips (0 / 1), preamble included. `net` = the network packet.
pub fn frame_chips(band: Band, net: &[u8], preamble: Option<usize>) -> Vec<u8> {
    let mut c = Vec::new();
    let len = [net.len() as u8];
    match band {
        Band::M0 | Band::M1 => {
            for _ in 0..preamble.unwrap_or(8) {
                c.extend_from_slice(&[0, 1]);
            }
            for _ in 0..2 {
                c.extend_from_slice(&[1, 0, 0, 1]);
            }
            push_bytes(&mut c, &[0x72, 0x4B], true);
            push_bytes(&mut c, &len, true);
            push_bytes(&mut c, net, true);
        }
        Band::Ldr => {
            for _ in 0..preamble.unwrap_or(40) {
                c.extend_from_slice(&[1, 0]);
            }
            push_bytes(&mut c, &[0xB4, 0x2B], false);
            push_bytes(&mut c, &LDR_HEADER, false);
            push_bytes(&mut c, net, false);
            push_bytes(&mut c, &[crc8(net)], false);
        }
        Band::Hdr => {
            for _ in 0..preamble.unwrap_or(12) {
                c.extend_from_slice(&[1, 0]);
            }
            push_bytes(&mut c, &[0x2D, 0xD4], false);
            push_bytes(&mut c, &len, false);
            push_bytes(&mut c, net, false);
        }
    }
    c
}

pub fn category_name(c: u32) -> &'static str {
    const N: [&str; 18] = [
        "unknown",
        "light aircraft",
        "fixed wing",
        "light rotorcraft",
        "glider",
        "lighter than air",
        "ultralight",
        "paraglider",
        "skydiver",
        "eVTOL / UAM",
        "gyrocopter",
        "UAS (open)",
        "UAS (specific)",
        "UAS (certified)",
        "model plane",
        "heavy rotorcraft",
        "hang-glider",
        "paramotor",
    ];
    N.get(c as usize).copied().unwrap_or("reserved")
}

pub fn emergency_name(e: u32) -> &'static str {
    const N: [&str; 8] = [
        "undefined",
        "none",
        "general emergency",
        "lifeguard / medical",
        "no communications",
        "unlawful interference",
        "downed aircraft",
        "reserved",
    ];
    N.get(e as usize).copied().unwrap_or("reserved")
}

pub fn amt_name(a: u8) -> &'static str {
    match a {
        AMT_RANDOM => "random",
        AMT_ICAO => "ICAO",
        AMT_FLARM => "FLARM",
        AMT_OGN => "OGN",
        AMT_FANET => "FANET",
        9.. => "manufacturer",
        _ => "reserved",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    pub fn sample() -> Traffic {
        Traffic {
            amt: AMT_FLARM,
            addr: 0xDD4711,
            time_q: 17,
            flight_state: 2,
            category: 4,
            emergency: 1,
            pos: Some((54.712345, 25.287654)),
            alt_m: Some(950),
            speed_ms: Some(31.5),
            climb_ms: Some(-1.5),
            track_deg: Some(270.0),
            h_acc: 6,
            v_acc: 2,
            vel_acc: 2,
            ..Traffic::default()
        }
    }

    #[test]
    fn traffic_round_trip() {
        let t = sample();
        let net = traffic_net(&t, 1, 0, false);
        assert_eq!(net.len(), TRAFFIC_NET_BYTES);
        let mut n2 = net.clone();
        assert_eq!(check_parity(&mut n2), Some(0));
        let p = parse_network(&net);
        assert_eq!(p.kind, Kind::Traffic);
        let r = &p.targets[0];
        assert_eq!(
            (r.amt, r.addr, r.category, r.alt_m),
            (AMT_FLARM, 0xDD4711, 4, Some(950))
        );
        let (la, lo) = r.pos.unwrap();
        assert!((la - 54.712345).abs() < 2e-5 && (lo - 25.287654).abs() < 3e-5);
        assert_eq!(r.speed_ms, Some(31.5));
        assert_eq!(r.climb_ms, Some(-1.5));
        assert!((r.track_deg.unwrap() - 270.0).abs() < 1.0);
        // the scrambled data differs from the clear one
        let clear = traffic_net(&t, 1, 3, false);
        assert_ne!(clear[1..21], net[1..21]);
        assert_eq!(parse_network(&clear).targets[0], *r);
    }

    #[test]
    fn crc_repair_and_rs() {
        let net = traffic_net(&sample(), 1, 0, false);
        let mut bad = net.clone();
        bad[3] ^= 0x10;
        bad[9] ^= 0x01;
        assert_eq!(check_parity(&mut bad.clone()), None);
        // the bit 3 * 8 + 3 is one of the weak ones, bit 9 * 8 + 7 the free one
        assert_eq!(correct_crc(&mut bad, &[5, 27, 40]), Some(2));
        assert_eq!(bad, net);
        let fec = traffic_net(&sample(), 1, 0, true);
        let mut b = fec.clone();
        for i in 0..16 {
            b[i * 3] ^= 0x5A;
        }
        assert_eq!(check_parity(&mut b), Some(16));
        assert_eq!(b, fec);
    }

    #[test]
    fn exponential_fields() {
        for n in [6, 12] {
            for v in [0, 1, 63, 64, 100, 1000, 4000] {
                let r = exp_encode(v, n);
                let d = exp_decode(r, n);
                assert!(
                    d <= v.max(d) && (d as f64 - v as f64).abs() <= (v as f64 * 0.07).max(1.0)
                        || v > exp_decode((4 << n) - 2, n),
                    "{v} {d}"
                );
            }
        }
    }

    /// Vectors printed by the C++ functions (core/src/adsl/adsl_proto.cpp, flarm_proto.cpp for the XXTEA).
    #[test]
    fn known_vectors() {
        assert_eq!(crc24(b"123456789"), CRC24_123456789);
        assert_eq!(crc8(b"123456789"), CRC8_123456789);
        assert_eq!(traffic_net(&sample(), 1, 0, false), SAMPLE_NET.to_vec());
        assert_eq!(traffic_net(&sample(), 1, 0, true), SAMPLE_FEC.to_vec());
    }

    const CRC24_123456789: u32 = 0x054268;
    const CRC8_123456789: u8 = 0x1F;
    const SAMPLE_NET: [u8; 24] = [
        0x01, 0x92, 0x5A, 0x82, 0x85, 0xFC, 0xC3, 0x68, 0xA5, 0xDC, 0x4A, 0xD7, 0xFA, 0xB1, 0x3B,
        0x7A, 0x8F, 0x15, 0xB0, 0xB5, 0xC7, 0x07, 0xDA, 0xE5,
    ];
    const SAMPLE_FEC: [u8; 53] = [
        0x81, 0x92, 0x5A, 0x82, 0x85, 0xFC, 0xC3, 0x68, 0xA5, 0xDC, 0x4A, 0xD7, 0xFA, 0xB1, 0x3B,
        0x7A, 0x8F, 0x15, 0xB0, 0xB5, 0xC7, 0x47, 0x12, 0x72, 0x56, 0x28, 0xFF, 0x48, 0x27, 0x50,
        0x77, 0x8F, 0xCF, 0x7A, 0x2B, 0x8E, 0x98, 0x58, 0x18, 0x42, 0x9D, 0xFC, 0xFC, 0x47, 0xC2,
        0x79, 0x79, 0x86, 0x69, 0xDB, 0x5C, 0x31, 0x1E,
    ];
}
