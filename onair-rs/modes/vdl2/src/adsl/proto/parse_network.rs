// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

pub(super) fn syndrome(net: &[u8]) -> u32 {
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

pub(super) fn push_bytes(c: &mut Vec<u8>, b: &[u8], manchester: bool) {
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
