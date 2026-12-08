// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Sigfox uplink frame layer, from the public "Sigfox Connected Objects: Radio Specifications" (EP-SPECS Rev. 1.3, 2019):
//! Table 3-1 (length indicator, payload, authentication and container sizes), Table 3-2 (convolution codes), Table 3-3 (frame
//! types), section 2 (zones). Port of core/src/sigfox/sigfox_proto.cpp. Receive side only: the authentication code needs the
//! device's secret key and is never checked.
//!
//! One frame (bits MSB first): preamble 19 bits 1010...1, frame type 13 bits (container size and rank), then the rank's
//! convolution code over UL-CONTAINER (LI 2, BF 1, REP 1, MC 12, ID 32 with its bytes reversed, payload 0..12 bytes, auth 2..5
//! bytes) + UL-CRC (CRC-16 0x1021 over the container, start 0, xor 0xFFFF).

pub const PREAMBLE_BITS: usize = 19;
pub const FT_BITS: usize = 13;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrameType {
    pub ft: u16,
    pub container: usize,
    pub rank: u8,
    pub control: bool,
}

const fn t(ft: u16, container: usize, rank: u8, control: bool) -> FrameType {
    FrameType {
        ft,
        container,
        rank,
        control,
    }
}

pub const FRAME_TYPES: [FrameType; 18] = [
    t(0x006B, 8, 1, false),
    t(0x06E0, 8, 2, false),
    t(0x0034, 8, 3, false),
    t(0x008D, 9, 1, false),
    t(0x00D2, 9, 2, false),
    t(0x0302, 9, 3, false),
    t(0x035F, 12, 1, false),
    t(0x0598, 12, 2, false),
    t(0x05A3, 12, 3, false),
    t(0x0611, 16, 1, false),
    t(0x06BF, 16, 2, false),
    t(0x072C, 16, 3, false),
    t(0x094C, 20, 1, false),
    t(0x0971, 20, 2, false),
    t(0x0997, 20, 3, false),
    t(0x0F67, 16, 1, true),
    t(0x0FC9, 16, 2, true),
    t(0x11BE, 16, 3, true),
];

/// A regional profile: name, uplink centre MHz, downlink centre MHz, bit rate, where.
pub struct Zone {
    pub name: &'static str,
    pub ul_mhz: f64,
    pub dl_mhz: f64,
    pub baud: u32,
    pub region: &'static str,
}

pub const ZONES: [Zone; 6] = [
    Zone {
        name: "RC1",
        ul_mhz: 868.130,
        dl_mhz: 869.525,
        baud: 100,
        region: "Europe, Middle East, Africa",
    },
    Zone {
        name: "RC2",
        ul_mhz: 902.200,
        dl_mhz: 905.200,
        baud: 600,
        region: "USA, Mexico, Brazil",
    },
    Zone {
        name: "RC3",
        ul_mhz: 923.200,
        dl_mhz: 922.200,
        baud: 100,
        region: "Japan",
    },
    Zone {
        name: "RC4",
        ul_mhz: 920.800,
        dl_mhz: 922.300,
        baud: 600,
        region: "Latin America, Australia, New Zealand, Asia-Pacific",
    },
    Zone {
        name: "RC5",
        ul_mhz: 923.300,
        dl_mhz: 922.300,
        baud: 100,
        region: "South Korea",
    },
    Zone {
        name: "RC6",
        ul_mhz: 865.200,
        dl_mhz: 866.300,
        baud: 100,
        region: "India",
    },
];

/// The zone whose uplink centre is within 150 kHz of `hz`.
pub fn zone_of(hz: f64) -> Option<&'static Zone> {
    ZONES
        .iter()
        .find(|z| hz > 0.0 && (hz - z.ul_mhz * 1e6).abs() < 0.15e6)
}

/// The frame type within `max_errors` bit errors (none when two are equally close).
pub fn frame_type_of(ft: u16, max_errors: u32) -> Option<FrameType> {
    let mut best = None;
    let mut best_d = 99;
    let mut ties = 0;
    for f in FRAME_TYPES {
        let d = ((f.ft ^ ft) & 0x1FFF).count_ones();
        if d < best_d {
            best_d = d;
            best = Some(f);
            ties = 0;
        } else if d == best_d {
            ties += 1;
        }
    }
    if best_d > max_errors || ties > 0 {
        None
    } else {
        best
    }
}

pub fn frame_type_for(container: usize, rank: u8, control: bool) -> u16 {
    FRAME_TYPES
        .iter()
        .find(|f| f.container == container && f.rank == rank && f.control == control)
        .map_or(0, |f| f.ft)
}

/// Table 3-1: the payload length of a container and LI (None: not valid), and whether it is a single bit message.
pub fn payload_bytes(container: usize, li: u8) -> Option<(usize, bool)> {
    match container {
        8 => match li {
            0 => Some((0, false)),
            1 => None,
            _ => Some((0, true)),
        },
        9 => (li == 0).then_some((1, false)),
        12 => match li {
            2 => Some((2, false)),
            1 => Some((3, false)),
            0 => Some((4, false)),
            _ => None,
        },
        16 => Some((8 - li.min(3) as usize, false)),
        20 => Some((12 - li.min(3) as usize, false)),
        _ => None,
    }
}

/// The container size and LI for a payload of `n` bytes (or a single bit).
pub fn layout_for(n: usize, single_bit: bool, bit: bool) -> Option<(usize, u8)> {
    if single_bit {
        return Some((8, if bit { 3 } else { 2 }));
    }
    for c in [8, 9, 12, 16, 20] {
        for l in 0..4u8 {
            if payload_bytes(c, l) == Some((n, false)) {
                return Some((c, l));
            }
        }
    }
    None
}

pub fn frame_bits_after_preamble(container: usize) -> usize {
    FT_BITS + 8 * container + 16
}

pub fn crc16(bytes: &[u8]) -> u16 {
    let mut r: u16 = 0;
    for &v in bytes {
        r ^= (v as u16) << 8;
        for _ in 0..8 {
            r = if r & 0x8000 != 0 {
                (r << 1) ^ 0x1021
            } else {
                r << 1
            };
        }
    }
    r ^ 0xFFFF
}

/// The convolution code of a rank (1: identity, 2: 1 + X + X^2, 3: 1 + X^2), start state 0.
pub fn conv_encode(bits: &[u8], rank: u8) -> Vec<u8> {
    if rank <= 1 {
        return bits.to_vec();
    }
    let (mut s1, mut s2) = (0u8, 0u8);
    bits.iter()
        .map(|&b| {
            let o = (b ^ if rank == 2 { s1 } else { 0 } ^ s2) & 1;
            s2 = s1;
            s1 = b & 1;
            o
        })
        .collect()
}

pub fn conv_decode(bits: &[u8], rank: u8) -> Vec<u8> {
    if rank <= 1 {
        return bits.to_vec();
    }
    let (mut s1, mut s2) = (0u8, 0u8);
    bits.iter()
        .map(|&b| {
            let o = (b ^ if rank == 2 { s1 } else { 0 } ^ s2) & 1;
            s2 = s1;
            s1 = o;
            o
        })
        .collect()
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Uplink {
    pub rank: u8,
    pub container: usize,
    pub li: u8,
    pub ft: u16,
    pub control: bool,
    pub downlink_request: bool,
    pub rep: bool,
    pub single_bit: bool,
    pub bit_value: bool,
    pub mc: u32,
    pub id: u32,
    pub payload: Vec<u8>,
    pub auth: Vec<u8>,
    pub crc: u16,
}

fn put(b: &mut Vec<u8>, v: u64, n: usize) {
    for i in (0..n).rev() {
        b.push((v >> i & 1) as u8);
    }
}

/// The bits of one frame (preamble, frame type, coded content). The authentication bytes are made up (no key).
pub fn build_frame(
    id: u32,
    mc: u32,
    payload: &[u8],
    rank: u8,
    bf: bool,
    single_bit: bool,
    bit: bool,
) -> Vec<u8> {
    let payload: &[u8] = if single_bit {
        &[]
    } else {
        &payload[..payload.len().min(12)]
    };
    let (container, li) = layout_for(payload.len(), single_bit, bit).unwrap_or((8, 0));
    let na = container - 6 - payload.len();
    let mut c = vec![li << 6 | (bf as u8) << 5 | (mc >> 8 & 0x0F) as u8, mc as u8];
    c.extend_from_slice(&id.to_le_bytes());
    c.extend_from_slice(payload);
    let mut h = id.wrapping_mul(2_654_435_761) ^ mc.wrapping_mul(40503).wrapping_add(12345);
    for _ in 0..na {
        h = h.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        c.push((h >> 16) as u8);
    }
    let crc = crc16(&c);
    let mut content = Vec::new();
    for &v in &c {
        put(&mut content, v as u64, 8);
    }
    put(&mut content, crc as u64, 16);
    let mut b: Vec<u8> = (0..PREAMBLE_BITS).map(|j| (j % 2 == 0) as u8).collect();
    put(
        &mut b,
        frame_type_for(container, rank, false) as u64,
        FT_BITS,
    );
    b.extend(conv_encode(&content, rank));
    b
}

/// Read a frame whose frame type starts at `bits[pos]`: the frame type (1 bit error allowed), the content by its rank, the CRC.
pub fn parse_frame(bits: &[u8], pos: usize) -> Option<Uplink> {
    if pos + FT_BITS > bits.len() {
        return None;
    }
    let ft = bits[pos..pos + FT_BITS]
        .iter()
        .fold(0u16, |v, &b| v << 1 | (b & 1) as u16);
    let f = frame_type_of(ft, 1)?;
    let n = 8 * f.container + 16;
    if pos + FT_BITS + n > bits.len() {
        return None;
    }
    let d = conv_decode(&bits[pos + FT_BITS..pos + FT_BITS + n], f.rank);
    let c: Vec<u8> = (0..f.container)
        .map(|i| d[8 * i..8 * i + 8].iter().fold(0u8, |v, &b| v << 1 | b))
        .collect();
    let crc = d[8 * f.container..]
        .iter()
        .fold(0u16, |v, &b| v << 1 | b as u16);
    if crc16(&c) != crc {
        return None;
    }
    let li = c[0] >> 6;
    let (p, single_bit) = payload_bytes(f.container, li)?;
    Some(Uplink {
        rank: f.rank,
        container: f.container,
        li,
        ft: f.ft,
        control: f.control,
        downlink_request: c[0] >> 5 & 1 != 0,
        rep: c[0] >> 4 & 1 != 0,
        single_bit,
        bit_value: single_bit && li & 1 != 0,
        mc: ((c[0] & 0x0F) as u32) << 8 | c[1] as u32,
        id: u32::from_le_bytes([c[2], c[3], c[4], c[5]]),
        payload: c[6..6 + p].to_vec(),
        auth: c[6 + p..].to_vec(),
        crc,
    })
}
