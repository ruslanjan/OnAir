// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A burst is 24 sync bits (15 bit-sync ones, 9 frame-sync bits) and a 112 bit (short) or 144 bit (long) message. Bits are numbered
// from 1 as in the specification; the arrays hold bit n at index n-1. Bits 25-85 are protected by the 21 bit BCH(82,61) check in
// 86-106; a long message has a second field of bits 107-132 with the 12 bit BCH(38,26) check in 133-144.

use super::*;

/// Bits first..=last (1-based, MSB first); bits past the end read 0.
pub fn get(b: &[u8], first: usize, last: usize) -> u64 {
    let mut v = 0u64;
    for i in first..=last {
        v = v << 1 | b.get(i - 1).map_or(0, |x| (x & 1) as u64);
    }
    v
}

pub fn put(b: &mut [u8], first: usize, last: usize, mut v: u64) {
    for i in (first..=last).rev() {
        if let Some(x) = b.get_mut(i - 1) {
            *x = (v & 1) as u8;
        }
        v >>= 1;
    }
}

/// Remainder of bits first..=last divided by the generator of `degree`.
pub fn bch_remainder(bits: &[u8], first: usize, last: usize, poly: u32, degree: u32) -> u32 {
    let mut rem = 0u32;
    for i in first..=last {
        rem = rem << 1 | bits.get(i - 1).map_or(0, |x| (x & 1) as u32);
        if rem >> degree & 1 != 0 {
            rem ^= poly;
        }
    }
    rem & ((1u32 << degree) - 1)
}

impl Bch {
    pub(super) fn new(poly: u32, deg: u32, n: usize, t: usize) -> Self {
        let single: Vec<u32> = (0..n)
            .map(|j| {
                let mut w = vec![0u8; n];
                w[j] = 1;
                bch_remainder(&w, 1, n, poly, deg)
            })
            .collect();
        let mut tab = HashMap::new();
        for a in 0..n {
            tab.insert(single[a], 1 << 24 | a as u32);
            if t < 2 {
                continue;
            }
            for b in a + 1..n {
                let s2 = single[a] ^ single[b];
                tab.entry(s2)
                    .or_insert(2 << 24 | a as u32 | (b as u32) << 8);
                if t < 3 {
                    continue;
                }
                for (c, sc) in single.iter().enumerate().skip(b + 1) {
                    tab.entry(s2 ^ sc)
                        .or_insert(3 << 24 | a as u32 | (b as u32) << 8 | (c as u32) << 16);
                }
            }
        }
        Bch { poly, deg, n, tab }
    }
    /// Repairs the code word bits first .. first+n-1: the bits repaired, None when it cannot.
    pub(super) fn correct(&self, bits: &mut [u8], first: usize) -> Option<usize> {
        if bits.len() < first - 1 + self.n {
            return None;
        }
        let s = bch_remainder(bits, first, first + self.n - 1, self.poly, self.deg);
        if s == 0 {
            return Some(0);
        }
        let e = *self.tab.get(&s)?;
        let cnt = (e >> 24) as usize;
        for k in 0..cnt {
            let p = (e >> (8 * k) & 0xFF) as usize;
            bits[first - 1 + p] ^= 1;
        }
        Some(cnt)
    }
}

/// Only the BCH-1 repair (bits 25-106 in place): the bits repaired, None when the word cannot be repaired.
pub fn bch1_correct(bits: &mut [u8]) -> Option<usize> {
    if bits.len() < SHORT_BITS {
        return None;
    }
    BCH1.correct(bits, 25)
}

/// The country of a maritime identification digit set, "" when unknown.
pub fn country_of_mid(mid: i32) -> &'static str {
    MID.iter()
        .find(|(a, b, _)| mid >= *a as i32 && mid <= *b as i32)
        .map_or("", |r| r.2)
}

pub(super) fn standard_location(code: u64) -> bool {
    matches!(code, 2..=7 | 12 | 14)
}

/// Text packed as the 6 bit modified Baudot of the user protocols (n characters).
pub fn baudot_pack(s: &str, n: usize) -> u64 {
    let chars: Vec<char> = s.chars().map(|c| c.to_ascii_uppercase()).collect();
    let mut v = 0u64;
    for i in 0..n {
        let c = chars.get(i).copied().unwrap_or(' ');
        let code = BAUDOT.iter().find(|e| e.0 == c).map_or(0x24, |e| e.1);
        v = v << 6 | code as u64;
    }
    v
}

pub fn baudot_unpack(v: u64, n: usize) -> String {
    (0..n)
        .rev()
        .map(|i| {
            let code = (v >> (6 * i) & 0x3F) as u8;
            BAUDOT.iter().find(|e| e.1 == code).map_or('?', |e| e.0)
        })
        .collect()
}

/// The 5 bit shortened Baudot of the aircraft operator designator (letters only, the leading 1 dropped).
pub fn baudot5_unpack(v: u64, n: usize) -> String {
    (0..n)
        .rev()
        .map(|i| {
            let code = 0x20 | (v >> (5 * i) & 0x1F) as u8;
            BAUDOT
                .iter()
                .find(|e| e.1 == code && e.0.is_ascii_uppercase())
                .map_or('?', |e| e.0)
        })
        .collect()
}

/// The protocol name and the beacon type of a protocol code.
pub fn protocol_name(user: bool, code: u64) -> (String, &'static str) {
    let (n, t): (String, &str) = if user {
        match code {
            0 => ("Orbitography".into(), "Test"),
            1 => ("Aviation user".into(), "ELT"),
            2 => ("Maritime user".into(), "EPIRB"),
            3 => ("Serial user".into(), "?"),
            4 => ("National user".into(), "?"),
            6 => ("Radio call sign user".into(), "EPIRB"),
            7 => ("Test user".into(), "Test"),
            _ => (format!("User protocol {code}"), "?"),
        }
    } else {
        match code {
            2 => ("EPIRB, MMSI and location".into(), "EPIRB"),
            3 => ("ELT, aircraft address and location".into(), "ELT"),
            4 => ("ELT, serial and location".into(), "ELT"),
            5 => ("ELT, aircraft operator and location".into(), "ELT"),
            6 => ("EPIRB, serial and location".into(), "EPIRB"),
            7 => ("PLB, serial and location".into(), "PLB"),
            8 => ("ELT, national location".into(), "ELT"),
            9 => ("ELT-DT location".into(), "ELT-DT"),
            10 => ("EPIRB, national location".into(), "EPIRB"),
            11 => ("PLB, national location".into(), "PLB"),
            12 => ("Ship security (SSAS)".into(), "Ship security"),
            14 => ("Location test".into(), "Test"),
            15 => ("National location test".into(), "Test"),
            _ => (format!("Location protocol {code}"), "?"),
        }
    };
    (n, t)
}

/// The sync bits 1-24 as the specification gives them.
pub fn sync_bits(self_test: bool) -> Vec<u8> {
    let mut b = vec![1u8; SYNC_BITS];
    put(
        &mut b,
        16,
        24,
        if self_test {
            FRAME_SYNC_TEST
        } else {
            FRAME_SYNC_NORMAL
        },
    );
    b
}

/// Checks and (up to 3 / 2 bit errors) repairs bits in place, then reads the message. The sync bits are not checked here.
pub fn decode(bits: &mut [u8]) -> Option<Beacon> {
    if bits.len() < SHORT_BITS {
        return None;
    }
    let c1 = BCH1.correct(bits, 25)?;
    let mut o = Beacon {
        corrected: c1 as i32,
        valid: true,
        long_msg: bits[24] != 0,
        ..Beacon::default()
    };
    if o.long_msg && bits.len() < LONG_BITS {
        return None;
    }
    o.self_test = get(bits, 16, 24) == FRAME_SYNC_TEST;
    o.user_proto = bits[25] != 0;
    o.mid = get(bits, 27, 36) as i32;
    o.country = country_of_mid(o.mid).to_string();
    {
        // the 15 hex ID: bits 26-85, with the position of a standard location protocol at its default value (C/S T.001 3.3)
        let mut id = bits[..85].to_vec();
        let pc = get(bits, 37, 40);
        if !o.user_proto && standard_location(pc) {
            put(&mut id, 65, 85, 0);
            put(&mut id, 66, 74, 511);
            put(&mut id, 76, 85, 1023);
        } else if !o.user_proto && pc == 9 {
            // ELT-DT: the PDF-1 position is not part of the identity
            put(&mut id, 67, 85, 0);
            put(&mut id, 68, 75, 255);
            put(&mut id, 77, 85, 511);
        }
        o.hex_id = bits_hex(&id, 25, 60);
    }
    {
        // the 121.5 MHz homing flag (C/S T.001 A3.3.2.2)
        let pc = if o.user_proto {
            get(bits, 37, 39)
        } else {
            get(bits, 37, 40)
        };
        if o.user_proto {
            o.homing = pc != 0 && get(bits, 84, 85) == 1;
        } else if pc == 13 {
            o.homing = o.long_msg && bits[107] != 0;
        } else if pc != 9 {
            o.homing = o.long_msg && bits[111] != 0;
        }
    }
    if o.long_msg {
        o.bch2_present = true;
        let c2 = BCH2.correct(bits, 107);
        o.bch2_ok = c2.is_some();
        if let Some(c) = c2 {
            o.corrected += c as i32;
        }
    }
    if o.user_proto {
        o.proto_code = get(bits, 37, 39) as i32;
        let (n, t) = protocol_name(true, o.proto_code as u64);
        o.proto_name = n;
        o.beacon_type = t.into();
        o.id_text = match o.proto_code {
            1 => format!("aircraft marking {}", baudot_unpack(get(bits, 40, 81), 7)),
            2 => format!(
                "call sign / MMSI digits {}, beacon {}",
                baudot_unpack(get(bits, 40, 75), 6),
                baudot_unpack(get(bits, 76, 81), 1)
            ),
            3 => {
                let ty = get(bits, 40, 42);
                o.beacon_type = match ty {
                    0 | 1 | 3 => "ELT",
                    2 | 4 => "EPIRB",
                    6 => "PLB",
                    _ => "?",
                }
                .into();
                let tn = match ty {
                    0 => "ELT",
                    1 => "ELT (aircraft operator)",
                    3 => "ELT (24-bit address)",
                    2 => "float-free EPIRB",
                    4 => "EPIRB (not float-free)",
                    6 => "PLB",
                    _ => "type unknown",
                };
                format!("{tn}, serial field {}", bits_hex(bits, 43, 30))
            }
            _ => format!("identification field {}", bits_hex(bits, 39, 46)),
        };
        return Some(o);
    }
    o.proto_code = get(bits, 37, 40) as i32;
    let (n, t) = protocol_name(false, o.proto_code as u64);
    o.proto_name = n;
    o.beacon_type = t.into();
    match o.proto_code {
        2 => {
            o.id_text = format!(
                "MMSI {:03}{:06}, beacon {}",
                o.mid,
                get(bits, 41, 60),
                get(bits, 61, 64)
            );
        }
        4 | 6 | 7 => {
            o.id_text = format!(
                "certificate {}, serial {}",
                get(bits, 41, 50),
                get(bits, 51, 64)
            );
        }
        5 => {
            o.id_text = format!(
                "operator {}, serial {}",
                baudot5_unpack(get(bits, 41, 55), 3),
                get(bits, 56, 64)
            );
        }
        3 => o.id_text = format!("aircraft address {:06X}", get(bits, 41, 64)),
        9 => {
            decode_elt_dt(bits, &mut o);
            return Some(o);
        }
        _ => o.id_text = format!("identification field {}", bits_hex(bits, 40, 24)),
    }
    if standard_location(o.proto_code as u64) {
        let lat_u = get(bits, 66, 74);
        let lon_u = get(bits, 76, 85);
        if lat_u <= 360 && lon_u <= 720 {
            o.has_pos = true;
            o.lat = if bits[64] != 0 { -1.0 } else { 1.0 } * lat_u as f64 * 0.25;
            o.lon = if bits[74] != 0 { -1.0 } else { 1.0 } * lon_u as f64 * 0.25;
            o.pos_precision_deg = 0.125;
            if o.long_msg && o.bch2_ok {
                // A3.3.5.4: bit 113 sign, 114-118 minutes, 119-122 seconds in 4 s steps (1111 default); 123-132 the same for longitude
                let (lm, ls) = (get(bits, 114, 118), get(bits, 119, 122));
                let (om, os) = (get(bits, 124, 128), get(bits, 129, 132));
                if lm <= 30 && ls <= 14 && om <= 30 && os <= 14 {
                    let dl = lm as f64 / 60.0 + ls as f64 * 4.0 / 3600.0;
                    let dn = om as f64 / 60.0 + os as f64 * 4.0 / 3600.0;
                    o.lat += if bits[112] != 0 { dl } else { -dl };
                    o.lon += if bits[122] != 0 { dn } else { -dn };
                    o.fine = true;
                    o.pos_precision_deg = 2.0 / 3600.0;
                }
            }
        }
    }
    Some(o)
}
