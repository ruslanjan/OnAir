// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// 250 bit message = 202 information bits + 48 bit BCH(250,202) (up to 6 errors), bits numbered from 1. Odd bits go through the I
// channel, even bits through the Q channel; each channel bit is 256 chips of a PRN sequence (inverted for a 1), 38 400 chips/s,
// O-QPSK (Q half a chip later). The preamble is 25 channel bits of 0 on both channels. The rotating field (bits 155-202) is only
// identified (bits 155-158).

use super::*;

pub(super) fn lfsr(init: u32, n: usize) -> Vec<u8> {
    let mut r = init;
    (0..n)
        .map(|_| {
            let o = (r & 1) as u8;
            let fb = (r ^ r >> 18) & 1;
            r = r >> 1 | fb << 22;
            o
        })
        .collect()
}

/// The 38 400 chips of one PRN segment (Table 2.2): chip 0 = +1, 1 = -1.
pub fn prn(q: bool, self_test: bool) -> Vec<u8> {
    const INIT: [[&str; 2]; 2] = [
        ["00000000000000000000001", "00110101100000111111100"],
        ["10100101100100111110000", "01111001110100100101000"],
    ];
    let s = INIT[self_test as usize][q as usize];
    let mut r = 0u32;
    for (i, c) in s.bytes().enumerate() {
        if c == b'1' {
            r |= 1 << (22 - i);
        }
    }
    lfsr(r, CHIPS)
}

impl Gf {
    pub(super) fn mul(&self, a: u16, b: u16) -> u16 {
        if a == 0 || b == 0 {
            0
        } else {
            self.ex[self.lg[a as usize] as usize + self.lg[b as usize] as usize]
        }
    }
    pub(super) fn inv(&self, a: u16) -> u16 {
        self.ex[255 - self.lg[a as usize] as usize]
    }
}

pub(super) fn poly_mul(a: u64, b: u64) -> u64 {
    let mut r = 0u64;
    for i in 0..64 {
        if b >> i & 1 != 0 {
            r ^= a << i;
        }
    }
    r
}

/// The generator polynomial g(X) as a 49 bit number (annex B.1).
pub fn generator() -> u64 {
    [0x11D, 0x177, 0x1F3, 0x169, 0x1BD, 0x1E7]
        .iter()
        .fold(1, |g, &p| poly_mul(g, p))
}

/// The 48 bit BCH check of the first 202 bits.
pub fn bch(info: &[u8]) -> u64 {
    let g = generator();
    let mask = (1u64 << 48) - 1;
    let mut reg = 0u64;
    for i in 0..INFO_BITS {
        let bit = info.get(i).map_or(0, |b| (b & 1) as u64);
        let fb = (reg >> 47 & 1) ^ bit;
        reg = (reg << 1) & mask;
        if fb != 0 {
            reg ^= g & mask;
        }
    }
    reg
}

/// Repairs up to 6 bit errors of the 250 bits in place: the bits repaired, None when it cannot.
pub fn correct(bits: &mut [u8]) -> Option<usize> {
    if bits.len() < MSG_BITS {
        return None;
    }
    let f = &*GF;
    let mut s = [0u16; 13];
    for p in 1..=MSG_BITS {
        if bits[p - 1] & 1 == 0 {
            continue;
        }
        let d = MSG_BITS - p;
        for (i, si) in s.iter_mut().enumerate().skip(1) {
            *si ^= f.ex[(i * d) % 255];
        }
    }
    if s[1..].iter().all(|&v| v == 0) {
        return Some(0);
    }
    let mut c = [0u16; 16];
    let mut b = [0u16; 16];
    c[0] = 1;
    b[0] = 1;
    let (mut l, mut m, mut bb) = (0usize, 1usize, 1u16);
    for n in 0..12 {
        let mut d = s[n + 1];
        for i in 1..=l {
            d ^= f.mul(c[i], s[n + 1 - i]);
        }
        if d == 0 {
            m += 1;
            continue;
        }
        let t = c;
        let coef = f.mul(d, f.inv(bb));
        for i in 0..16 {
            if i + m < 16 {
                c[i + m] ^= f.mul(coef, b[i]);
            }
        }
        if 2 * l <= n {
            l = n + 1 - l;
            b = t;
            bb = d;
            m = 1;
        } else {
            m += 1;
        }
    }
    if l > 6 {
        return None;
    }
    let mut found = [0usize; 8];
    let mut nf = 0;
    for d in 0..255usize {
        let mut v = 0u16;
        for (i, &ci) in c.iter().enumerate().take(l + 1) {
            if ci != 0 {
                v ^= f.ex[(f.lg[ci as usize] as usize + ((255 - d) % 255) * i) % 255];
            }
        }
        if v == 0 {
            if d >= MSG_BITS || nf >= 7 {
                return None;
            }
            found[nf] = d;
            nf += 1;
        }
    }
    if nf != l {
        return None;
    }
    for &d in &found[..nf] {
        bits[MSG_BITS - 1 - d] ^= 1;
    }
    Some(nf)
}

pub(super) fn field(b: &[u8], first: usize, n: usize) -> u64 {
    (0..n).fold(0, |v, i| v << 1 | (b[first - 1 + i] & 1) as u64)
}

pub(super) fn put(b: &mut [u8], first: usize, n: usize, v: u64) {
    for i in 0..n {
        b[first - 1 + i] = (v >> (n - 1 - i) & 1) as u8;
    }
}

pub(super) fn enc_pos(
    b: &mut [u8],
    first: usize,
    deg_bits: usize,
    v: f64,
    max_deg: f64,
    def: bool,
    latitude: bool,
) {
    if def {
        put(b, first, 1, 0);
        put(b, first + 1, deg_bits, (1 << deg_bits) - 1);
        put(
            b,
            first + 1 + deg_bits,
            15,
            if latitude { 0x03E0 } else { 0x7C1F },
        );
        return;
    }
    let a = v.abs().min(max_deg);
    let total = (a * 32768.0).round() as u64;
    put(b, first, 1, (v < 0.0) as u64);
    put(b, first + 1, deg_bits, total >> 15);
    put(b, first + 1 + deg_bits, 15, total & 0x7FFF);
}

pub(super) fn dec_pos(b: &[u8], first: usize, deg_bits: usize) -> f64 {
    let v =
        field(b, first + 1, deg_bits) as f64 + field(b, first + 1 + deg_bits, 15) as f64 / 32768.0;
    if b[first - 1] != 0 { -v } else { v }
}

impl Default for SgbSpec {
    fn default() -> Self {
        SgbSpec {
            tac: 230,
            serial: 573,
            mid: 201,
            homing: false,
            rls: false,
            test: false,
            has_pos: true,
            lat: 0.0,
            lon: 0.0,
            vessel_type: 0,
            vessel_id: 0,
            beacon_type: 1,
            cancel: false,
            rot_id: 0,
            rot_data: 0,
        }
    }
}

/// The 250 bits of a message.
pub fn encode(s: &SgbSpec) -> Vec<u8> {
    let mut b = vec![0u8; MSG_BITS];
    put(&mut b, 1, 16, s.tac as u64 & 0xFFFF);
    put(&mut b, 17, 14, s.serial as u64 & 0x3FFF);
    put(&mut b, 31, 10, s.mid as u64 & 0x3FF);
    put(&mut b, 41, 1, s.homing as u64);
    put(&mut b, 42, 1, s.rls as u64);
    put(&mut b, 43, 1, s.test as u64);
    enc_pos(&mut b, 44, 7, s.lat, 90.0, !s.has_pos, true);
    enc_pos(&mut b, 67, 8, s.lon, 180.0, !s.has_pos, false);
    put(&mut b, 91, 3, s.vessel_type as u64 & 7);
    put(&mut b, 94, 44, s.vessel_id & ((1 << 44) - 1));
    put(&mut b, 138, 3, s.beacon_type as u64 & 7);
    put(&mut b, 141, 14, if s.cancel { 0 } else { 0x3FFF });
    put(&mut b, 155, 4, s.rot_id as u64 & 15);
    put(&mut b, 159, 44, s.rot_data & ((1 << 44) - 1));
    let c = bch(&b[..INFO_BITS]);
    put(&mut b, 203, 48, c);
    b
}

/// The 23 hex ID (section 3.6).
pub fn hex_id(b: &[u8]) -> String {
    let mut h = vec![0u8; 92];
    h[0] = 1;
    h[1..11].copy_from_slice(&b[30..40]);
    h[11] = 1;
    h[12] = 0;
    h[13] = 1;
    h[14..44].copy_from_slice(&b[..30]);
    h[44] = b[42];
    h[45..48].copy_from_slice(&b[90..93]);
    h[48..92].copy_from_slice(&b[93..137]);
    bits_hex(&h, 0, 92)
}

/// Reads 250 corrected bits (spare bits all ones or all zeros, beacon type not spare).
pub fn decode(b: &[u8]) -> Option<Beacon> {
    if b.len() < MSG_BITS {
        return None;
    }
    let spare = field(b, 141, 14);
    if spare != 0x3FFF && spare != 0 {
        return None;
    }
    let ty = field(b, 138, 3) as usize;
    if ty > 3 {
        return None;
    }
    let mut r = Beacon {
        valid: true,
        second: true,
        long_msg: true,
        tac: field(b, 1, 16) as i32,
        serial: field(b, 17, 14) as i32,
        mid: field(b, 31, 10) as i32,
        homing: b[40] != 0,
        rls: b[41] != 0,
        test_proto: b[42] != 0,
        self_test: b[42] != 0,
        ..Beacon::default()
    };
    r.country = country_of_mid(r.mid).to_string();
    r.beacon_type = ["ELT", "EPIRB", "PLB", "ELT(DT)"][ty].into();
    r.proto_name = if spare == 0 {
        "Second generation (cancellation)"
    } else {
        "Second generation"
    }
    .into();
    r.hex_id = hex_id(b);
    r.id_text = format!("TAC {}, serial {}", r.tac, r.serial);
    let lat_bits = field(b, 44, 23);
    let lon_bits = field(b, 67, 24);
    let dflt = lat_bits == (0x7F << 15 | 0x3E0) && lon_bits == (0xFF << 15 | 0x7C1F);
    if !dflt {
        r.has_pos = true;
        r.fine = true;
        r.lat = dec_pos(b, 44, 7);
        r.lon = dec_pos(b, 67, 8);
        r.pos_precision_deg = 0.5 / 32768.0;
        if r.lat.abs() > 90.0 || r.lon.abs() > 180.0 {
            r.has_pos = false;
        }
    }
    r.rot_id = field(b, 155, 4) as i32;
    r.raw_hex = bits_hex(b, 0, MSG_BITS);
    Some(r)
}

/// Made-up second-generation test beacons.
pub fn test_beacons() -> Vec<SgbSpec> {
    vec![
        SgbSpec {
            tac: 4711,
            serial: 1234,
            mid: 277,
            beacon_type: 1,
            homing: true,
            lat: 55.7041,
            lon: 20.9873,
            rot_id: 0,
            rot_data: 0x1_2345_6789,
            ..SgbSpec::default()
        },
        SgbSpec {
            tac: 65535,
            serial: 16383,
            mid: 512,
            beacon_type: 2,
            lat: -41.2865,
            lon: -174.7762,
            rot_id: 1,
            ..SgbSpec::default()
        },
        SgbSpec {
            tac: 230,
            serial: 573,
            mid: 201,
            beacon_type: 0,
            has_pos: false,
            vessel_type: 3,
            vessel_id: 0x3_C644_4123,
            homing: true,
            rls: true,
            rot_id: 2,
            ..SgbSpec::default()
        },
        SgbSpec {
            tac: 100,
            serial: 7,
            mid: 366,
            beacon_type: 2,
            test: true,
            lat: 37.7749,
            lon: -122.4194,
            ..SgbSpec::default()
        },
    ]
}
