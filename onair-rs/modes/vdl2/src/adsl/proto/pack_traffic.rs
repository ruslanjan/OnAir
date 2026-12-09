// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

pub(super) fn get_bits(d: &[u8], off: usize, n: usize) -> u32 {
    let mut v = 0;
    for i in 0..n {
        let b = off + i;
        if d.get(b >> 3).is_some_and(|x| (x >> (b & 7)) & 1 != 0) {
            v |= 1 << i;
        }
    }
    v
}

pub(super) fn set_bits(d: &mut [u8], off: usize, n: usize, v: u32) {
    for i in 0..n {
        let b = off + i;
        if let Some(x) = d.get_mut(b >> 3) {
            *x = (*x & !(1 << (b & 7))) | ((((v >> i) & 1) as u8) << (b & 7));
        }
    }
}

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
pub(super) fn scramble(b: &mut [u8], encrypt: bool) {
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

pub(super) fn exp_encode_full(v: u32, n: u32) -> u32 {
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
