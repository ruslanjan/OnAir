// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Orbcomm subscriber downlink format (137.2 - 137.8 MHz), shared by the receiver, the test transmitter and the tests
//! (port of `core/include/dect2/orbcomm/orbcomm.h`).
//!
//! 4800 bit/s SDPSK (each bit turns the phase by +90 degrees for a one, -90 degrees for a zero), root raised cosine
//! (roll-off 0.4). The bits of a byte go least significant first. A frame is one second: 600 bytes = 50 packets of
//! 12 bytes; the first packet of a frame is the sync packet (65 A8 F9, then the satellite ID). Every packet ends in a
//! Fletcher checksum: both running sums over all 12 bytes are zero (mod 256). The packet type is the first byte. The
//! layout follows the public descriptions of the Orbcomm downlink (receiver write-ups by the amateur community); the
//! field details of the ephemeris and orbital element packets are this decoder's own reading.
//!
//! ```text
//!   0x65 sync         65 A8 F9 | sat ID | frame number | 5 spare | checksum
//!   0x1A message      1A | message ID | part (bit 7: last) | 7 characters | checksum
//!   0x1B uplink       1B | count | 4 x uint16 channel number (148.000 MHz + n x 2.5 kHz) | checksum
//!   0x1C downlink     1C | count | 4 x uint16 channel number (137.000 MHz + n x 2.5 kHz) | checksum
//!   0x1D network      1D | gateway | status flags | 7 spare | checksum
//!   0x1E fill         1E | 9 bytes | checksum
//!   0x1F ephemeris    1F | 72 bits: x, y, z (20 bit signed, 1/64 km, earth fixed), seconds of the hour (12 bit) | checksum
//!   0x22 elements     22 | sat ID | inclination, RAAN, argument of latitude (0.01 degree), period (0.01 min) | checksum
//! ```

pub mod rx;
#[cfg(test)]
mod tests;
pub mod tx;

pub const SYMBOL_RATE: f64 = 4800.0;
pub const ROLL_OFF: f64 = 0.4;
pub const PKT_BYTES: usize = 12;
pub const FRAME_PKTS: usize = 50;
pub const SYNC: [u8; 3] = [0x65, 0xA8, 0xF9];
pub const RASTER_BASE_HZ: f64 = 137.0e6;
pub const RASTER_HZ: f64 = 12.5e3;
const EPH_LSB_KM: f64 = 1.0 / 64.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PktType {
    Sync = 0,
    Message,
    Uplink,
    Downlink,
    Ephemeris,
    Elements,
    Network,
    Fill,
    Other,
}
pub const TYPE_SLOTS: usize = 9;

pub fn type_of(code: u8) -> PktType {
    match code {
        0x65 => PktType::Sync,
        0x1A => PktType::Message,
        0x1B => PktType::Uplink,
        0x1C => PktType::Downlink,
        0x1F => PktType::Ephemeris,
        0x22 => PktType::Elements,
        0x1D => PktType::Network,
        0x1E => PktType::Fill,
        _ => PktType::Other,
    }
}

pub fn type_label(t: PktType) -> &'static str {
    [
        "sync",
        "message",
        "uplink",
        "downlink",
        "ephemeris",
        "elements",
        "network",
        "fill",
        "other",
    ][t as usize]
}

/// Fletcher-16 over the whole packet: a good packet leaves both sums at zero.
pub fn fletcher_ok(p: &[u8]) -> bool {
    let (mut a, mut b) = (0u32, 0u32);
    for &v in p {
        a = (a + u32::from(v)) & 255;
        b = (b + a) & 255;
    }
    a == 0 && b == 0
}

/// Sets the last two bytes so that [`fletcher_ok`] holds.
pub fn fletcher_set(p: &mut [u8]) {
    let n = p.len();
    if n < 2 {
        return;
    }
    let (mut a, mut b) = (0u32, 0u32);
    for &v in &p[..n - 2] {
        a = (a + u32::from(v)) & 255;
        b = (b + a) & 255;
    }
    p[n - 2] = ((512 - ((a + b) & 255)) & 255) as u8;
    p[n - 1] = b as u8;
}

pub fn u16_at(p: &[u8], i: usize) -> u16 {
    u16::from(p[i]) | (u16::from(p[i + 1]) << 8)
}
pub fn put_u16(p: &mut [u8], i: usize, v: u32) {
    p[i] = v as u8;
    p[i + 1] = (v >> 8) as u8;
}

/// Ephemeris: bytes 1..9 hold 72 bits, least significant bit first.
pub fn pack_ephemeris(p: &mut [u8; PKT_BYTES], x_km: f64, y_km: f64, z_km: f64, sec_of_hour: u32) {
    let mut bits: u128 = 0;
    let enc = |km: f64| -> u128 {
        let v = (km / EPH_LSB_KM)
            .round()
            .clamp(-(1 << 19) as f64, ((1 << 19) - 1) as f64) as i64;
        (v as u128) & 0xFFFFF
    };
    bits |= enc(x_km);
    bits |= enc(y_km) << 20;
    bits |= enc(z_km) << 40;
    bits |= u128::from(sec_of_hour & 4095) << 60;
    for i in 0..9 {
        p[1 + i] = (bits >> (8 * i)) as u8;
    }
}

pub fn unpack_ephemeris(p: &[u8]) -> (f64, f64, f64, u32) {
    let mut bits: u128 = 0;
    for i in 0..9 {
        bits |= u128::from(p[1 + i]) << (8 * i);
    }
    let get = |pos: u32, n: u32| ((bits >> pos) & ((1u128 << n) - 1)) as u32;
    let dec = |v: u32| f64::from(((v << 12) as i32) >> 12) * EPH_LSB_KM;
    (
        dec(get(0, 20)),
        dec(get(20, 20)),
        dec(get(40, 20)),
        get(60, 12),
    )
}

/// Earth fixed (km) to WGS84 latitude, longitude (degrees) and height (km).
pub fn ecef_to_geo(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let a = 6378.137;
    let f = 1.0 / 298.257_223_563;
    let e2 = f * (2.0 - f);
    let p = x.hypot(y);
    let lon = y.atan2(x).to_degrees();
    let mut phi = z.atan2(p * (1.0 - e2));
    let mut h = 0.0;
    for _ in 0..6 {
        let s = phi.sin();
        let n = a / (1.0 - e2 * s * s).sqrt();
        h = p / phi.cos() - n;
        phi = z.atan2(p * (1.0 - e2 * n / (n + h)));
    }
    (phi.to_degrees(), lon, h)
}

/// The nearest downlink raster channel of an absolute frequency.
pub fn raster_hz(hz: f64) -> f64 {
    RASTER_BASE_HZ + ((hz - RASTER_BASE_HZ) / RASTER_HZ).round() * RASTER_HZ
}

fn printable(p: &[u8]) -> String {
    p.iter()
        .map(|&c| {
            if (32..127).contains(&c) {
                c as char
            } else {
                '.'
            }
        })
        .collect()
}

/// One line about a packet, for the packet log.
pub fn describe(p: &[u8; PKT_BYTES]) -> String {
    match type_of(p[0]) {
        PktType::Sync => format!("sync  satellite {}  frame {}", p[3], p[4]),
        PktType::Message => format!(
            "message {} part {}{}  \"{}\"",
            p[1],
            p[2] & 0x7F,
            if p[2] & 0x80 != 0 { " (last)" } else { "" },
            printable(&p[3..10])
        ),
        t @ (PktType::Uplink | PktType::Downlink) => {
            let up = t == PktType::Uplink;
            let mut s = format!("{} channels:", if up { "uplink" } else { "downlink" });
            for i in 0..usize::from(p[1]).min(4) {
                s += &format!(
                    " {:.4}",
                    if up { 148.0 } else { 137.0 } + f64::from(u16_at(p, 2 + 2 * i)) * 0.0025
                );
            }
            s + " MHz"
        }
        PktType::Ephemeris => {
            let (x, y, z, s) = unpack_ephemeris(p);
            let (la, lo, h) = ecef_to_geo(x, y, z);
            format!("ephemeris  {la:.2} {lo:.2}  {h:.0} km  (x {x:.0} y {y:.0} z {z:.0} km, {s} s)")
        }
        PktType::Elements => format!(
            "elements  satellite {}  incl {:.2}  RAAN {:.2}  arg lat {:.2}  period {:.2} min",
            p[1],
            f64::from(u16_at(p, 2)) / 100.0,
            f64::from(u16_at(p, 4)) / 100.0,
            f64::from(u16_at(p, 6)) / 100.0,
            f64::from(u16_at(p, 8)) / 100.0
        ),
        PktType::Network => format!("network control  gateway {}  status {:02X}", p[1], p[2]),
        PktType::Fill => "fill".into(),
        PktType::Other => {
            let b: Vec<String> = p[..10].iter().map(|v| format!("{v:02X}")).collect();
            format!("type {}", b.join(" "))
        }
    }
}
