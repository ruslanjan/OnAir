// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HomeMatic BidCoS: obfuscation as in culfw's rf_asksin.c (GPL-2.0-or-later, a-culfw); flag bits and message types from
// FHEM's HMConfig.pm (GPL-2.0-or-later). Port of core/src/ism/ism_dec_iot.cpp.

//! HomeMatic BidCoS (eQ-3): sync 0xE9CA, length, obfuscated bytes, CRC-16 poly 0x8005 init 0xFFFF.

use super::*;

pub(super) fn hm_type(t: u8) -> &'static str {
    match t {
        0x00 => "Device info",
        0x01 => "Config",
        0x02 => "Ack",
        0x03 => "AES reply",
        0x04 => "AES key",
        0x10 => "Info",
        0x11 => "Set",
        0x12 => "Have data",
        0x3E => "Switch",
        0x3F => "Time stamp",
        0x40 => "Remote event",
        0x41 => "Sensor event",
        0x42 => "Switch level",
        0x53 => "Sensor data",
        0x54 => "Gas event",
        0x58 => "Climate event",
        0x59 => "Set team temperature",
        0x5A => "Thermostat control",
        0x5E | 0x5F => "Power event",
        0x70 => "Weather event",
        _ => "",
    }
}

pub(super) fn hm_flags(f: u8) -> String {
    const N: [&str; 8] = [
        "WAKEUP", "WAKEMEUP", "BCAST", "BIT3", "BURST", "BIDI", "RPTED", "RPTEN",
    ];
    let s: Vec<&str> = (0..8).filter(|i| (f >> i) & 1 != 0).map(|i| N[i]).collect();
    if s.is_empty() {
        "none".to_owned()
    } else {
        s.join(" ")
    }
}

/// The BidCoS obfuscation of culfw's rf_asksin.c, forward (for the generator): plain `m` (m[0] = len) to the bytes as sent.
pub fn hm_scramble(m: &[u8]) -> Vec<u8> {
    let len = m.len() - 1;
    let mut e = vec![0u8; m.len()];
    e[0] = m[0];
    e[1] = !(m[1] ^ 0x89);
    for l in 2..len {
        e[l] = e[l - 1].wrapping_add(0xDC) ^ m[l];
    }
    e[len] = m[len] ^ m[2];
    e
}

pub(super) fn hm_try(b: &Bits, out: &mut Out) -> bool {
    const SYNC: [u8; 2] = [0xE9, 0xCA];
    let nb = b.n[0];
    let mut off = b.search(0, 0, &SYNC, 16);
    if off + 16 + 8 >= nb {
        return false;
    }
    off += 16;
    let mut lb = [0u8];
    b.extract(0, off, &mut lb, 8);
    let len = lb[0] as usize;
    if !(9..=64).contains(&len) || off + (1 + len + 2) * 8 > nb {
        return false;
    }
    let mut e = vec![0u8; 1 + len + 2];
    let n = e.len() * 8;
    b.extract(0, off, &mut e, n);
    if crc16(&e[..1 + len], 0x8005, 0xFFFF) != ((e[1 + len] as u16) << 8 | e[2 + len] as u16) {
        return false;
    }
    let mut m = vec![0u8; 1 + len];
    m[0] = len as u8;
    m[1] = !e[1] ^ 0x89;
    for l in 2..len {
        m[l] = e[l - 1].wrapping_add(0xDC) ^ e[l];
    }
    m[len] = e[len] ^ m[2];
    // m[1] counter, m[2] flags, m[3] type, m[4..7] source, m[7..10] destination, m[10..] payload
    let p = &m[10..];
    let pn = p.len();
    let mut rd = Reading::new("HomeMatic-BidCoS", "Sensor", bytes_hex(&m[4..7]), "CRC");
    rd.add_text("Destination", bytes_hex(&m[7..10]));
    rd.add("Message counter", m[1] as f64, "", 0);
    rd.add_text("Flags", hm_flags(m[2]));
    let ty = hm_type(m[3]);
    rd.add_text(
        "Type",
        if ty.is_empty() {
            hex_upper(m[3] as u64, 2)
        } else {
            ty.to_owned()
        },
    );
    if m[3] == 0x70 && pn >= 3 {
        let t = ((p[0] as u32) << 8) | p[1] as u32;
        let sign = if t & 0x4000 != 0 { -1.0 } else { 1.0 };
        rd.add("Temperature", (t & 0x3FFF) as f64 / 10.0 * sign, "C", 1);
        rd.add("Humidity", p[2] as f64, "%", 0);
    } else if (m[3] == 0x40 || m[3] == 0x41) && pn >= 2 {
        rd.add("Button", (p[0] & 0x3F) as f64, "", 0);
        rd.add_text("Press", if p[0] & 0x40 != 0 { "long" } else { "short" });
        rd.battery = i32::from(p[0] & 0x80 == 0);
        rd.add(
            if m[3] == 0x40 { "Counter" } else { "Number" },
            p[1] as f64,
            "",
            0,
        );
        if m[3] == 0x41 && pn >= 3 {
            rd.add("Value", p[2] as f64, "", 0);
        }
    } else if m[3] == 0x02 && pn >= 5 && p[0] == 0x01 {
        rd.add("Channel", p[1] as f64, "", 0);
        rd.add("Status", p[2] as f64, "", 0);
        rd.battery = i32::from(p[3] & 0x80 == 0);
        rd.add("RSSI", -(p[4] as f64), "dBm", 0);
    } else if m[3] == 0x10 && pn >= 5 && p[0] == 0x06 {
        rd.add("Channel", p[1] as f64, "", 0);
        rd.add("Status", p[2] as f64, "", 0);
        rd.add("RSSI", -(p[4] as f64), "dBm", 0);
    } else if m[3] == 0x3E && pn >= 6 {
        rd.add_text("Peer", bytes_hex(&p[..3]));
        rd.add("Channel", p[4] as f64, "", 0);
        rd.add("Counter", p[5] as f64, "", 0);
    } else if pn != 0 {
        rd.add_text("Payload", bytes_hex(&p[..pn.min(24)]));
    }
    out.push(rd);
    true
}

/// HomeMatic BidCoS: either tone can be the mark.
pub fn homematic(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.rows() < 1 || b.n[0] < 16 + 8 * 12 || b.n[0] > 8 * 90 + 128 {
        return;
    }
    if hm_try(b, out) {
        return;
    }
    let mut c = b.clone();
    c.invert();
    hm_try(&c, out);
}
