// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Smart-home bus protocols: KNX RF, DASH7, EnOcean ERP1 and HomeMatic BidCoS. Receive only, nothing is decrypted.
//!
//! KNX RF: wireless M-Bus format A framing (EN 13757-4, as rtl_433's m_bus.c mode S reads it; rtl_433 is GPL-2.0-or-later) with
//! the KNX values in the first block, S-mode PHY (32.768 kchip/s Manchester FSK). Block CRCs poly 0x3D65, inverted.
//!
//! DASH7: preamble, sync word 0xE6D0 (background) / 0x0B67 (foreground), PN9 whitening, CRC-16 CCITT init 0xFFFF. Layout from the
//! Sub-IoT stack (Apache-2.0, University of Antwerp / Aloxy: phy.c, dll.c, packet.c, d7anp.c, pn9.c, crc.c). The FEC-coded
//! channel is not decoded.
//!
//! EnOcean ERP1: the line layer is rtl_433's enocean_erp1.c (GPL-2.0-or-later): inverted, start chips 0x55 0x20 (11 bits), 12 chips
//! per byte, CRC-8 poly 0x07.
//!
//! HomeMatic BidCoS (eQ-3): sync 0xE9CA, length, obfuscated bytes, CRC-16 poly 0x8005 init 0xFFFF. Obfuscation as in culfw's
//! rf_asksin.c (GPL-2.0-or-later, a-culfw); flag bits and message types from FHEM's HMConfig.pm (GPL-2.0-or-later).
//! Port of core/src/ism/ism_dec_iot.cpp.

use super::bits::*;
use super::dec_energy::mbus_crc;
use super::proto::{Ctx, Out, Reading};

fn knx_addr(a: u32, group: bool) -> String {
    if group {
        format!("{}/{}/{}", (a >> 11) & 0x1F, (a >> 8) & 7, a & 0xFF)
    } else {
        format!("{}.{}.{}", (a >> 12) & 0xF, (a >> 8) & 0xF, a & 0xFF)
    }
}

/// KNX RF 1.1 (S-mode PHY).
pub fn knx_rf(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE_S: [u8; 3] = [0x54, 0x76, 0x96];
    if b.rows() < 1 {
        return;
    }
    let nb = b.n[0];
    if !(32 + 13 * 8..=64 + 256 * 8).contains(&nb) {
        return;
    }
    let mut off = b.search(0, 0, &PRE_S, 24);
    if off >= nb {
        return;
    }
    off += 24;
    let mut m = Bits::new();
    manchester(b, 0, off, &mut m, 800);
    let nbytes = m.n[0] / 8;
    if nbytes < 12 + 8 + 2 {
        return;
    }
    let mut inb = vec![0u8; nbytes];
    m.extract(0, 0, &mut inb, nbytes * 8);
    if inb[2] != 0xFF || inb[3] != 0x03 || !mbus_crc(&inb, 10) {
        return;
    }
    let l = inb[0] as usize;
    if l < 9 + 8 {
        return;
    }
    let ndata = l - 9;
    let blocks = ndata.div_ceil(16);
    if 12 + ndata + 2 * blocks > nbytes {
        return;
    }
    let mut d = Vec::new();
    for k in 0..blocks {
        let len = 16.min(ndata - k * 16);
        let p = &inb[12 + k * 18..];
        if !mbus_crc(p, len) {
            return;
        }
        d.extend_from_slice(&p[..len]);
    }
    let src = ((d[1] as u32) << 8) | d[2] as u32;
    let dst = ((d[3] as u32) << 8) | d[4] as u32;
    let group = d[5] & 0x80 != 0;
    let mut rd = Reading::new("KNX-RF", "Sensor", bytes_hex(&inb[4..10]), "CRC");
    rd.add_text("Source", knx_addr(src, false));
    rd.add_text(
        if group {
            "Group address"
        } else {
            "Destination"
        },
        knx_addr(dst, group),
    );
    rd.add("Hop count", ((d[5] >> 4) & 7) as f64, "", 0);
    rd.add("Length", (d[5] & 0x0F) as f64, "bytes", 0);
    rd.add_text("KNX control", hex_upper(d[0] as u64, 2));
    rd.add_text(
        "TPCI/APCI",
        format!("{}{}", hex_upper(d[6] as u64, 2), hex_upper(d[7] as u64, 2)),
    );
    if d.len() > 8 {
        rd.add_text("Data", bytes_hex(&d[8..]));
    }
    out.push(rd);
}

/// The PN9 whitening sequence (x^9 + x^5 + 1, all ones start), applied in place; it is its own inverse.
pub fn pn9(v: &mut [u8]) {
    let mut r: u16 = 0x1FF;
    for b in v.iter_mut() {
        *b ^= r as u8;
        for _ in 0..8 {
            r = (((((r & 0x20) >> 5) ^ r) << 8) | ((r >> 1) & 0xFF)) & 0x1FF;
        }
    }
}

fn d7_try(b: &Bits, out: &mut Out, rate: &str) -> bool {
    const SWS: [(u16, i32); 2] = [(0xE6D0, 0), (0x0B67, 1)];
    let nb = b.n[0];
    for &(w, cls) in &SWS {
        let pat = [(w >> 8) as u8, w as u8];
        let mut off = b.search(0, 0, &pat, 16);
        if off >= nb {
            continue;
        }
        off += 16;
        let avail = (nb - off) / 8;
        if avail < 6 {
            continue;
        }
        let mut d = vec![0u8; avail.min(262)];
        let n = d.len() * 8;
        b.extract(0, off, &mut d, n);
        pn9(&mut d);
        if cls == 0 {
            if crc16(&d[..4], 0x1021, 0xFFFF) != ((d[4] as u16) << 8 | d[5] as u16) {
                continue;
            }
            let mut rd = Reading::new(
                "DASH7-Background",
                "Sensor",
                format!(
                    "{}:{}",
                    hex_upper(d[0] as u64, 2),
                    hex_upper((d[1] & 0x3F) as u64, 2)
                ),
                "CRC",
            );
            rd.add_text("Rate", rate);
            rd.add_text("Subnet", hex_upper(d[0] as u64, 2));
            rd.add("Target ID type", (d[1] >> 6) as f64, "", 0);
            rd.add("Identifier tag", (d[1] & 0x3F) as f64, "", 0);
            rd.add(
                "ETA",
                (((d[2] as u32) << 8) | d[3] as u32) as f64,
                "ticks",
                0,
            );
            out.push(rd);
            return true;
        }
        let len = d[0] as usize;
        if len < 6 || len + 1 > d.len() {
            continue;
        }
        if crc16(&d[..len - 1], 0x1021, 0xFFFF) != ((d[len - 1] as u16) << 8 | d[len] as u16) {
            continue;
        }
        let mut i = 1;
        let subnet = d[i];
        let ctl = d[i + 1];
        i += 2;
        let id_type = ctl >> 6; // 0 NBID, 1 NOID, 2 UID, 3 VID
        let tn = match id_type {
            2 => 8,
            3 => 2,
            _ => 0,
        };
        if i + tn > len - 1 {
            continue;
        }
        let target = if tn != 0 {
            bytes_hex(&d[i..i + tn])
        } else {
            "broadcast".to_owned()
        };
        i += tn;
        let mut origin = String::new();
        let mut oclass = 0u8;
        let (mut have_origin, mut secured, mut nls) = (false, false, 0u8);
        if i < len - 1 {
            // network layer control: NLS method (bits 3-0), origin ID type (5-4), hop (6), origin void (7)
            let nc = d[i];
            i += 1;
            nls = nc & 0x0F;
            secured = nls != 0;
            if nc & 0x80 == 0 {
                let ot = (nc >> 4) & 3;
                let on = match ot {
                    2 => 8,
                    3 => 2,
                    0 => 1,
                    _ => 0,
                };
                if i + 1 + on < len {
                    oclass = d[i];
                    i += 1;
                    if on != 0 {
                        origin = bytes_hex(&d[i..i + on]);
                    }
                    i += on;
                    have_origin = true;
                }
            }
        }
        let id = if have_origin && !origin.is_empty() {
            origin
        } else {
            target.clone()
        };
        let mut rd = Reading::new("DASH7", "Sensor", id, "CRC");
        rd.add_text("Rate", rate);
        rd.add_text("Subnet", hex_upper(subnet as u64, 2));
        rd.add_text("Target", target);
        rd.add("EIRP", (ctl & 0x3F) as f64 - 32.0, "dBm", 0);
        if have_origin {
            rd.add_text("Origin access class", hex_upper(oclass as u64, 2));
        }
        if secured {
            rd.add("Security (NLS method)", nls as f64, "", 0);
        } else if i < len - 1 {
            rd.add_text("Payload", bytes_hex(&d[i..i + (len - 1 - i).min(24)]));
        }
        out.push(rd);
        return true;
    }
    false
}

fn dash7(b: &mut Bits, out: &mut Out, lo: bool) {
    if b.rows() < 1 || b.n[0] < 16 + 8 * 6 || b.n[0] > 16 + 8 * 270 {
        return;
    }
    let rate = if lo { "9.6 kbit/s" } else { "55.555 kbit/s" };
    if d7_try(b, out, rate) {
        return;
    }
    let mut c = b.clone();
    c.invert();
    d7_try(&c, out, rate);
}

pub fn dash7_hi(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    dash7(b, out, false)
}
pub fn dash7_lo(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    dash7(b, out, true)
}

fn eo_rorg(r: u8) -> &'static str {
    match r {
        0xF6 => "RPS",
        0xD5 => "1BS",
        0xA5 => "4BS",
        0xD2 => "VLD",
        0xD4 => "UTE",
        0xC5 => "SYS_EX",
        0xA6 => "ADT",
        0x30 => "SEC",
        _ => "",
    }
}

/// 12 chips to one byte: Some(true) more bytes follow, Some(false) the end, None not a valid group.
fn eo_byte(b: &Bits, pos: usize, out: &mut Vec<u8>) -> Option<bool> {
    if pos + 12 > b.n[0] {
        return None;
    }
    let c = |i: usize| b.bit(0, pos + i);
    if c(2) == c(3) || c(6) == c(7) {
        return None;
    }
    let v = (c(0) << 7)
        | (c(1) << 6)
        | (c(2) << 5)
        | (c(4) << 4)
        | (c(5) << 3)
        | (c(6) << 2)
        | (c(8) << 1)
        | c(9);
    out.push(v);
    Some(c(10) == 0 && c(11) == 1)
}

/// enocean_erp1.c: EnOcean ERP1 (868.3 MHz ASK, 125 kbit/s).
pub fn enocean(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 2] = [0x55, 0x20];
    if b.rows() != 1 || b.n[0] < 11 + 12 * 8 {
        return;
    }
    let mut c = b.clone();
    c.invert();
    let mut pos = c.search(0, 0, &PRE, 11);
    if pos >= c.n[0] {
        return;
    }
    pos += 11;
    let mut t = Vec::new();
    loop {
        let r = eo_byte(&c, pos, &mut t);
        pos += 12;
        if r != Some(true) || t.len() >= 40 {
            break;
        }
    }
    let n = t.len();
    if n < 8 || crc8(&t[..n - 1], 0x07, 0) != t[n - 1] {
        return;
    }
    let (rorg, st) = (t[0], t[n - 2]);
    let d = &t[1..n - 6];
    let dn = d.len();
    let mut rd = Reading::new("EnOcean-ERP1", "Sensor", bytes_hex(&t[n - 6..n - 2]), "CRC");
    let rn = eo_rorg(rorg);
    rd.add_text(
        "RORG",
        if rn.is_empty() {
            hex_upper(rorg as u64, 2)
        } else {
            format!("{rn} ({})", hex_upper(rorg as u64, 2))
        },
    );
    rd.add("Repeaters", (st & 0x0F) as f64, "", 0);
    rd.add_text("Status", hex_upper(st as u64, 2));
    let bow = |x: u8| if x & 0x10 != 0 { "pressed" } else { "released" };
    if rorg == 0xF6 && dn == 1 {
        if st & 0x10 != 0 {
            rd.add("Rocker 1", ((d[0] >> 5) & 7) as f64, "", 0);
            rd.add_text("Energy bow", bow(d[0]));
            if d[0] & 1 != 0 {
                rd.add("Rocker 2", ((d[0] >> 1) & 7) as f64, "", 0);
            }
        } else {
            rd.add("Buttons pressed", ((d[0] >> 5) & 7) as f64, "", 0);
            rd.add_text("Energy bow", bow(d[0]));
        }
    } else if rorg == 0xD5 && dn == 1 {
        if d[0] & 8 == 0 {
            rd.add_text("Teach-in", "1BS");
        } else {
            rd.add_text("Contact", if d[0] & 1 != 0 { "closed" } else { "open" });
        }
    } else if rorg == 0xA5 && dn == 4 {
        if d[3] & 8 == 0 {
            rd.add_text("Teach-in", "4BS");
            if d[3] & 0x80 != 0 {
                rd.add_text(
                    "EEP",
                    format!(
                        "A5-{}-{}",
                        hex_upper((d[0] >> 2) as u64, 2),
                        hex_upper((((d[0] & 3) << 5) | (d[1] >> 3)) as u64, 2)
                    ),
                );
                rd.add(
                    "Manufacturer",
                    ((((d[1] & 7) as u32) << 8) | d[2] as u32) as f64,
                    "",
                    0,
                );
            }
        } else {
            rd.add_text("Data", bytes_hex(d));
        }
    } else if dn != 0 {
        rd.add_text("Data", bytes_hex(&d[..dn.min(24)]));
    }
    out.push(rd);
}

fn hm_type(t: u8) -> &'static str {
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

fn hm_flags(f: u8) -> String {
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

fn hm_try(b: &Bits, out: &mut Out) -> bool {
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
