// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Written from rtl_433 (GPL-2.0-or-later) src/devices/: bresser_5in1.c, bresser_6in1.c, bresser_7in1.c, tpms_toyota.c,
// tpms_pmv107j.c, tpms_citroen.c, tpms_renault.c, tpms_ford.c, tpms_hyundai_vdo.c, tpms_abarth124.c.
// Port of core/src/ism/ism_dec_tpms.cpp.

//! Tyre pressure sensors: Toyota, PMV-107J, Citroen, Renault, Ford, Hyundai VDO and Abarth.

use super::*;

/// tpms_toyota.c: Toyota / Pacific PMV-C210 (FSK, differential Manchester, CRC-8 poly 0x07 init 0x80, inverted pressure copy).
pub fn toyota(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 2] = [0xa9, 0xe0];
    let mut pos = 0;
    loop {
        pos = b.search(0, pos, &PRE, 12);
        if pos + 156 > b.n[0] {
            return;
        }
        let mut pk = Bits::new();
        let sp = diff_manchester(b, 0, pos + 11, &mut pk, 80);
        let start = pos + 11;
        pos += 2;
        if sp < start || sp - start < 144 {
            continue;
        }
        let m = pk.row(0);
        if crc8(&m[..8], 0x07, 0x80) != m[8] {
            continue;
        }
        let p1 = (((m[4] & 0x7f) as u32) << 1) | (m[5] >> 7) as u32;
        let t = (((m[5] & 0x7f) as u32) << 1) | (m[6] >> 7) as u32;
        let p2 = (m[7] ^ 0xff) as u32;
        if p1 != p2 {
            continue;
        }
        let id = ((m[0] as u64) << 24) | ((m[1] as u64) << 16) | ((m[2] as u64) << 8) | m[3] as u64;
        let mut rd = Reading::new("Toyota", "TPMS", hex_lower(id, 8), "CRC");
        rd.add("Pressure", p1 as f64 * 0.25 - 7.0, "PSI", 2);
        rd.add("Temperature", t as f64 - 40.0, "C", 0);
        rd.add("Status", ((m[4] & 0x80) | (m[6] & 0x7f)) as f64, "", 0);
        out.push(rd);
        return;
    }
}

/// tpms_pmv107j.c: Pacific PMV-107J (Toyota, 315 MHz; FSK differential Manchester, CRC-8 poly 0x13).
pub fn pmv107j(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 1] = [0xf8];
    let mut pos = 0;
    loop {
        pos = b.search(0, pos, &PRE, 6);
        if pos + 67 * 2 > b.n[0] {
            return;
        }
        let mut pk = Bits::new();
        let start = pos + 6;
        let sp = diff_manchester(b, 0, start, &mut pk, 70);
        pos += 2;
        if sp < start || sp - start < 67 * 2 {
            continue;
        }
        let mut m = [0u8; 9];
        m[0] = pk.byte_at(0, 0) >> 6;
        pk.extract(0, 2, &mut m[1..], 64);
        if crc8(&m[..8], 0x13, 0x00) != m[8] {
            continue;
        }
        if m[5] != m[6] ^ 0xff {
            continue;
        }
        let id = ((m[0] as u64) << 26)
            | ((m[1] as u64) << 18)
            | ((m[2] as u64) << 10)
            | ((m[3] as u64) << 2)
            | (m[4] >> 6) as u64;
        let mut rd = Reading::new("PMV-107J", "TPMS", hex_lower(id & 0xffff_ffff, 8), "CRC");
        rd.battery = i32::from((m[4] & 0x20) >> 5 == 0);
        rd.add("Pressure", (m[5] as f64 - 40.0) * 2.48, "kPa", 1);
        rd.add("Temperature", m[7] as f64 - 40.0, "C", 0);
        out.push(rd);
        return;
    }
}

/// The VDO / Continental family: inverted bits, preamble ...aaa9, Manchester.
pub(super) fn vdo_family(
    b: &mut Bits,
    pre: &[u8],
    plen: usize,
    need: usize,
    step: usize,
    max_bits: usize,
    all_rows: bool,
    mut f: impl FnMut(&Bits) -> bool,
) {
    b.invert();
    let rows = if all_rows { b.rows() } else { 1 };
    for r in 0..rows {
        let mut pos = 0;
        loop {
            pos = b.search(r, pos, pre, plen);
            if pos + need > b.n[r] {
                break;
            }
            let mut pk = Bits::new();
            manchester(b, r, pos + plen, &mut pk, max_bits);
            if f(&pk) {
                return;
            }
            pos += step;
        }
    }
}

pub(super) fn be32(m: &[u8]) -> u64 {
    ((m[0] as u64) << 24) | ((m[1] as u64) << 16) | ((m[2] as u64) << 8) | m[3] as u64
}

/// tpms_citroen.c: Citroen / Peugeot / Fiat / Mitsubishi VDO (FSK Manchester, XOR of bytes 1 to 9).
pub fn citroen(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    vdo_family(b, &[0xaa, 0xa9], 16, 178, 2, 88, false, |pk| {
        if pk.n[0] < 80 {
            return false;
        }
        let m = pk.row(0);
        if m[6] == 0 || m[7] == 0 || xor_bytes(&m[1..10]) != 0 {
            return false;
        }
        let mut rd = Reading::new("Citroen", "TPMS", hex_lower(be32(&m[1..]), 8), "CHECKSUM");
        rd.add("Pressure", m[6] as f64 * 1.364, "kPa", 0);
        rd.add("Temperature", m[7] as f64 - 50.0, "C", 0);
        rd.add("Repeat", (m[5] & 0x0f) as f64, "", 0);
        rd.add("Flags", (m[5] >> 4) as f64, "", 0);
        out.push(rd);
        true
    });
}

/// tpms_renault.c: Renault Clio / Captur / Zoe, Dacia (FSK Manchester, CRC-8 poly 0x07).
pub fn renault(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    vdo_family(b, &[0xaa, 0xa9], 16, 160, 15, 160, true, |pk| {
        if pk.n[0] < 72 {
            return false;
        }
        let m = pk.row(0);
        if crc8(&m[..8], 0x07, 0x00) != m[8] {
            return false;
        }
        let id = ((m[5] as u64) << 16) | ((m[4] as u64) << 8) | m[3] as u64;
        let mut rd = Reading::new("Renault", "TPMS", hex_lower(id, 6), "CRC");
        rd.add(
            "Pressure",
            ((((m[0] & 0x03) as i32) << 8) | m[1] as i32) as f64 * 0.75,
            "kPa",
            1,
        );
        rd.add("Temperature", m[2] as f64 - 30.0, "C", 0);
        rd.add_text("Flags", hex_lower((m[0] >> 2) as u64, 2));
        out.push(rd);
        true
    });
}

/// tpms_ford.c: Ford Fiesta / Focus / Kuga / Transit, VDO S180084730Z (FSK Manchester, add checksum, known flag patterns only).
pub fn ford(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    vdo_family(b, &[0xaa, 0xa9], 16, 144, 15, 160, true, |pk| {
        if pk.n[0] < 64 {
            return false;
        }
        let m = pk.row(0);
        if add_bytes(&m[..7]) & 0xff != m[7] as u32 {
            return false;
        }
        let (mut learn, mut moving, mut unknown) = (0, 0, 0);
        match m[6] & 0x4c {
            0x8 => learn = 1,
            0x4 => {}
            0x44 => moving = 1,
            x => unknown = x,
        }
        unknown |= m[6] & 0x90;
        if unknown != 0 {
            return false;
        }
        let mut rd = Reading::new("Ford", "TPMS", hex_lower(be32(&m), 8), "CHECKSUM");
        rd.add(
            "Pressure",
            ((((m[6] & 0x20) as i32) << 3) | m[4] as i32) as f64 * 0.25,
            "PSI",
            2,
        );
        if m[5] & 0x80 == 0 {
            rd.add("Temperature", (m[5] & 0x7f) as f64 - 56.0, "C", 0);
        }
        rd.add("Moving", moving as f64, "", 0);
        rd.add("Learn", learn as f64, "", 0);
        out.push(rd);
        true
    });
}

/// tpms_hyundai_vdo.c: Hyundai / Kia VDO TG1C (FSK Manchester, CRC-8 poly 0x07 init 0xaa).
pub fn hyundai(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    vdo_family(b, &[0xaa, 0xaa, 0xaa, 0xa9], 32, 80, 2, 80, false, |pk| {
        if pk.n[0] < 80 {
            return false;
        }
        let m = pk.row(0);
        if crc8(&m[..9], 0x07, 0xaa) != m[9] {
            return false;
        }
        let mut rd = Reading::new("Hyundai-VDO", "TPMS", hex_lower(be32(&m[1..]), 8), "CRC");
        rd.add("Pressure", m[6] as f64 * 1.375, "kPa", 0);
        rd.add("Temperature", m[7] as f64 - 50.0, "C", 0);
        rd.add("Repeat", (m[5] & 0x0f) as f64, "", 0);
        rd.add("State", m[0] as f64, "", 0);
        out.push(rd);
        true
    });
}

/// tpms_abarth124.c: Abarth 124 Spider / Fiat 124 / Mazda MX-5 ND, VDO TG1C (FSK Manchester, XOR of 9 bytes, temperature range).
pub fn abarth(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    let nb = b.n[0];
    if !(nb > 150 && nb < 210) {
        return;
    }
    vdo_family(b, &[0xaa, 0xaa, 0xa9], 24, 80, 2, 72, false, |pk| {
        if pk.n[0] < 72 {
            return false;
        }
        let m = pk.row(0);
        if xor_bytes(&m[..9]) != 0 {
            return false;
        }
        let tc = m[6] as f64 - 50.0;
        if !(-50.0..=125.0).contains(&tc) {
            return false;
        }
        let mut rd = Reading::new(
            "Abarth-124Spider",
            "TPMS",
            hex_lower(be32(&m), 8),
            "CHECKSUM",
        );
        rd.add("Pressure", m[5] as f64 * 1.38, "kPa", 0);
        rd.add("Temperature", tc, "C", 0);
        rd.add("Status", m[7] as f64, "", 0);
        out.push(rd);
        true
    });
}
