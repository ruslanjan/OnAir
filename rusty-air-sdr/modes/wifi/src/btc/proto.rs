// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Third-party: the sync word generator matrix, the packet header and FHS unpacking, HEC and CRC follow libbtbb (Ubertooth project,
// https://github.com/greatscottgadgets/libbtbb, bluetooth_packet.c; Copyright 2007 - 2013 Dominic Spill, Michael Ossmann, Will Code;
// GPL-2.0-or-later), by way of core/src/btc/btc_proto.cpp.

//! Bluetooth Classic (BR/EDR) discovery: the baseband pieces needed to find devices from their access codes and inquiry responses
//! (Bluetooth Core Specification vol 2 part B: access code, packet header, FHS packet; class of device from the Assigned Numbers). Bit
//! arrays are in air order (first transmitted bit first, one bit per byte). Receive only: nothing here pages, inquires or answers.

use rusty_air_sdr_mode_halow::halow::oui::vendor_of;

/// General Inquiry Access Code: every device in inquiry scan answers it.
pub const GIAC: u32 = 0x9E8B33;
/// Limited Inquiry Access Code.
pub const LIAC: u32 = 0x9E8B00;

const DEFAULT_CODEWORD: u64 = 0xb0000002c7820e7e;
const MATRIX: [u64; 24] = [
    0xfe000002a0d1c014,
    0x01000003f0b9201f,
    0x008000033ae40edb,
    0x004000035fca99b9,
    0x002000036d5dd208,
    0x00100001b6aee904,
    0x00080000db577482,
    0x000400006dabba41,
    0x00020002f46d43f4,
    0x000100017a36a1fa,
    0x00008000bd1b50fd,
    0x000040029c3536aa,
    0x000020014e1a9b55,
    0x0000100265b5d37e,
    0x0000080132dae9bf,
    0x000004025bd5ea0b,
    0x00000203ef526bd1,
    0x000001033511ab3c,
    0x000000819a88d59e,
    0x00000040cd446acf,
    0x00000022a41aabb3,
    0x0000001390b5cb0d,
    0x0000000b0ae27b52,
    0x0000000585713da9,
];
const FEC23: [u16; 10] = [
    0x2c01, 0x5802, 0x1c04, 0x3808, 0x7010, 0x4c20, 0x3440, 0x6880, 0x7d00, 0x5600,
];

fn host64(b: &[u8], n: usize) -> u64 {
    (0..n).fold(0, |v, i| v | ((b[i] & 1) as u64) << i)
}

/// Whitening x^7 + x^4 + 1 started with CLK1-6 and a one; skip: bits already used by the header.
fn whiten(b: &mut [u8], clk: u32, skip: usize) {
    let mut r = [0u8; 7];
    for (i, v) in r.iter_mut().enumerate().take(6) {
        *v = (clk >> i & 1) as u8;
    }
    r[6] = 1;
    for i in 0..skip + b.len() {
        let o = r[6];
        for k in (1..7).rev() {
            r[k] = r[k - 1];
        }
        r[0] = o;
        r[4] ^= o;
        if i >= skip {
            b[i - skip] ^= o;
        }
    }
}

/// The UAP the HEC was computed with.
fn uap_from_hec(data: u16, mut hec: u8) -> u8 {
    for i in (0..10).rev() {
        if hec & 0x80 != 0 {
            hec ^= 0x65;
        }
        hec = (hec << 1) | (((hec >> 7) ^ (data >> i) as u8) & 1);
    }
    hec.reverse_bits()
}

fn crc16(p: &[u8], uap: u8) -> u16 {
    let mut reg: u16 = (uap.reverse_bits() as u16) << 8;
    for &b in p {
        reg = (reg >> 1) | (((reg & 1) ^ (b as u16 & 1)) << 15);
        reg ^= (reg & 0x8000) >> 5;
        reg ^= (reg & 0x8000) >> 12;
    }
    reg
}

fn fec23(data: u16) -> u16 {
    (0..10)
        .filter(|i| data >> i & 1 != 0)
        .fold(0, |c, i| c ^ FEC23[i])
}

fn unfec13(inp: &[u8], out: &mut [u8]) -> bool {
    let n = out.len();
    let mut be = 0;
    for i in 0..n {
        let (a, b, c) = (inp[3 * i] & 1, inp[3 * i + 1] & 1, inp[3 * i + 2] & 1);
        out[i] = (a & b) | (b & c) | (c & a);
        be += ((a ^ b) | (b ^ c) | (c ^ a)) as usize;
    }
    be < n / 4
}

/// (15,10) shortened Hamming: single errors are corrected, anything else fails.
fn unfec23(inp: &[u8], out: &mut [u8]) -> bool {
    const SYN: [u8; 10] = [0x0b, 0x16, 0x07, 0x0e, 0x1c, 0x13, 0x0d, 0x1a, 0x1f, 0x15];
    let (mut ip, mut op) = (0, 0);
    while op < out.len() {
        out[op..op + 10].copy_from_slice(&inp[ip..ip + 10]);
        let data = host64(&inp[ip..], 10) as u16;
        let check = host64(&inp[ip + 10..], 5) as u8;
        let diff = check ^ (fec23(data) >> 10) as u8;
        if diff & diff.wrapping_sub(1) != 0 {
            match SYN.iter().position(|&s| s == diff) {
                Some(k) => out[op + k] ^= 1,
                None => return false,
            }
        }
        ip += 15;
        op += 10;
    }
    true
}

/// The sync word of a LAP: bit i is the i-th bit sent.
pub fn sync_word(lap: u32) -> u64 {
    (0..24)
        .filter(|i| lap & (0x800000 >> i) != 0)
        .fold(DEFAULT_CODEWORD, |c, i| c ^ MATRIX[i])
}

#[derive(Clone, Copy, Debug, Default)]
pub struct AcHit {
    /// index of the first preamble bit
    pub pos: usize,
    pub lap: u32,
    pub errors: u32,
    pub trailer: bool,
}

/// Looks for an access code from `start`: an alternating preamble, the 7 Barker and LAP-top bits, then the LAP's own sync word with at
/// most `max_err` bit errors.
pub fn find_access_code(bits: &[u8], start: usize, max_err: u32) -> Option<AcHit> {
    let n = bits.len();
    let mut p = start;
    while p + 68 <= n {
        if (bits[p] ^ bits[p + 1]) != 1
            || (bits[p + 1] ^ bits[p + 2]) != 1
            || (bits[p + 2] ^ bits[p + 3]) != 1
        {
            p += 1;
            continue;
        }
        let s = &bits[p + 4..];
        let w = host64(s, 64);
        let top = w >> 57;
        if (top ^ 0x58).count_ones() > 1 && (top ^ 0x27).count_ones() > 1 {
            p += 1;
            continue;
        }
        let lap = (w >> 34 & 0xFFFFFF) as u32;
        let e = (w ^ sync_word(lap)).count_ones();
        if e > max_err {
            p += 1;
            continue;
        }
        let trailer = p + 72 <= n
            && (bits[p + 68] ^ s[63]) == 1
            && (bits[p + 68] ^ bits[p + 69]) == 1
            && (bits[p + 69] ^ bits[p + 70]) == 1
            && (bits[p + 70] ^ bits[p + 71]) == 1;
        return Some(AcHit {
            pos: p,
            lap,
            errors: e,
            trailer,
        });
    }
    None
}

/// The FHS packet an inquiry response carries.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Fhs {
    pub lap: u32,
    pub uap: u8,
    pub nap: u16,
    pub cod: u32,
    pub lt_addr: u8,
    pub clk: u32,
    pub scan_rep_mode: u8,
    pub page_scan_mode: u8,
    pub hdr_clk: u32,
}

/// Header and FHS payload after the 72-bit access code of an inquiry response (UAP 0); needs 54 + 240 bits.
pub fn decode_fhs(bits: &[u8]) -> Option<Fhs> {
    if bits.len() < 54 + 240 {
        return None;
    }
    let mut hdr = [0u8; 18];
    if !unfec13(bits, &mut hdr) {
        return None;
    }
    let mut pay = [0u8; 160];
    if !unfec23(&bits[54..], &mut pay) {
        return None;
    }
    for clk in 0..64 {
        let mut h = hdr;
        whiten(&mut h, clk, 0);
        let hd = host64(&h, 10) as u16;
        let hec = host64(&h[10..], 8) as u8;
        if uap_from_hec(hd, hec) != 0 || host64(&h[3..], 4) != 2 {
            continue;
        }
        let mut p = pay;
        whiten(&mut p, clk, 18);
        if crc16(&p[..144], 0) != host64(&p[144..], 16) as u16 {
            continue;
        }
        return Some(Fhs {
            lap: host64(&p[34..], 24) as u32,
            scan_rep_mode: host64(&p[60..], 2) as u8,
            uap: host64(&p[64..], 8) as u8,
            nap: host64(&p[72..], 16) as u16,
            cod: host64(&p[88..], 24) as u32,
            lt_addr: host64(&p[112..], 3) as u8,
            clk: host64(&p[115..], 26) as u32,
            page_scan_mode: host64(&p[141..], 3) as u8,
            hdr_clk: clk,
        });
    }
    None
}

pub fn bd_addr(f: &Fhs) -> String {
    format!(
        "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
        f.nap >> 8,
        f.nap & 0xFF,
        f.uap,
        f.lap >> 16 & 0xFF,
        f.lap >> 8 & 0xFF,
        f.lap & 0xFF
    )
}

/// The vendor of the first three octets (NAP, UAP), from the Wi-Fi OUI table.
pub fn bd_vendor(f: &Fhs) -> String {
    let a = [(f.nap >> 8) as u8, f.nap as u8, f.uap, 0, 0, 0];
    if a[0] & 2 != 0 {
        return String::new();
    }
    vendor_of(&a).to_string()
}

pub fn lap_text(lap: u32) -> String {
    format!("{:06X}", lap & 0xFFFFFF)
}

pub fn ac_kind(lap: u32) -> &'static str {
    match lap {
        GIAC => "GIAC (inquiry)",
        LIAC => "LIAC (limited inquiry)",
        _ => "",
    }
}

pub fn cod_major(cod: u32) -> &'static str {
    match cod >> 8 & 0x1F {
        0 => "Miscellaneous",
        1 => "Computer",
        2 => "Phone",
        3 => "LAN / network access point",
        4 => "Audio / video",
        5 => "Peripheral",
        6 => "Imaging",
        7 => "Wearable",
        8 => "Toy",
        9 => "Health",
        31 => "Uncategorised",
        _ => "Reserved",
    }
}

/// "Phone: smartphone (Object transfer, Telephony)"
pub fn cod_text(cod: u32) -> String {
    let (maj, mn) = (cod >> 8 & 0x1F, (cod >> 2 & 0x3F) as usize);
    let mut s = cod_major(cod).to_string();
    let m: &str = match maj {
        1 => [
            "uncategorised",
            "desktop",
            "server",
            "laptop",
            "handheld PC",
            "palm-size PC",
            "wearable computer",
            "tablet",
        ]
        .get(mn)
        .copied()
        .unwrap_or(""),
        2 => [
            "uncategorised",
            "cellular",
            "cordless",
            "smartphone",
            "wired modem or voice gateway",
            "common ISDN access",
        ]
        .get(mn)
        .copied()
        .unwrap_or(""),
        4 => [
            "uncategorised",
            "wearable headset",
            "hands-free",
            "reserved",
            "microphone",
            "loudspeaker",
            "headphones",
            "portable audio",
            "car audio",
            "set-top box",
            "HiFi audio",
            "VCR",
            "video camera",
            "camcorder",
            "video monitor",
            "video display and loudspeaker",
            "video conferencing",
            "reserved",
            "gaming or toy",
        ]
        .get(mn)
        .copied()
        .unwrap_or(""),
        5 => [
            "",
            "keyboard",
            "pointing device",
            "keyboard and pointing device",
        ][mn >> 4 & 3],
        7 => ["", "wristwatch", "pager", "jacket", "helmet", "glasses"]
            .get(mn)
            .copied()
            .unwrap_or(""),
        _ => "",
    };
    if !m.is_empty() {
        s += ": ";
        s += m;
    }
    const SVC: [Option<&str>; 11] = [
        Some("Limited discoverable"),
        None,
        None,
        Some("Positioning"),
        Some("Networking"),
        Some("Rendering"),
        Some("Capturing"),
        Some("Object transfer"),
        Some("Audio"),
        Some("Telephony"),
        Some("Information"),
    ];
    let sv: Vec<&str> = (13..=23)
        .filter(|b| cod >> b & 1 != 0)
        .filter_map(|b| SVC[b - 13])
        .collect();
    if !sv.is_empty() {
        s += &format!(" ({})", sv.join(", "));
    }
    s
}

/// The access code bits of a LAP (with the trailer for a packet, without for an ID packet).
pub fn make_access_code(lap: u32, trailer: bool) -> Vec<u8> {
    let w = sync_word(lap);
    let (first, last) = ((w & 1) as u8, (w >> 63 & 1) as u8);
    let mut v = vec![first, first ^ 1, first, first ^ 1];
    v.extend((0..64).map(|i| (w >> i & 1) as u8));
    if trailer {
        let mut b = last ^ 1;
        for _ in 0..4 {
            v.push(b);
            b ^= 1;
        }
    }
    v
}

/// GIAC access code + header + FHS payload, UAP 0 as in an inquiry response.
pub fn make_fhs_packet(f: &Fhs, hdr_clk: u32) -> Vec<u8> {
    let mut v = make_access_code(GIAC, true);
    let mut p = [0u8; 160];
    let mut put = |pos: usize, val: u64, n: usize| {
        for i in 0..n {
            p[pos + i] = (val >> i & 1) as u8;
        }
    };
    put(0, sync_word(f.lap) & 0x3_FFFF_FFFF, 34);
    put(34, f.lap as u64, 24);
    put(60, f.scan_rep_mode as u64, 2);
    put(64, f.uap as u64, 8);
    put(72, f.nap as u64, 16);
    put(88, f.cod as u64, 24);
    put(112, f.lt_addr as u64, 3);
    put(115, f.clk as u64, 26);
    put(141, f.page_scan_mode as u64, 3);
    let c = crc16(&p[..144], 0);
    for i in 0..16 {
        p[144 + i] = (c >> i & 1) as u8;
    }
    whiten(&mut p, hdr_clk, 18);
    let mut h = [0u8; 18];
    for i in 0..4 {
        h[3 + i] = (2 >> i & 1) as u8;
    }
    let data = host64(&h, 10) as u16;
    let hec = (0..=255u8)
        .find(|&c| uap_from_hec(data, c) == 0)
        .unwrap_or(0);
    for i in 0..8 {
        h[10 + i] = hec >> i & 1;
    }
    whiten(&mut h, hdr_clk, 0);
    for b in h {
        v.extend_from_slice(&[b, b, b]);
    }
    for ip in (0..160).step_by(10) {
        let d = host64(&p[ip..], 10) as u16;
        let cw = fec23(d);
        v.extend((0..10).map(|k| (d >> k & 1) as u8));
        v.extend((0..5).map(|k| (cw >> (10 + k) & 1) as u8));
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn access_codes_and_fhs() {
        for lap in [GIAC, LIAC, 0x3C5A96, 0xE17B24, 0] {
            let mut ac = make_access_code(lap, true);
            let h = find_access_code(&ac, 0, 0).unwrap();
            assert!(h.lap == lap && h.pos == 0 && h.trailer && h.errors == 0);
            ac[10] ^= 1; // parity bits of the sync word (the LAP bits read the LAP)
            ac[30] ^= 1;
            assert_eq!(
                find_access_code(&ac, 0, 2).map(|h| (h.lap, h.errors)),
                Some((lap, 2))
            );
        }
        let f = Fhs {
            lap: 0xA1B2C3,
            uap: 0x5E,
            nap: 0x1234,
            cod: 0x50020D,
            clk: 0x123456,
            scan_rep_mode: 1,
            ..Default::default()
        };
        let mut bits = make_fhs_packet(&f, 0x15);
        assert_eq!(bits.len(), 72 + 54 + 240);
        bits[72 + 5] ^= 1; // a header repetition
        bits[72 + 54 + 3] ^= 1; // one payload bit
        let d = decode_fhs(&bits[72..]).unwrap();
        assert_eq!(d, Fhs { hdr_clk: 0x15, ..f });
        assert_eq!(bd_addr(&d), "12:34:5E:A1:B2:C3");
        assert_eq!(
            cod_text(f.cod),
            "Phone: smartphone (Object transfer, Telephony)"
        );
        assert_eq!(
            cod_text((1 << 21) | (4 << 8) | (1 << 2)),
            "Audio / video: wearable headset (Audio)"
        );
        bits[72 + 54 + 3] ^= 1;
        bits[72 + 54 + 4] ^= 1;
        bits[72 + 54 + 6] ^= 1;
        assert!(decode_fhs(&bits[72..]).is_none());
    }
}
