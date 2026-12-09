// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Packet layers of the radio-control and mesh links (no radio): Reticulum over RNode LoRa, ExpressLRS OTA frames, MAVLink v1 / v2
// inside SiK radio packets (plain and Golay coded), FrSky D8 / D16, FlySky AFHDS / AFHDS 2A and Futaba S-FHSS. Receive only.
// Port of core/src/rclink/rc_proto.cpp. Sources (formats read, re-implemented): RNS Packet.py / Identity.py, RNode_Firmware,
// ExpressLRS OTA.h / OTA.cpp, mavlink.io, SiK radio firmware, DIY-Multiprotocol-TX-Module (FrSky, FlySky, Futaba layouts).

use super::*;

// ---------------------------------------------------------------- FrSky

pub fn cc2500_crc(p: &[u8]) -> u16 {
    crc16_ibm_msb(p, 0xFFFF)
}

pub fn frsky_x_crc(p: &[u8], mut c: u16) -> u16 {
    const SHORT: [u16; 16] = [
        0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD, 0x6536, 0x74BF, 0x8C48, 0x9DC1, 0xAF5A,
        0xBED3, 0xCA6C, 0xDBE5, 0xE97E, 0xF8F7,
    ];
    for &b in p {
        let v = (c >> 8) as u8 ^ b;
        c = (c << 8) ^ (SHORT[(v & 15) as usize] ^ 0x1081u16.wrapping_mul(u16::from(v >> 4)));
    }
    c
}

pub fn frsky_d8_parse(p: &[u8]) -> Decoded {
    let mut d = Decoded::new(FRSKY);
    if p.len() < 20
        || p[0] != 0x11
        || cc2500_crc(&p[..18]) != u16::from(p[18]) << 8 | u16::from(p[19])
    {
        return d;
    }
    d.ok = true;
    if p[1] == 3 && p[2] == 1 {
        d.id = format!("{:02X}{:02X}", p[3], p[4]);
        d.kind = "D8 bind".into();
        d.detail = format!("hop table index {}", p[5]);
        return d;
    }
    d.id = format!("{:02X}{:02X}", p[1], p[2]);
    d.kind = "D8 channels".into();
    let mut c = [0u16; 8];
    for i in 0..4 {
        c[i] = u16::from(p[6 + i]) | u16::from((p[10 + (i >> 1)] >> (4 * (i & 1))) & 15) << 8;
    }
    for i in 4..8 {
        c[i] = u16::from(p[8 + i]) | u16::from((p[16 + ((i - 4) >> 1)] >> (4 * (i & 1))) & 15) << 8;
    }
    d.detail = c
        .iter()
        .map(|v| v.to_string())
        .collect::<Vec<_>>()
        .join(" ");
    d
}

pub fn frsky_x_parse(p: &[u8]) -> Decoded {
    let mut d = Decoded::new(FRSKY);
    if p.len() < 8 {
        return d;
    }
    let len = p[0] as usize;
    if !(8..=34).contains(&len) || p.len() < len + 1 {
        return d;
    }
    if frsky_x_crc(&p[3..len - 1], 0) != u16::from(p[len - 1]) << 8 | u16::from(p[len]) {
        return d;
    }
    d.ok = true;
    d.id = format!("{:02X}{:02X}", p[1], p[2]);
    d.kind = if p[6] == 3 { "D16 bind" } else { "D16 frame" }.into();
    d.detail = format!(
        "{len} bytes, hop index {}, chanskip {}",
        p[4] & 0x3F,
        u16::from(p[4] >> 6) | u16::from(p[5]) << 2
    );
    d
}

pub fn frsky_d8_build(tx_id: u16, counter: u8, ch: &[u16; 8]) -> Vec<u8> {
    let mut p = vec![0u8; 18];
    p[0] = 0x11;
    p[1] = (tx_id >> 8) as u8;
    p[2] = tx_id as u8;
    p[3] = counter;
    p[5] = 1;
    for i in 0..4 {
        p[6 + i] = ch[i] as u8;
        p[10 + (i >> 1)] |= (((ch[i] >> 8) & 15) << (4 * (i & 1))) as u8;
    }
    for i in 4..8 {
        p[8 + i] = ch[i] as u8;
        p[16 + ((i - 4) >> 1)] |= (((ch[i] >> 8) & 15) << (4 * (i & 1))) as u8;
    }
    let c = cc2500_crc(&p);
    p.extend_from_slice(&c.to_be_bytes());
    p
}

pub fn frsky_x_build(tx_id: u16, hop_idx: u8, body: &[u8]) -> Vec<u8> {
    let len = 6 + body.len() + 2;
    let mut p = vec![len as u8, (tx_id >> 8) as u8, tx_id as u8, 1, hop_idx, 0, 0];
    p.extend_from_slice(body);
    let c = frsky_x_crc(&p[3..len - 1], 0);
    p.extend_from_slice(&c.to_be_bytes());
    p
}

// ---------------------------------------------------------------- FlySky

pub fn flysky_parse(p: &[u8]) -> Decoded {
    let mut d = Decoded::new(FLYSKY);
    let n = p.len();
    if n >= 21 && (p[0] == 0x55 || p[0] == 0xAA) {
        let c: Vec<u16> = (0..8)
            .map(|i| u16::from(p[5 + 2 * i]) | u16::from(p[6 + 2 * i]) << 8)
            .collect();
        if p[0] == 0x55 && c.iter().any(|&v| !(900..=2200).contains(&v)) {
            return d;
        }
        d.ok = true;
        d.id = format!("{:02X}{:02X}{:02X}{:02X}", p[4], p[3], p[2], p[1]);
        d.kind = if p[0] == 0x55 {
            "AFHDS channels"
        } else {
            "AFHDS bind"
        }
        .into();
        if p[0] == 0x55 {
            d.detail = c
                .iter()
                .map(|v| v.to_string())
                .collect::<Vec<_>>()
                .join(" ");
        }
        return d;
    }
    if n >= 38 && [0x58, 0x56, 0xBB, 0xBC, 0xAA, 0xAC].contains(&p[0]) {
        if p[0] == 0x58 {
            let c: Vec<u16> = (0..14)
                .map(|i| u16::from(p[9 + 2 * i]) | u16::from(p[10 + 2 * i] & 15) << 8)
                .collect();
            if c.iter().any(|&v| !(800..=2300).contains(&v)) {
                return d;
            }
            d.detail = format!(
                "{} ...",
                c[..8]
                    .iter()
                    .map(|v| v.to_string())
                    .collect::<Vec<_>>()
                    .join(" ")
            );
        }
        d.ok = true;
        d.id = format!("{:02X}{:02X}{:02X}{:02X}", p[1], p[2], p[3], p[4]);
        d.kind = match p[0] {
            0x58 => "AFHDS 2A channels",
            0x56 => "AFHDS 2A failsafe",
            0xBB | 0xBC => "AFHDS 2A bind",
            _ => "AFHDS 2A telemetry",
        }
        .into();
    }
    d
}

pub fn flysky_build(tx_id: u32, ch: &[u16; 8]) -> Vec<u8> {
    let mut p = vec![0u8; 21];
    p[0] = 0x55;
    p[1..5].copy_from_slice(&tx_id.to_le_bytes());
    for i in 0..8 {
        p[5 + 2 * i..7 + 2 * i].copy_from_slice(&ch[i].to_le_bytes());
    }
    p
}

pub fn afhds2a_build(tx_id: u32, rx_id: u32, ch: &[u16; 14]) -> Vec<u8> {
    let mut p = vec![0xFFu8; 38];
    p[0] = 0x58;
    p[1..5].copy_from_slice(&tx_id.to_be_bytes());
    p[5..9].copy_from_slice(&rx_id.to_be_bytes());
    for i in 0..14 {
        p[9 + 2 * i] = ch[i] as u8;
        p[10 + 2 * i] = (ch[i] >> 8 & 15) as u8;
    }
    p
}

// ---------------------------------------------------------------- Futaba S-FHSS

pub fn sfhss_crc(p: &[u8]) -> u16 {
    let mut c = 0xFFFFu16;
    for &b in p {
        c ^= u16::from(b) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x1021
            } else {
                c << 1
            };
        }
    }
    c
}

pub fn sfhss_next_channel(mut ch: i32, code: i32) -> i32 {
    ch += code + 2;
    if ch > 29 {
        if ch < 31 {
            ch += code + 2;
        }
        ch -= 31;
    }
    ch
}

pub fn sfhss_build(tx_id: u16, rf_ch: u8, code: u8, command: u8, ch: &[u16; 4]) -> Vec<u8> {
    let mut p = vec![0u8; 13];
    p[0] = 0x81;
    p[1] = (tx_id >> 8) as u8;
    p[2] = tx_id as u8;
    p[5] = (rf_ch << 3) | ((ch[0] >> 9) & 7) as u8;
    p[6] = (ch[0] >> 1) as u8;
    p[7] = ((ch[0] << 7) as u8) | ((ch[1] >> 5) & 0x7F) as u8;
    p[8] = ((ch[1] << 3) as u8) | ((ch[2] >> 9) & 7) as u8;
    p[9] = (ch[2] >> 1) as u8;
    p[10] = ((ch[2] << 7) as u8) | ((ch[3] >> 5) & 0x7F) as u8;
    p[11] = ((ch[3] << 3) as u8) | ((code >> 2) & 7);
    p[12] = (code << 6) | (command & 0x3F);
    let c = sfhss_crc(&p);
    p.extend_from_slice(&c.to_be_bytes());
    p
}

pub fn sfhss_parse(p: &[u8]) -> Decoded {
    let mut d = Decoded::new(SFHSS);
    if p.len() < 15 || !(0x80..=0x82).contains(&p[0]) {
        return d;
    }
    let got = u16::from(p[13]) << 8 | u16::from(p[14]);
    let crc = if sfhss_crc(&p[..13]) == got {
        "CRC-16 CCITT"
    } else if cc2500_crc(&p[..13]) == got {
        "CC2500 CRC"
    } else {
        return d;
    };
    let rf_ch = p[5] >> 3;
    let code = ((p[11] & 7) << 2) | (p[12] >> 6);
    let cmd = p[12] & 0x3F;
    if rf_ch > 29 || code > 27 {
        return d;
    }
    let c = [
        (u16::from(p[5] & 7) << 9) | (u16::from(p[6]) << 1) | u16::from(p[7] >> 7),
        (u16::from(p[7] & 0x7F) << 5) | u16::from(p[8] >> 3),
        (u16::from(p[8] & 7) << 9) | (u16::from(p[9]) << 1) | u16::from(p[10] >> 7),
        (u16::from(p[10] & 0x7F) << 5) | u16::from(p[11] >> 3),
    ];
    let failsafe = cmd & 4 != 0;
    if !failsafe && c.iter().any(|&v| !(900..=2150).contains(&v)) {
        return d;
    }
    d.ok = true;
    d.id = format!("{:02X}{:02X}", p[1], p[2]);
    d.kind = if failsafe {
        "S-FHSS failsafe"
    } else {
        "S-FHSS channels"
    }
    .into();
    let base = if cmd & 8 != 0 { 5 } else { 1 };
    d.detail = format!(
        "CH{base}-{}: {} {} {} {}, hop channel {rf_ch}, hop code {code}, packet {}, {crc}",
        base + 3,
        c[0],
        c[1],
        c[2],
        c[3],
        (cmd & 1) + 1
    );
    d
}
