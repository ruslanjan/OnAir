// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The MAC PDU coding (RS(63,35), CRC-12) is read from OP25's p25p2_tdma.cc behaviour (GPL-3), credited in THIRD_PARTY.md.

//! MAC PDUs on the air, opcodes, messages and their lengths.

use super::*;

pub fn mac_encode_air(facch: bool, mac: &[u8]) -> [u8; PAYLOAD_DIBITS] {
    let (nb, first, nd, ns) = air_dims(facch);
    let mut bits = [0u8; 180];
    for i in 0..nb * 8 {
        bits[i] = (mac.get(i >> 3).copied().unwrap_or(0) >> (7 - (i & 7))) & 1;
    }
    let c = crc12(&bits[..nb * 8]);
    for i in 0..12 {
        bits[nb * 8 + i] = ((c >> (11 - i)) & 1) as u8;
    }
    let mut sym = [0u8; 63];
    for i in 0..nd {
        sym[first + i] = (0..6).fold(0, |v, b| (v << 1) | bits[i * 6 + b]);
    }
    rusty_air_sdr_p25::rs::encode(&mut sym, 63, 35);
    let mut p = [0u8; PAYLOAD_DIBITS];
    for i in 0..ns {
        for j in 0..3 {
            p[air_index(facch, i * 3 + j)] = (sym[first + i] >> (4 - 2 * j)) & 3;
        }
    }
    p
}

/// A MAC PDU from the payload dibits (RS and CRC must pass) and the symbols corrected.
pub fn mac_decode_air(facch: bool, p: &[u8]) -> Option<(Vec<u8>, u32)> {
    let (nb, first, nd, ns) = air_dims(facch);
    if p.len() < PAYLOAD_DIBITS {
        return None;
    }
    let mut rx = [0u8; 63];
    for i in 0..ns {
        let g = |j: usize| p[air_index(facch, i * 3 + j)] & 3;
        rx[first + i] = (g(0) << 4) | (g(1) << 2) | g(2);
    }
    for attempt in 0..2 {
        let mut era: Vec<usize> = (first + ns..63).collect();
        if attempt == 1 {
            era.extend(0..first);
        }
        let mut sym = rx;
        let Some(errs) = rs63_decode(&mut sym, &era) else {
            continue;
        };
        let mut bits = [0u8; 180];
        for i in 0..nd {
            for b in 0..6 {
                bits[i * 6 + b] = (sym[first + i] >> (5 - b)) & 1;
            }
        }
        let crc = (0..12).fold(0u16, |c, i| (c << 1) | u16::from(bits[nb * 8 + i]));
        if crc != crc12(&bits[..nb * 8]) {
            continue;
        }
        let mac = (0..nb)
            .map(|i| (0..8).fold(0u8, |v, b| (v << 1) | bits[i * 8 + b]))
            .collect();
        return Some((mac, errs));
    }
    None
}

// ------------------------------------------------------------------------------------------------ MAC PDU

pub const MAC_SIGNAL: u8 = 0;
pub const MAC_PTT: u8 = 1;
pub const MAC_END_PTT: u8 = 2;
pub const MAC_IDLE: u8 = 3;
pub const MAC_ACTIVE: u8 = 4;
pub const MAC_HANGTIME: u8 = 6;

pub const MSG_NULL: u8 = 0x00;
pub const MSG_GRP_V_USER: u8 = 0x01;
pub const MSG_UU_V_USER: u8 = 0x02;
pub const MSG_GRP_V_GRANT: u8 = 0x40;
pub const MSG_GRP_V_GRANT_UPD: u8 = 0x42;
pub const MSG_UU_V_GRANT: u8 = 0x44;
pub const MSG_IDEN_UP_VU: u8 = 0x74;
pub const MSG_RFSS_STS: u8 = 0x7A;
pub const MSG_NET_STS: u8 = 0x7B;
pub const MSG_ADJ_STS: u8 = 0x7C;
pub const MSG_IDEN_UP: u8 = 0x7D;
pub const MSG_GRP_V_GRANT_EXT: u8 = 0xC0;
pub const MSG_GRP_V_GRANT_UPD_EXT: u8 = 0xC3;

pub const PTT_MI_OFF: usize = 1;
pub const PTT_ALG_OFF: usize = 10;
pub const PTT_KEY_OFF: usize = 11;
pub const PTT_SRC_OFF: usize = 13;
pub const PTT_GRP_OFF: usize = 16;
pub const PTT_LEN: usize = 18;
pub const END_COLOR_OFF: usize = 1;

pub fn mac_op_name(op: u8) -> &'static str {
    match op {
        MAC_SIGNAL => "MAC_SIGNAL",
        MAC_PTT => "MAC_PTT",
        MAC_END_PTT => "MAC_END_PTT",
        MAC_IDLE => "MAC_IDLE",
        MAC_ACTIVE => "MAC_ACTIVE",
        MAC_HANGTIME => "MAC_HANGTIME",
        _ => "MAC reserved",
    }
}

pub fn mac_msg_name(op: u8) -> &'static str {
    match op {
        MSG_NULL => "Null",
        MSG_GRP_V_USER => "GRP_V_CH_USR",
        MSG_UU_V_USER => "UU_V_CH_USR",
        MSG_GRP_V_GRANT => "GRP_V_CH_GRANT",
        MSG_GRP_V_GRANT_UPD => "GRP_V_CH_GRANT_UPDT",
        MSG_UU_V_GRANT => "UU_V_CH_GRANT",
        MSG_IDEN_UP_VU => "IDEN_UP_VU",
        MSG_RFSS_STS => "RFSS_STS_BCST",
        MSG_NET_STS => "NET_STS_BCST",
        MSG_ADJ_STS => "ADJ_STS_BCST",
        MSG_IDEN_UP => "IDEN_UP",
        _ => "unknown",
    }
}

/// Lengths (bytes, opcode included) of the MAC messages, from OP25's message length table.
pub fn mac_msg_len(op: u8) -> usize {
    const T: [(u8, u8); 99] = [
        (0x01, 7),
        (0x02, 8),
        (0x03, 7),
        (0x05, 16),
        (0x21, 14),
        (0x22, 15),
        (0x25, 15),
        (0x30, 5),
        (0x31, 7),
        (0x40, 9),
        (0x41, 7),
        (0x42, 9),
        (0x44, 9),
        (0x45, 8),
        (0x46, 9),
        (0x48, 10),
        (0x49, 10),
        (0x4A, 9),
        (0x4C, 10),
        (0x54, 9),
        (0x55, 7),
        (0x58, 10),
        (0x5A, 7),
        (0x5C, 10),
        (0x5D, 8),
        (0x5E, 14),
        (0x5F, 7),
        (0x60, 9),
        (0x61, 9),
        (0x64, 9),
        (0x67, 9),
        (0x68, 10),
        (0x6A, 7),
        (0x6B, 10),
        (0x6C, 10),
        (0x6D, 7),
        (0x6F, 9),
        (0x70, 9),
        (0x71, 29),
        (0x72, 9),
        (0x73, 9),
        (0x74, 9),
        (0x75, 9),
        (0x76, 10),
        (0x77, 13),
        (0x78, 9),
        (0x79, 9),
        (0x7A, 9),
        (0x7B, 11),
        (0x7C, 9),
        (0x7D, 9),
        (0x80, 8),
        (0x83, 7),
        (0x84, 11),
        (0xA0, 16),
        (0xA3, 11),
        (0xA4, 13),
        (0xA5, 11),
        (0xA6, 11),
        (0xA7, 11),
        (0xA8, 10),
        (0xC0, 11),
        (0xC3, 8),
        (0xC4, 15),
        (0xC5, 12),
        (0xC6, 15),
        (0xC7, 32),
        (0xC8, 12),
        (0xC9, 12),
        (0xCB, 27),
        (0xCC, 14),
        (0xCD, 29),
        (0xCE, 29),
        (0xCF, 32),
        (0xD6, 9),
        (0xD8, 14),
        (0xD9, 29),
        (0xDA, 11),
        (0xDB, 27),
        (0xDC, 14),
        (0xDE, 40),
        (0xDF, 11),
        (0xE0, 28),
        (0xE3, 14),
        (0xE4, 17),
        (0xE5, 14),
        (0xE8, 16),
        (0xE9, 8),
        (0xEA, 11),
        (0xEC, 13),
        (0xED, 19),
        (0xF2, 16),
        (0xF3, 14),
        (0xF6, 12),
        (0xF8, 22),
        (0xFA, 11),
        (0xFB, 13),
        (0xFC, 11),
        (0xFE, 15),
    ];
    T.iter().find(|e| e.0 == op).map_or(0, |e| usize::from(e.1))
}

/// The length of the message that starts at `m` (OP25's rules for null, avoid-zero-bias, variable lists, manufacturer).
pub fn mac_msg_len_at(m: &[u8]) -> usize {
    let avail = m.len();
    let Some(&op) = m.first() else { return 0 };
    if op == 0 {
        return avail;
    }
    if avail < 2 {
        return mac_msg_len(op);
    }
    match op {
        0x08 => usize::from(m[1] & 0x3F),
        0x11 => (usize::from(m[1] & 3) + 1) * 2 + 2,
        0x12 => (usize::from(m[1] & 3) + 1) * 3 + 2,
        _ if op >> 6 == 2 && avail > 2 && m[2] & 0x3F != 0 => usize::from(m[2] & 0x3F),
        _ => mac_msg_len(op),
    }
}

pub fn mac_raw_text(op: u8, payload: &[u8]) -> String {
    let name = if op == 0x08 {
        "null avoid zero bias"
    } else {
        "variable length"
    };
    let hex: String = payload.iter().map(|b| format!("{b:02X}")).collect();
    format!(
        "MAC 0x{op:02X} {name}, {} bytes, payload 0x{hex} (layout not decoded)",
        payload.len()
    )
}

pub fn header_byte(op: u8, off: u8) -> u8 {
    ((op & 7) << 5) | ((off & 7) << 2)
}
pub fn header_op(b: u8) -> u8 {
    (b >> 5) & 7
}

pub fn be16(p: &[u8]) -> u32 {
    (u32::from(p[0]) << 8) | u32::from(p[1])
}
pub fn be24(p: &[u8]) -> u32 {
    (u32::from(p[0]) << 16) | (u32::from(p[1]) << 8) | u32::from(p[2])
}
pub fn be64(p: &[u8]) -> u64 {
    p.iter().take(8).fold(0, |v, &b| (v << 8) | u64::from(b))
}
pub(super) fn put16(p: &mut [u8], v: u32) {
    p[0] = (v >> 8) as u8;
    p[1] = v as u8;
}
pub(super) fn put24(p: &mut [u8], v: u32) {
    p[0] = (v >> 16) as u8;
    p[1] = (v >> 8) as u8;
    p[2] = v as u8;
}

pub(super) fn pad(mut v: Vec<u8>, n: usize) -> Vec<u8> {
    v.resize(n, 0);
    v
}
pub(super) fn arg_msg(op: u8, a: u64) -> Vec<u8> {
    let mut m = vec![op];
    m.extend(a.to_be_bytes());
    m
}
