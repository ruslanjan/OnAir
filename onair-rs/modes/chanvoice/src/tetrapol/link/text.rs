// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Names and text of codes, addresses and neighbouring cells.

use super::*;

pub fn codop_name(c: u8) -> Option<&'static str> {
    Some(match c {
        0x08 => "D_REJECT",
        0x09 => "D_REFUSAL",
        0x0a => "D_END",
        0x0b => "D_BACK_CCH",
        0x0c => "D_RELEASE",
        0x0f => "D_HOOK_ON_INVITATION",
        0x10 => "D_RETURN",
        0x12 => "D_CALL_WAITING",
        0x13 => "D_AUTHENTICATION",
        0x16 => "D_AUTHORISATION",
        0x18 => "D_CHANNEL_INIT",
        0x21 => "D_REGISTRATION_NAK",
        0x22 => "D_REGISTRATION_ACK",
        0x23 => "D_FORCED_REGISTRATION",
        0x25 => "D_LOCATION_ACTIVITY_ACK",
        0x31 => "D_CALL_ALERT",
        0x32 => "D_CALL_SETUP",
        0x34 => "D_CALL_CONNECT",
        0x35 => "D_CALL_SWITCH",
        0x39 => "D_TRANSFER_NAK",
        0x3e => "D_CALL_START",
        0x42 => "D_FUNCTIONAL_SHORT_DATA",
        0x45 => "D_DATA_MSG_DOWN",
        0x46 => "D_EXPLICIT_SHORT_DATA",
        0x48 => "D_DATA_END",
        0x49 => "D_DATAGRAM_NOTIFY",
        0x4a => "D_DATAGRAM",
        0x4b => "D_BROADCAST",
        0x4c => "D_DATA_SERV",
        0x4e => "D_DATA_DOWN_STATUS",
        0x53 => "D_EMERGENCY_NOTIFICATION",
        0x55 => "D_GROUP_ACTIVATION",
        0x56 => "D_ECH_ACTIVATION",
        0x57 => "D_GROUP_END",
        0x58 => "D_GROUP_IDLE",
        0x59 => "D_GROUP_REJECT",
        0x5a => "D_ECH_REJECT",
        0x5b => "D_GROUP_PAGING",
        0x5c => "D_BROADCAST_NOTIFICATION",
        0x5f => "D_EMERGENCY_ACK",
        0x60 => "D_CONNECT_DCH",
        0x62 => "D_CONNECT_CCH",
        0x63 => "D_DATA_AUTHENTICATION",
        0x64 => "D_DATA_REQUEST",
        0x65 => "D_DCH_OPEN",
        0x67 => "D_EXTENDED_STATUS",
        0x68 => "D_CCH_OPEN",
        0x69 => "D_BROADCAST_WAITING",
        0x70 => "D_ACCESS_DISABLED",
        0x71 => "D_TRAFFIC_ENABLED",
        0x72 => "D_TRAFFIC_DISABLED",
        0x76 => "D_DEVIATION_ON",
        0x77 => "D_ABILITY_MNGT",
        0x78 => "D_SERVICE_DISABLED",
        0x80 => "D_EMERGENCY_NAK",
        0x82 => "D_GROUP_OVERLOAD_ID",
        0x83 => "D_ECH_OVERLOAD_ID",
        0x84 => "D_PRIORITY_GRP_WAITING",
        0x86 => "D_OC_ACTIVATION",
        0x87 => "D_OC_REJECT",
        0x88 => "D_OC_PAGING",
        0x90 => "D_SYSTEM_INFO",
        0x92 => "D_GROUP_LIST",
        0x93 => "D_GROUP_COMPOSITION",
        0x94 => "D_NEIGHBOURING_CELL",
        0x95 => "D_ECCH_DESCRIPTION",
        0x96 => "D_ADDITIONAL_PARTICIPANTS",
        0x97 => "D_DDCH_DESCRIPTION",
        0x98 => "D_TKG_PRIO_LIST",
        0x99 => "D_GROUP_MASTER",
        0xc5 => "D_INFORMATION_DELIVERY",
        0xe0 => "D_CALL_ACTIVATION",
        0xe1 => "D_CALL_COMPOSITION",
        0xe2 => "D_CALL_END",
        0xe3 => "D_CALL_OVERLOAD_ID",
        _ => return None,
    })
}

pub fn rti_text(z: i32, y: i32, x: i32) -> String {
    format!("{}.{}.0x{:03x}", z & 1, y & 7, x & 0xfff)
}

pub fn hex(p: &[u8]) -> String {
    p.iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(" ")
}

pub(super) fn key_text(k: i32) -> String {
    if k < 0 {
        String::new()
    } else if key_ref_clear(k) {
        format!("key ref 0x{k:02x} (clear)")
    } else {
        format!(
            "key ref 0x{k:02x} (encrypted, key type {} index {})",
            k >> 4,
            k & 15
        )
    }
}

pub(super) fn mode_text(o: u8) -> String {
    const TYPE: [&str; 4] = [
        "open channel",
        "internal group",
        "broadcast",
        "external group",
    ];
    const HOOK: [&str; 4] = ["automatic", "automatic with tone", "ring", "hook 3"];
    format!(
        "{} ({}) ",
        TYPE[usize::from((o >> 6) & 3)],
        HOOK[usize::from((o >> 4) & 3)]
    )
}

/// The variable-length address of a TSDU (RFSI digits, PABX digits, ...) and its length in bytes.
pub fn address_text(p: &[u8]) -> (String, usize) {
    let Some(&p0) = p.first() else {
        return ("?".into(), 0);
    };
    let cna = (p0 >> 4) & 7;
    match cna {
        0 => ("-".into(), 1),
        1 => {
            if p.len() < 5 {
                return ("?".into(), 0);
            }
            let d: Vec<i32> = (0..9).map(|i| field(p, 4 + 4 * i, 4)).collect();
            (
                format!(
                    "{}{}{}-{}-{}{}-{}{}{}",
                    d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[8]
                ),
                5,
            )
        }
        3 => {
            let n = usize::from(p0 & 15);
            let used = 1 + n.div_ceil(2);
            if used > p.len() {
                return ("?".into(), p.len());
            }
            let s: String = (0..n)
                .map(|i| char::from(b'0' + field(p, 8 + 4 * i, 4).min(9) as u8))
                .collect();
            (format!("PABX {s}"), used)
        }
        _ => {
            const K: [&str; 8] = [
                "",
                "",
                "X.400",
                "",
                "functional",
                "long",
                "binary",
                "escape",
            ];
            (format!("{} address", K[usize::from(cna)]), p.len())
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Neighbour {
    pub bn: i32,
    pub channel: i32,
    pub param: i32,
    pub bs_id: i32,
    pub rsw_id: i32,
}

pub fn parse_neighbours(t: &[u8]) -> Option<Vec<Neighbour>> {
    if t.len() < 2 || t[0] != D_NEIGHBOURING_CELL {
        return None;
    }
    let n = usize::from(t[1] & 15);
    let mut out = Vec::new();
    if n == 0 {
        return Some(out);
    }
    if t.len() < 3 + 3 * n {
        return None;
    }
    let mut d = 3;
    for _ in 0..n {
        out.push(Neighbour {
            bn: field(&t[d..], 0, 4),
            channel: field(&t[d..], 4, 12),
            param: i32::from(t[d + 2]),
            bs_id: -1,
            rsw_id: -1,
        });
        d += 3;
    }
    let mut ci = 0;
    while t.len() >= d + 2 {
        let (iei, il) = (t[d], usize::from(t[d + 1]));
        d += 2;
        if il > t.len() - d {
            break;
        }
        if iei == 0x02 {
            let mut k = 0;
            while k + 1 < il && ci < out.len() {
                (out[ci].bs_id, out[ci].rsw_id) = cell_id(&t[d + k..], 0);
                k += 2;
                ci += 1;
            }
        }
        d += il;
    }
    Some(out)
}
