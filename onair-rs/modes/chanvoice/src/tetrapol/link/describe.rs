// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One line of text for a TSDU and for the VCH, CD, PCH and RCH blocks.

use super::*;

/// One TSDU as a line of text, and the key reference when it carries one.
pub fn describe_tsdu(t: &[u8]) -> (String, i32) {
    let Some(&c) = t.first() else {
        return (String::new(), -1);
    };
    let len = t.len();
    let mut key = -1;
    let mut o = codop_name(c).map_or_else(
        || format!("codop 0x{c:02x} (not in the public PAS)"),
        String::from,
    );
    let done = match c {
        0x90 => parse_sys_info(t).map(|s| {
            if s.disconnected {
                let _ = write!(
                    o,
                    ": cell disconnected (mode {}), BN {} cell {}/{}, channel {}",
                    s.mode, s.bn_id, s.bs_id, s.rsw_id, s.channel_id
                );
            } else {
                let _ = write!(
                    o,
                    ": country {} system {} LA {} BN {} cell {}/{} cell BN 0x{:03x}, mux type {}, U scramble {}",
                    s.country,
                    s.system_id,
                    s.loc_area,
                    s.bn_id,
                    s.bs_id,
                    s.rsw_id,
                    s.cell_bn,
                    s.mux_type(),
                    s.u_scramble
                );
            }
        }),
        0x94 => parse_neighbours(t).map(|v| {
            let _ = write!(o, ": {} adjacent cells:", v.len());
            for n in &v {
                let _ = write!(o, " ch {} BN {}", n.channel, n.bn);
                if n.bs_id >= 0 {
                    let _ = write!(o, " cell {}/{}", n.bs_id, n.rsw_id);
                }
                o.push(';');
            }
        }),
        0x55 | 0x5b if len >= 5 => {
            let _ = write!(o, ": {}group {} coverage 0x{:02x}", mode_text(t[1]), field(&t[1..], 4, 12), t[3]);
            if c != 0x5b && len >= 9 {
                let _ = write!(o, " channel {} U scramble {} D scramble {}", field(&t[4..], 4, 12), t[6], t[7]);
                key = i32::from(t[8]);
            } else if c == 0x5b {
                key = i32::from(t[4]);
            }
            Some(())
        }
        0x3e => {
            let mut i = 1;
            while i < len {
                let iei = t[i];
                i += 1;
                if iei == IEI_KEY_REFERENCE && i < len {
                    key = i32::from(t[i]);
                    i += 1;
                } else if iei == IEI_KEY_OF_CALL && i < len {
                    o += " (a key of the call is present, never read)";
                    i += 1 + usize::from(t[i]);
                } else {
                    break;
                }
            }
            Some(())
        }
        0x34 if len >= 7 => {
            let _ = write!(
                o,
                ": call type 0x{:02x} channel {} U scramble {} D scramble {}",
                t[1],
                field(&t[2..], 4, 12),
                t[4],
                t[5]
            );
            key = i32::from(t[6]);
            Some(())
        }
        0x60 if len >= 6 => {
            let _ = write!(o, ": channel {} U scramble {} D scramble {}", field(&t[2..], 4, 12), t[4], t[5]);
            Some(())
        }
        0x31 => Some(()),
        0x32 | 0x53 | 0x23 => {
            if len >= 2 {
                let (a, _) = address_text(&t[1..]);
                o += &format!(": from {a}");
            }
            Some(())
        }
        0x59 if len >= 5 => {
            let _ = write!(o, ": {}group {} coverage 0x{:02x} cause {}", mode_text(t[1]), field(&t[1..], 4, 12), t[3], t[4]);
            Some(())
        }
        0x49 | 0x4a if len >= 5 => {
            let _ = write!(o, ": priority {} message ref {}", (t[1] >> 4) & 15, (u32::from(t[2]) << 8) | u32::from(t[3]));
            key = i32::from(t[4]);
            if c == 0x4a {
                if t[4] & 15 == 0 {
                    o += &format!(", data {}", hex(&t[5..]));
                } else {
                    let _ = write!(o, ", {} data bytes (encrypted, not shown)", len - 5);
                }
                // the key text is added below
            }
            Some(())
        }
        0x46 | 0x45 | 0x42 | 0x4b | 0x77 | 0x67 => {
            if len > 1 {
                o += &format!(": {}", hex(&t[1..]));
            }
            Some(())
        }
        0x0c | 0x08 | 0x09 | 0x10 | 0x0f | 0x58 | 0x48 => {
            if len >= 2 {
                let _ = write!(o, ": cause {}", t[1]);
            }
            Some(())
        }
        0x22 if len >= 9 => {
            o += &format!(": {}", address_text(&t[4..]).0);
            Some(())
        }
        _ => None,
    };
    if done.is_none() && len > 1 {
        o += &format!(": {}", hex(&t[1..len.min(41)]));
    }
    if key >= 0 {
        o += &format!(" {}", key_text(key));
    }
    (o, key)
}

pub fn describe_vch(d: &[u8]) -> String {
    let Some(&c) = d.first() else {
        return String::new();
    };
    const N: [&str; 5] = [
        "D_CHANNEL_FREE",
        "D_FORCED_LISTENING",
        "D_VOICE_STUFFING",
        "D_START_SPEECH",
        "D_VOICE_STUFFING_2",
    ];
    let mut o = match c {
        0..=4 => N[usize::from(c)].to_string(),
        0x10 => "U_START_SPEECH".into(),
        0x11 => "U_END_SPEECH_1".into(),
        0x12 => "U_END_SPEECH_2".into(),
        0x13 => "U_END_SPEECH_3".into(),
        _ => format!("VCH codop 0x{c:02x}"),
    };
    if (c == 2 || c == 3) && d.len() >= 3 {
        let _ = write!(o, ": transmit priority {}", d[2]);
    }
    o
}

/// A UI_CD LSDU as text, and the talking party when it names one.
pub fn describe_cd(d: &[u8]) -> (String, Option<String>) {
    let Some(&c) = d.first() else {
        return (String::new(), None);
    };
    const N: [&str; 7] = [
        "",
        "TP_ADDRESS",
        "TP_ALIAS",
        "AMBIENCE_LISTENING",
        "TP_ADDRESS_CHIF",
        "TP_ADDRESS_INHIB",
        "TP_ADDRESS_CHIF_INHIB",
    ];
    let mut o = if (1..=6).contains(&c) {
        N[usize::from(c)].to_string()
    } else {
        format!("CD codop 0x{c:02x}")
    };
    let n = d.len();
    let mut who = None;
    if matches!(c, 1 | 4 | 5 | 6) && n >= 7 {
        let (a, _) = address_text(&d[2..]);
        let _ = write!(o, ": talking party {a} (modifier {})", d[1] >> 4);
        who = Some(a);
    } else if c == 2 && n >= 3 {
        let al: String = d[2..n.min(11)]
            .iter()
            .map(|&b| {
                if (32..127).contains(&b) {
                    char::from(b)
                } else {
                    '.'
                }
            })
            .collect();
        o += &format!(": alias {al}");
        who = Some(al);
    } else if n > 1 {
        o += &format!(": {}", hex(&d[1..]));
    }
    (o, who)
}

pub fn is_stuffing(b: &[u8]) -> bool {
    b.len() == 8 && b[0] == 0x70 && b[1] == 0x00 && b[2] == CMD_UI && !fcs_ok(b)
}

pub fn describe_pch(b: &[u8]) -> String {
    if b.len() != 16 {
        return String::new();
    }
    let mut paged = Vec::new();
    for i in 0..4 {
        let a = &b[8 + 2 * i..];
        let (y, x) = (field(a, 1, 3), field(a, 4, 12));
        if y == 7 && x == 0 {
            continue;
        }
        paged.push(rti_text(field(a, 0, 1), y, x));
    }
    let any = b[..8].iter().any(|&v| v != 0);
    if paged.is_empty() && !any {
        return String::new();
    }
    let mut o = format!("PCH: activation bitmap {}", hex(&b[..8]));
    if !paged.is_empty() {
        o += &format!(", paged {}", paged.join(", "));
    }
    o
}

pub fn describe_rch(b: &[u8]) -> Option<String> {
    if b.len() != 8 || !fcs_ok(b) {
        return None;
    }
    let mut v = Vec::new();
    for i in 0..3 {
        let a = &b[2 * i..];
        let (z, y, x) = (field(a, 0, 1), field(a, 1, 3), field(a, 4, 12));
        if z == 0 && y == 7 && x == 0 {
            continue;
        }
        if z == 1 {
            v.push(match y {
                4 => "NACK (noise)".to_string(),
                5 => "NACK (collision)".to_string(),
                _ => "NACK".to_string(),
            });
        } else {
            v.push(format!("ACK {}", rti_text(z, y, x)));
        }
    }
    Some(if v.is_empty() {
        String::new()
    } else {
        format!("RCH: {}", v.join(", "))
    })
}
