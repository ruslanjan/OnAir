// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LoRaWAN MAC commands (LoRaWAN 1.0.4 / 1.1 clause 5) of a frame: FOpts or an unencrypted port 0 payload.

use super::{le32, Lorawan};
use crate::abi::S256;
use crate::cfn::format_f;
use crate::lorawan_names::{mac_def, mac_name, MACS};

/// The FOpts MAC commands: their names, and the values of the ones that say something about the device or the link.
pub(super) fn mac_commands(p: &[u8], uplink: bool, lw: &mut Lorawan) {
    let n = p.len();
    let mut i = 0usize;
    while i < n {
        let cid = p[i];
        if cid >= 0x80 {
            lw.push_mac(|w| mac_name(w, cid, uplink)); // proprietary: its length is unknown
            return;
        }
        let d = mac_def(cid);
        let len: i32 = match d {
            None => -1,
            Some(d) => (if uplink { d.up_len } else { d.down_len }) as i32,
        };
        if len < 0 {
            lw.push_mac(|w| {
                mac_name(w, cid, uplink);
                w.str(" (unknown: 1.1 encrypted FOpts?)");
            });
            return;
        }
        let d = d.unwrap_or(&MACS[0]);
        let name = if uplink { d.up } else { d.down };
        if i + 1 + len as usize > n {
            lw.push_mac(|w| {
                w.str(name);
                w.str(" (truncated)");
            });
            return;
        }
        lw.push_mac(|w| w.str(name));
        let a = &p[i + 1..];
        let mut v = S256::default();
        if uplink && cid == 0x06 {
            let margin = if a[1] & 0x20 != 0 { (a[1] & 0x3F) as i32 - 64 } else { (a[1] & 0x3F) as i32 };
            lw.dev_status_battery = a[0] as i32;
            lw.dev_status_margin = margin;
            v.write(|w| {
                if a[0] == 0 {
                    w.str("external power, margin ");
                } else if a[0] == 255 {
                    w.str("battery unknown, margin ");
                } else {
                    w.str("battery ");
                    w.fixed(format_f, 0, a[0] as f64 * 100.0 / 254.0);
                    w.str(" %, margin ");
                }
                w.idec(margin as i64);
                w.str(" dB");
            });
        } else if uplink && cid == 0x03 && len == 1 {
            // LinkADRAns status bits (layout as in core/src/lorawan/lorawan_plan.cpp)
            v.write(|w| {
                w.str(if a[0] & 4 != 0 { "power ok " } else { "power rejected " });
                w.str(if a[0] & 2 != 0 { "rate ok " } else { "rate rejected " });
                w.str(if a[0] & 1 != 0 { "mask ok" } else { "mask rejected" });
            });
        } else if uplink && matches!(cid, 0x05 | 0x07 | 0x0A) {
            v.write(|w| {
                w.str(name);
                w.str(" 0x");
                w.hex(a[0] as u64, 2, true);
            });
        } else if uplink && cid == 0x01 {
            v.write(|w| {
                w.str("LoRaWAN 1.");
                w.idec((a[0] & 15) as i64);
            });
        } else if !uplink && cid == 0x02 {
            v.write(|w| {
                w.str("margin ");
                w.idec(a[0] as i64);
                w.str(" dB, ");
                w.idec(a[1] as i64);
                w.str(" gateways");
            });
        } else if !uplink && cid == 0x03 {
            v.write(|w| {
                w.str("DR");
                w.idec((a[0] >> 4) as i64);
                w.str(", TX power ");
                w.idec((a[0] & 15) as i64);
                w.str(", channel mask 0x");
                w.hex((a[1] as u64) | (a[2] as u64) << 8, 4, true);
            });
        } else if !uplink && cid == 0x0D {
            v.write(|w| {
                w.str("GPS time ");
                w.udec(le32(a) as u64);
                w.str(" s");
            });
        } else if !uplink && cid == 0x07 && len == 5 {
            // NewChannelReq: channel index, frequency (units of 100 Hz, 3 bytes), data rate range (low nibble min, high nibble max)
            v.write(|w| {
                w.str("channel ");
                w.idec(a[0] as i64);
                w.str(", ");
                let hz = (a[1] as u64 | (a[2] as u64) << 8 | (a[3] as u64) << 16) * 100;
                w.fixed(format_f, 4, hz as f64 / 1e6);
                w.str(" MHz, DR");
                w.idec((a[4] & 15) as i64);
                w.str(" - DR");
                w.idec((a[4] >> 4) as i64);
            });
        } else if !uplink && cid == 0x08 && len == 1 {
            v.write(|w| {
                w.str("RX1 delay ");
                w.idec(if a[0] & 15 == 0 { 1 } else { (a[0] & 15) as i64 });
                w.str(" s");
            });
        } else if !uplink && cid == 0x04 && len == 1 {
            v.write(|w| {
                w.str("max duty cycle 1/");
                w.udec(1u64 << (a[0] & 15));
            });
        } else if len > 0 {
            // no layout decoded here (RXParamSetupReq, DlChannelReq, TxParamSetupReq, answers): the argument bytes as hex, not guessed
            v.write(|w| {
                w.str("0x");
                for b in &a[..len as usize] {
                    w.hex(*b as u64, 2, true);
                }
            });
        }
        if v.len != 0 {
            let prev = lw.mac_detail;
            lw.mac_detail.write(|w| {
                w.bytes(prev.as_bytes());
                if prev.len != 0 {
                    w.str(", ");
                }
                w.bytes(v.as_bytes());
            });
        }
        i += 1 + len as usize;
    }
}
