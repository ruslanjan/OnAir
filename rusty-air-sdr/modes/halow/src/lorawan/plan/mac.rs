// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LoRaWAN regional channel plans (RP002-1.0.x: EU863-870, US902-928, AU915-928, AS923-1..4, EU433) and the MAC layer of a
// PHY payload (TS001 L2 1.0.4 chapters 4 and 5 with the 1.1 additions; DevAddr types of TS002 6.1). Nothing is decrypted and
// no MIC is checked. Port of core/src/lorawan/lorawan_plan.cpp.

use super::*;

pub fn mac_command_name(cid: u8, up: bool) -> String {
    if cid >= 0x80 {
        return format!("proprietary 0x{cid:02X}");
    }
    let (u, d) = match cid {
        0x01 => ("ResetInd", "ResetConf"),
        0x02 => ("LinkCheckReq", "LinkCheckAns"),
        0x03 => ("LinkADRAns", "LinkADRReq"),
        0x04 => ("DutyCycleAns", "DutyCycleReq"),
        0x05 => ("RXParamSetupAns", "RXParamSetupReq"),
        0x06 => ("DevStatusAns", "DevStatusReq"),
        0x07 => ("NewChannelAns", "NewChannelReq"),
        0x08 => ("RXTimingSetupAns", "RXTimingSetupReq"),
        0x09 => ("TxParamSetupAns", "TxParamSetupReq"),
        0x0A => ("DlChannelAns", "DlChannelReq"),
        0x0B => ("RekeyInd", "RekeyConf"),
        0x0C => ("ADRParamSetupAns", "ADRParamSetupReq"),
        0x0D => ("DeviceTimeReq", "DeviceTimeAns"),
        0x0E => ("CID 0x0E", "ForceRejoinReq"),
        0x0F => ("RejoinParamSetupAns", "RejoinParamSetupReq"),
        0x10 => ("PingSlotInfoReq", "PingSlotInfoAns"),
        0x11 => ("PingSlotChannelAns", "PingSlotChannelReq"),
        0x12 => ("BeaconTimingReq", "BeaconTimingAns"),
        0x13 => ("BeaconFreqAns", "BeaconFreqReq"),
        _ => return format!("CID 0x{cid:02X}"),
    };
    (if up { u } else { d }).to_owned()
}

/// Bytes after the CID, or None for a size this parser does not know.
pub(super) fn mac_len(cid: u8, up: bool) -> Option<usize> {
    let (u, d): (i32, i32) = match cid {
        0x01 => (1, 1),
        0x02 => (0, 2),
        0x03 => (1, 4),
        0x04 => (0, 1),
        0x05 => (1, 4),
        0x06 => (2, 0),
        0x07 => (1, 5),
        0x08 => (0, 1),
        0x09 => (0, 1),
        0x0A => (1, 4),
        0x0B => (1, 1),
        0x0C => (0, 1),
        0x0D => (0, 5),
        0x0E => (-1, 2),
        0x0F => (1, 1),
        0x10 => (1, 0),
        0x11 => (1, 5),
        0x12 => (0, 3),
        0x13 => (1, 3),
        _ => (-1, -1),
    };
    let v = if up { u } else { d };
    (v >= 0).then_some(v as usize)
}

pub(super) fn mac_detail(cid: u8, up: bool, d: &[u8]) -> String {
    let n = d.len();
    match (cid, up, n) {
        (0x06, true, 2) => {
            let margin = (((d[1] & 0x3F) ^ 0x20) as i32) - 0x20;
            match d[0] {
                0 => format!("external power, margin {margin} dB"),
                255 => format!("battery unknown, margin {margin} dB"),
                b => format!(
                    "battery {} %, margin {margin} dB",
                    ((b as f64 - 1.0) * 100.0 / 253.0).round() as i32
                ),
            }
        }
        (0x02, false, 2) => format!("margin {} dB, {} gateways", d[0], d[1]),
        (0x03, false, 4) => format!(
            "DR{}, TXPower {}, mask 0x{:04X}, NbTrans {}",
            d[0] >> 4,
            d[0] & 15,
            u16::from(d[1]) | u16::from(d[2]) << 8,
            d[3] & 15
        ),
        (0x03, true, 1) => format!(
            "{}{}{}",
            if d[0] & 4 != 0 {
                "power ok "
            } else {
                "power rejected "
            },
            if d[0] & 2 != 0 {
                "rate ok "
            } else {
                "rate rejected "
            },
            if d[0] & 1 != 0 {
                "mask ok"
            } else {
                "mask rejected"
            }
        ),
        (0x07, false, 5) => format!(
            "channel {}, {:.4} MHz, DR{} - DR{}",
            d[0],
            (u32::from(d[1]) | u32::from(d[2]) << 8 | u32::from(d[3]) << 16) as f64 * 100.0 / 1e6,
            d[4] & 15,
            d[4] >> 4
        ),
        (0x08, false, 1) => format!("RX1 delay {} s", if d[0] & 15 == 0 { 1 } else { d[0] & 15 }),
        (0x0D, false, 5) => format!("GPS time {} s", le32(d)),
        (0x04, false, 1) => format!("max duty cycle 1/{}", 1u32 << (d[0] & 15)),
        _ => String::new(),
    }
}
