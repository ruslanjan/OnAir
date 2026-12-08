// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRaWAN regional channel plans (RP002-1.0.x: EU863-870, US902-928, AU915-928, AS923-1..4, EU433) and the MAC layer of a
//! PHY payload (TS001 L2 1.0.4 chapters 4 and 5 with the 1.1 additions; DevAddr types of TS002 6.1). Nothing is decrypted and
//! no MIC is checked. Port of core/src/lorawan/lorawan_plan.cpp.

use crate::util::{hex, le32, le64};

pub const EU868: usize = 0;
pub const US915: usize = 1;
pub const AU915: usize = 2;
pub const AS923_1: usize = 3;
pub const AS923_2: usize = 4;
pub const AS923_3: usize = 5;
pub const AS923_4: usize = 6;
pub const EU433: usize = 7;
pub const PLANS: usize = 8;

pub const PLAN_NAMES: [&str; PLANS] = [
    "EU868", "US915", "AU915", "AS923-1", "AS923-2", "AS923-3", "AS923-4", "EU433",
];

/// One channel of a plan.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanChannel {
    pub mhz: f64,
    pub bw_khz: f64,
    pub uplink: bool,
    pub downlink: bool,
    /// A join channel every device knows.
    pub dflt: bool,
    /// US915 / AU915 sub-band 1..8; 0 none.
    pub sub_band: u32,
}

/// The frequency a plan is centred on when the radio's own is not known.
pub fn plan_centre_mhz(plan: usize) -> f64 {
    match plan {
        US915 => 904.6,
        AU915 => 917.5,
        AS923_1 => 923.9,
        AS923_2 => 922.1,
        AS923_3 => 917.3,
        AS923_4 => 918.0,
        EU433 => 433.9,
        _ => 868.3,
    }
}

/// All channels of a plan, ascending.
pub fn plan_channels(plan: usize) -> Vec<PlanChannel> {
    let mut v = Vec::new();
    let mut add = |mhz: f64, bw: f64, up: bool, down: bool, dflt: bool, sb: u32| {
        v.push(PlanChannel {
            mhz,
            bw_khz: bw,
            uplink: up,
            downlink: down,
            dflt,
            sub_band: sb,
        })
    };
    match plan {
        EU868 => {
            for f in [867.1, 867.3, 867.5, 867.7, 867.9] {
                add(f, 125.0, true, true, false, 0);
            }
            for f in [868.1, 868.3, 868.5] {
                add(f, 125.0, true, true, true, 0);
            }
            add(868.3, 250.0, true, true, false, 0);
            add(869.525, 125.0, false, true, false, 0);
        }
        US915 | AU915 => {
            let (base, b500) = if plan == US915 {
                (902.3, 903.0)
            } else {
                (915.2, 915.9)
            };
            for n in 0..64 {
                add(base + 0.2 * n as f64, 125.0, true, false, false, n / 8 + 1);
            }
            for n in 0..8 {
                add(b500 + 1.6 * n as f64, 500.0, true, false, false, n + 1);
            }
            for n in 0..8 {
                add(923.3 + 0.6 * n as f64, 500.0, false, true, false, 0);
            }
        }
        AS923_1 | AS923_2 | AS923_3 | AS923_4 => {
            let off = match plan {
                AS923_1 => 0.0,
                AS923_2 => -1.8,
                AS923_3 => -6.6,
                _ => -5.9,
            };
            add(923.2 + off, 125.0, true, true, true, 0);
            add(923.4 + off, 125.0, true, true, true, 0);
            for f in [923.6, 923.8, 924.0, 924.2, 924.4, 924.6] {
                add(f + off, 125.0, true, true, false, 0);
            }
            add(923.2 + off, 250.0, true, true, false, 0);
        }
        EU433 => {
            add(433.175, 125.0, true, true, true, 0);
            add(433.375, 125.0, true, true, true, 0);
            add(433.575, 125.0, true, true, true, 0);
            add(433.175, 250.0, true, true, false, 0);
            add(434.665, 125.0, false, true, false, 0);
        }
        _ => {}
    }
    v.sort_by(|a, b| a.mhz.total_cmp(&b.mhz).then(a.bw_khz.total_cmp(&b.bw_khz)));
    v
}

/// The channels to search: sub-band 0 = all; `downlinks` false drops the channels only gateways use.
pub fn select_channels(plan: usize, sub_band: u32, downlinks: bool) -> Vec<PlanChannel> {
    plan_channels(plan)
        .into_iter()
        .filter(|c| c.uplink || downlinks)
        .filter(|c| {
            !((plan == US915 || plan == AU915)
                && c.uplink
                && sub_band > 0
                && c.sub_band != sub_band)
        })
        .collect()
}

/// The spreading factors the plan's data rates use on a bandwidth.
pub fn plan_sf_range(plan: usize, bw_khz: f64, downlink: bool) -> (u32, u32) {
    let usau = plan == US915 || plan == AU915;
    if bw_khz >= 400.0 {
        return if downlink { (7, 12) } else { (8, 8) };
    }
    if bw_khz >= 200.0 {
        return (7, 7);
    }
    (7, if usau && !downlink { 10 } else { 12 })
}

/// The FSK (DR7) channel networks use: EU868 868.8 MHz and AS923-1 924.8 MHz (The Things Network's plans); none elsewhere.
pub fn plan_fsk_channels_mhz(plan: usize) -> Vec<f64> {
    match plan {
        EU868 => vec![868.8],
        AS923_1 => vec![924.8],
        _ => Vec::new(),
    }
}

// ---------------------------------------------------------------- MAC layer

pub const MTYPE_NAMES: [&str; 8] = [
    "Join request",
    "Join accept",
    "Unconfirmed up",
    "Unconfirmed down",
    "Confirmed up",
    "Confirmed down",
    "Rejoin request",
    "Proprietary",
];

pub fn eui(v: u64) -> String {
    format!("{v:016X}")
}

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
fn mac_len(cid: u8, up: bool) -> Option<usize> {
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

fn mac_detail(cid: u8, up: bool, d: &[u8]) -> String {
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

#[derive(Clone, Debug, Default)]
pub struct MacCommand {
    pub cid: u8,
    pub name: String,
    pub detail: String,
    pub data: Vec<u8>,
}

/// A parsed PHY payload.
#[derive(Clone, Debug, Default)]
pub struct Frame {
    pub ok: bool,
    pub why: String,
    pub mtype: i32,
    pub uplink: bool,
    pub confirmed: bool,
    pub dev_addr: u32,
    pub addr_type: i32,
    pub nwk_id: u32,
    pub adr: bool,
    pub adr_ack_req: bool,
    pub ack: bool,
    pub class_b: bool,
    pub fpending: bool,
    pub fopts_len: usize,
    pub fcnt: u16,
    pub fport: i32,
    pub frm_len: usize,
    pub mac: Vec<MacCommand>,
    pub mac_in_payload: bool,
    pub mic: u32,
    pub join_eui: u64,
    pub dev_eui: u64,
    pub dev_nonce: u16,
    pub rejoin_type: i32,
    pub net_id: u32,
    pub join_accept_cflist: bool,
    pub flags: String,
    pub summary: String,
}

/// Parses a LoRaWAN PHY payload.
pub fn parse(p: &[u8]) -> Frame {
    let n = p.len();
    let mut f = Frame {
        mtype: -1,
        fport: -1,
        addr_type: -1,
        rejoin_type: -1,
        uplink: true,
        ..Frame::default()
    };
    let fail = |mut f: Frame, why: &str| {
        f.ok = false;
        f.why = why.to_owned();
        f
    };
    if n < 5 {
        return fail(f, "too short");
    }
    f.mtype = i32::from(p[0] >> 5);
    if (p[0] >> 2) & 7 != 0 {
        return fail(f, "RFU bits of MHDR set");
    }
    if p[0] & 3 != 0 {
        return fail(f, "unknown major version");
    }
    f.uplink = matches!(f.mtype, 0 | 2 | 4 | 6);
    f.confirmed = matches!(f.mtype, 4 | 5);
    if f.mtype != 7 {
        f.mic = u32::from_be_bytes([p[n - 4], p[n - 3], p[n - 2], p[n - 1]]);
    }
    match f.mtype {
        0 => {
            if n != 23 {
                return fail(f, "join request must be 23 bytes");
            }
            f.join_eui = le64(&p[1..]);
            f.dev_eui = le64(&p[9..]);
            f.dev_nonce = u16::from(p[17]) | u16::from(p[18]) << 8;
            f.ok = true;
            f.summary = format!(
                "JoinEUI {} DevEUI {} DevNonce {}",
                eui(f.join_eui),
                eui(f.dev_eui),
                f.dev_nonce
            );
            return f;
        }
        1 => {
            if n != 17 && n != 33 {
                return fail(f, "join accept must be 17 or 33 bytes");
            }
            f.join_accept_cflist = n == 33;
            f.ok = true;
            f.summary = format!(
                "join accept, {} bytes encrypted{}",
                n - 1,
                if f.join_accept_cflist {
                    " (with a channel list)"
                } else {
                    ""
                }
            );
            return f;
        }
        6 => {
            if n < 19 {
                return fail(f, "rejoin request too short");
            }
            f.rejoin_type = i32::from(p[1]);
            if (f.rejoin_type == 0 || f.rejoin_type == 2) && n == 19 {
                f.net_id = u32::from(p[2]) | u32::from(p[3]) << 8 | u32::from(p[4]) << 16;
                f.dev_eui = le64(&p[5..]);
                f.dev_nonce = u16::from(p[13]) | u16::from(p[14]) << 8;
            } else if f.rejoin_type == 1 && n == 24 {
                f.join_eui = le64(&p[2..]);
                f.dev_eui = le64(&p[10..]);
                f.dev_nonce = u16::from(p[18]) | u16::from(p[19]) << 8;
            } else {
                return fail(f, "rejoin request of the wrong size");
            }
            f.ok = true;
            f.summary = format!(
                "rejoin type {}, DevEUI {}, RJcount {}",
                f.rejoin_type,
                eui(f.dev_eui),
                f.dev_nonce
            );
            return f;
        }
        7 => {
            f.ok = true;
            f.summary = format!("proprietary, {} bytes", n - 1);
            f.frm_len = n - 1;
            return f;
        }
        _ => {}
    }
    if n < 12 {
        return fail(f, "data frame too short");
    }
    f.dev_addr = le32(&p[1..]);
    let fc = p[5];
    f.adr = fc & 0x80 != 0;
    f.ack = fc & 0x20 != 0;
    f.fopts_len = usize::from(fc & 15);
    if f.uplink {
        f.adr_ack_req = fc & 0x40 != 0;
        f.class_b = fc & 0x10 != 0;
    } else {
        f.fpending = fc & 0x10 != 0;
    }
    f.fcnt = u16::from(p[6]) | u16::from(p[7]) << 8;
    let fhdr_end = 8 + f.fopts_len;
    if fhdr_end > n - 4 {
        return fail(f, "FOpts longer than the frame");
    }
    const ID_BITS: [u32; 8] = [6, 6, 9, 11, 12, 13, 15, 17];
    const ADDR_BITS: [u32; 8] = [25, 24, 20, 17, 15, 13, 10, 7];
    let mut t = 0usize;
    while t < 7 && (f.dev_addr >> (31 - t)) & 1 != 0 {
        t += 1;
    }
    f.addr_type = t as i32;
    f.nwk_id = (f.dev_addr >> ADDR_BITS[t]) & ((1u32 << ID_BITS[t]) - 1);
    let mut i = 8;
    while i < fhdr_end {
        let cid = p[i];
        i += 1;
        let mut c = MacCommand {
            cid,
            name: mac_command_name(cid, f.uplink),
            ..MacCommand::default()
        };
        let len = if cid >= 0x80 {
            None
        } else {
            mac_len(cid, f.uplink)
        };
        match len {
            Some(l) if i + l <= fhdr_end => {
                c.data = p[i..i + l].to_vec();
                c.detail = mac_detail(cid, f.uplink, &p[i..i + l]);
                i += l;
                f.mac.push(c);
            }
            _ => {
                f.mac.push(c);
                break;
            }
        }
    }
    let mic_at = n - 4;
    if mic_at > fhdr_end {
        f.fport = i32::from(p[fhdr_end]);
        f.frm_len = mic_at - fhdr_end - 1;
        f.mac_in_payload = f.fport == 0;
    }
    let mut fl: Vec<&str> = Vec::new();
    for (on, s) in [
        (f.adr, "ADR"),
        (f.adr_ack_req, "ADRAckReq"),
        (f.ack, "ACK"),
        (f.class_b, "ClassB"),
        (f.fpending, "FPending"),
    ] {
        if on {
            fl.push(s);
        }
    }
    f.flags = fl.join(", ");
    f.ok = true;
    let mut s = format!("DevAddr {:08X} FCnt {}", f.dev_addr, f.fcnt);
    if f.fport >= 0 {
        s += &format!(" FPort {}, {} bytes", f.fport, f.frm_len);
    }
    if !f.mac.is_empty() {
        let names: Vec<&str> = f.mac.iter().map(|m| m.name.as_str()).collect();
        s += &format!(" [{}]", names.join(", "));
    }
    f.summary = s;
    f
}

// ---------------------------------------------------------------- builders (test signal)

#[derive(Clone, Debug, Default)]
pub struct Build {
    pub mtype: u8,
    pub dev_addr: u32,
    pub adr: bool,
    pub adr_ack_req: bool,
    pub ack: bool,
    pub fpending: bool,
    pub fcnt: u16,
    pub fopts: Vec<u8>,
    pub fport: Option<u8>,
    pub frm: Vec<u8>,
    pub mic: u32,
}

pub fn build(b: &Build) -> Vec<u8> {
    let mut v = vec![(b.mtype & 7) << 5];
    let up = b.mtype == 2 || b.mtype == 4;
    v.extend_from_slice(&b.dev_addr.to_le_bytes());
    let fl = b.fopts.len().min(15);
    v.push(
        (if b.adr { 0x80 } else { 0 })
            | (if up && b.adr_ack_req { 0x40 } else { 0 })
            | (if b.ack { 0x20 } else { 0 })
            | (if !up && b.fpending { 0x10 } else { 0 })
            | fl as u8,
    );
    v.extend_from_slice(&b.fcnt.to_le_bytes());
    v.extend_from_slice(&b.fopts[..fl]);
    if let Some(port) = b.fport {
        v.push(port);
        v.extend_from_slice(&b.frm);
    }
    v.extend_from_slice(&b.mic.to_be_bytes());
    v
}

pub fn build_join_request(join_eui: u64, dev_eui: u64, nonce: u16, mic: u32) -> Vec<u8> {
    let mut v = vec![0u8];
    v.extend_from_slice(&join_eui.to_le_bytes());
    v.extend_from_slice(&dev_eui.to_le_bytes());
    v.extend_from_slice(&nonce.to_le_bytes());
    v.extend_from_slice(&mic.to_be_bytes());
    v
}

pub fn build_join_accept(total: usize, seed: u8) -> Vec<u8> {
    let mut v = vec![0x20u8];
    let mut x = u32::from(seed)
        .wrapping_mul(2_654_435_761)
        .wrapping_add(12345);
    while v.len() < total {
        x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        v.push((x >> 24) as u8);
    }
    v
}

/// Made-up bytes standing for an encrypted payload.
pub fn noise_bytes(n: usize, seed: u32) -> Vec<u8> {
    let mut x = seed.wrapping_mul(2_654_435_761).wrapping_add(1);
    (0..n)
        .map(|_| {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (x >> 24) as u8
        })
        .collect()
}

/// One line of the frame for logs.
pub fn describe(p: &[u8]) -> String {
    let f = parse(p);
    if f.ok {
        format!("{}: {}", MTYPE_NAMES[(f.mtype & 7) as usize], f.summary)
    } else {
        format!("not LoRaWAN ({}): {}", f.why, hex(p))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_data_and_join() {
        let b = Build {
            mtype: 4,
            dev_addr: 0x260B1234,
            fcnt: 7,
            fport: Some(10),
            frm: noise_bytes(11, 4),
            fopts: vec![0x06, 0x4F, 0x0A, 0x02],
            mic: 0x55AA55AA,
            adr: true,
            adr_ack_req: true,
            ..Build::default()
        };
        let f = parse(&build(&b));
        assert!(f.ok);
        assert_eq!(f.dev_addr, 0x260B1234);
        assert_eq!(f.fcnt, 7);
        assert_eq!(f.fport, 10);
        assert_eq!(f.frm_len, 11);
        assert_eq!(f.mic, 0x55AA55AA);
        assert_eq!(f.mac.len(), 2);
        assert_eq!(f.mac[0].name, "DevStatusAns");
        assert_eq!(f.mac[0].detail, "battery 31 %, margin 10 dB");
        assert_eq!(f.mac[1].name, "LinkCheckReq");
        assert_eq!(f.flags, "ADR, ADRAckReq");
        assert_eq!(f.addr_type, 0);
        assert_eq!(f.nwk_id, 0x13);
        let j = parse(&build_join_request(1, 0x70B3D57ED0123456, 0x4A2B, 9));
        assert!(j.ok && j.mtype == 0 && j.dev_eui == 0x70B3D57ED0123456 && j.dev_nonce == 0x4A2B);
        assert!(parse(&build_join_accept(17, 3)).ok);
        assert!(!parse(&[0x40, 1, 2]).ok);
        assert!(!parse(&[0x44, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]).ok);
        assert_eq!(plan_channels(US915).len(), 80);
        assert_eq!(select_channels(US915, 2, false).len(), 9);
    }
}
