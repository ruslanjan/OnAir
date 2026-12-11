// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRaWAN regional channel plans (RP002-1.0.x: EU863-870, US902-928, AU915-928, AS923-1..4, EU433) and the MAC layer of a
//! PHY payload (TS001 L2 1.0.4 chapters 4 and 5 with the 1.1 additions; DevAddr types of TS002 6.1). Nothing is decrypted and
//! no MIC is checked. Port of core/src/lorawan/lorawan_plan.cpp.

use crate::util::{hex, le32, le64};

mod builder;
mod mac;

pub use builder::*;
pub use mac::*;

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

#[cfg(test)]
mod tests;
