// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! IEEE 802.15.4 / Zigbee frame layers, receive only (no decryption, no keys): the 2.4 GHz spreading table, channel numbers, the MAC
//! header (frame type, security, PAN IDs, short and extended addresses, sequence number, frame version), MAC commands, the Zigbee
//! beacon payload, the Zigbee NWK header and the APS header where the NWK payload is not encrypted, the vendor of an extended
//! address. Port of core/src/zigbee/zigbee_proto.cpp, with the frame builders used by the test signal.

use crate::util::{crc16_kermit, le16, le32, le64};

mod build;
mod parser;

pub use build::*;
pub use parser::*;

/// Channels 11 - 26: 2405 + 5 (k - 11) MHz.
pub const FIRST_CHANNEL: i32 = 11;
pub const LAST_CHANNEL: i32 = 26;
pub fn channel_mhz(ch: i32) -> f64 {
    2405.0 + 5.0 * (ch - 11) as f64
}
/// The 2.4 GHz channel whose centre lies within 2.5 MHz, 0 when none.
pub fn channel_of(mhz: f64) -> i32 {
    if !mhz.is_finite() {
        return 0;
    }
    let k = ((mhz - 2405.0) / 5.0 + if mhz >= 2405.0 { 0.5 } else { -0.5 }) as i32;
    let ch = 11 + k;
    if (FIRST_CHANNEL..=LAST_CHANNEL).contains(&ch) && (mhz - channel_mhz(ch)).abs() < 2.5 {
        ch
    } else {
        0
    }
}
/// Sub-GHz BPSK channels coded 100 (868.3 MHz) and 101 - 110 (906 + 2 (k - 1) MHz).
pub const SUB_CHANNEL_BASE: i32 = 100;
pub fn sub_channel_mhz(code: i32) -> f64 {
    if code == SUB_CHANNEL_BASE {
        868.3
    } else {
        906.0 + 2.0 * (code - SUB_CHANNEL_BASE - 1) as f64
    }
}
pub fn sub_channel_of(mhz: f64) -> i32 {
    if (mhz - 868.3).abs() < 0.6 {
        return SUB_CHANNEL_BASE;
    }
    (1..=10)
        .map(|k| SUB_CHANNEL_BASE + k)
        .find(|&c| (mhz - sub_channel_mhz(c)).abs() < 1.0)
        .unwrap_or(0)
}
pub fn channel_code_of(mhz: f64) -> i32 {
    if mhz < 1000.0 {
        sub_channel_of(mhz)
    } else {
        channel_of(mhz)
    }
}
/// "11", "868 ch 0", "915 ch 4", "" for unknown.
pub fn channel_code_name(code: i32) -> String {
    if (FIRST_CHANNEL..=LAST_CHANNEL).contains(&code) {
        code.to_string()
    } else if code == SUB_CHANNEL_BASE {
        "868 ch 0".into()
    } else if (SUB_CHANNEL_BASE + 1..=SUB_CHANNEL_BASE + 10).contains(&code) {
        format!("915 ch {}", code - SUB_CHANNEL_BASE)
    } else {
        String::new()
    }
}

/// The 16 32-chip sequences of the 2.4 GHz O-QPSK PHY (IEEE 802.15.4-2006 table 24), chip c0 the most significant bit.
pub const CHIP_TABLE: [u32; 16] = [
    0xD9C3522E, 0xED9C3522, 0x2ED9C352, 0x22ED9C35, 0x522ED9C3, 0x3522ED9C, 0xC3522ED9, 0x9C3522ED,
    0x8C96077B, 0xB8C96077, 0x7B8C9607, 0x77B8C960, 0x077B8C96, 0x6077B8C9, 0x96077B8C, 0xC96077B8,
];

pub const BEACON: i32 = 0;
pub const DATA: i32 = 1;
pub const ACK: i32 = 2;
pub const COMMAND: i32 = 3;

pub fn frame_type_name(t: i32) -> &'static str {
    match t {
        0 => "Beacon",
        1 => "Data",
        2 => "Ack",
        3 => "MAC cmd",
        5 => "Multipurpose",
        6 => "Fragment",
        7 => "Extended",
        _ => "Reserved",
    }
}

pub fn mac_command_name(c: i32) -> &'static str {
    match c {
        1 => "Association request",
        2 => "Association response",
        3 => "Disassociation notification",
        4 => "Data request",
        5 => "PAN ID conflict notification",
        6 => "Orphan notification",
        7 => "Beacon request",
        8 => "Coordinator realignment",
        9 => "GTS request",
        _ => "Command",
    }
}

pub fn nwk_command_name(c: i32) -> &'static str {
    match c {
        1 => "Route request",
        2 => "Route reply",
        3 => "Network status",
        4 => "Leave",
        5 => "Route record",
        6 => "Rejoin request",
        7 => "Rejoin response",
        8 => "Link status",
        9 => "Network report",
        10 => "Network update",
        11 => "End device timeout request",
        12 => "End device timeout response",
        _ => "NWK command",
    }
}

pub fn profile_name(p: i32) -> &'static str {
    match p {
        0x0000 => "ZDO",
        0x0101 => "Industrial plant monitoring",
        0x0104 => "Home Automation",
        0x0105 => "Commercial Building Automation",
        0x0107 => "Telecom Applications",
        0x0108 => "Personal Home & Hospital Care",
        0x0109 => "Smart Energy",
        0xA1E0 => "Green Power",
        0xC05E => "ZigBee Light Link",
        _ => "",
    }
}

pub fn cluster_name(c: i32, profile: i32) -> &'static str {
    if profile == 0 {
        let rsp = c & 0x8000 != 0;
        let pick = |a: &'static str, b: &'static str| if rsp { a } else { b };
        return match c & 0x7FFF {
            0x0000 => pick("NWK_addr_rsp", "NWK_addr_req"),
            0x0001 => pick("IEEE_addr_rsp", "IEEE_addr_req"),
            0x0002 => pick("Node_Desc_rsp", "Node_Desc_req"),
            0x0003 => pick("Power_Desc_rsp", "Power_Desc_req"),
            0x0004 => pick("Simple_Desc_rsp", "Simple_Desc_req"),
            0x0005 => pick("Active_EP_rsp", "Active_EP_req"),
            0x0006 => pick("Match_Desc_rsp", "Match_Desc_req"),
            0x0013 => "Device_annce",
            0x0020 => pick("End_Device_Bind_rsp", "End_Device_Bind_req"),
            0x0021 => pick("Bind_rsp", "Bind_req"),
            0x0022 => pick("Unbind_rsp", "Unbind_req"),
            0x0030 => pick("Mgmt_NWK_Disc_rsp", "Mgmt_NWK_Disc_req"),
            0x0031 => pick("Mgmt_Lqi_rsp", "Mgmt_Lqi_req"),
            0x0032 => pick("Mgmt_Rtg_rsp", "Mgmt_Rtg_req"),
            0x0034 => pick("Mgmt_Leave_rsp", "Mgmt_Leave_req"),
            0x0036 => pick("Mgmt_Permit_Joining_rsp", "Mgmt_Permit_Joining_req"),
            0x0038 => pick("Mgmt_NWK_Update_rsp", "Mgmt_NWK_Update_req"),
            _ => "ZDO",
        };
    }
    match c {
        0x0000 => "Basic",
        0x0001 => "Power Configuration",
        0x0003 => "Identify",
        0x0004 => "Groups",
        0x0005 => "Scenes",
        0x0006 => "On/Off",
        0x0008 => "Level Control",
        0x000A => "Time",
        0x0019 => "OTA Upgrade",
        0x0020 => "Poll Control",
        0x0102 => "Window Covering",
        0x0201 => "Thermostat",
        0x0300 => "Color Control",
        0x0400 => "Illuminance",
        0x0402 => "Temperature",
        0x0403 => "Pressure",
        0x0405 => "Humidity",
        0x0406 => "Occupancy",
        0x0500 => "IAS Zone",
        0x0702 => "Metering",
        0x0B04 => "Electrical Measurement",
        0x1000 => "Touchlink",
        _ => "",
    }
}

/// "00:12:4B:00:01:02:03:04"
pub fn addr_text(e: u64) -> String {
    let b = e.to_be_bytes();
    crate::util::hex(&b, ":")
}
/// "0x1A2B"
pub fn short_text(a: u16) -> String {
    format!("0x{a:04X}")
}

const OUI: &[(u32, &str)] = &[
    (0x00124B, "Texas Instruments"),
    (0x000D6F, "Silicon Labs (Ember)"),
    (0x000B57, "Silicon Labs"),
    (0x842E14, "Silicon Labs"),
    (0x90FD9F, "Silicon Labs"),
    (0x14B457, "Silicon Labs (IKEA)"),
    (0x680AE2, "Silicon Labs"),
    (0x60A423, "Silicon Labs"),
    (0x8CF681, "Silicon Labs"),
    (0xEC1BBD, "Silicon Labs"),
    (0xD0CF5E, "Silicon Labs"),
    (0x001788, "Signify (Philips Hue)"),
    (0x00158D, "Lumi (Xiaomi Aqara)"),
    (0x04CF8C, "Xiaomi"),
    (0x54EF44, "Lumi (Xiaomi)"),
    (0x286D97, "Samsung SmartThings"),
    (0x24FD5B, "Samsung SmartThings"),
    (0x0013A2, "Digi (MaxStream)"),
    (0x0004A3, "Microchip"),
    (0x000781, "Itron"),
    (0x001EC0, "Microchip (Atmel)"),
    (0x00212E, "dresden elektronik"),
    (0x0021ED, "Chipcon (Texas Instruments)"),
];

/// The vendor of the OUI of an extended address, "" when not in the table.
pub fn vendor_of_ext(ext: u64) -> &'static str {
    let oui = (ext >> 40) as u32;
    OUI.iter().find(|o| o.0 == oui).map(|o| o.1).unwrap_or("")
}

/// A frame read from a PSDU.
#[derive(Clone, Debug, Default)]
pub struct Frame {
    pub ok: bool,
    pub ftype: i32,
    pub secured: bool,
    pub pending: bool,
    pub ack_req: bool,
    pub pan_compress: bool,
    pub seq_suppressed: bool,
    pub ie_list: bool,
    pub dest_mode: i32,
    pub src_mode: i32,
    pub version: i32,
    pub seq: i32,
    pub has_dest_pan: bool,
    pub has_src_pan: bool,
    pub dest_pan: u16,
    pub src_pan: u16,
    pub dest_short: u16,
    pub src_short: u16,
    pub dest_ext: u64,
    pub src_ext: u64,
    /// The MAC payload within the PSDU (FCS, auxiliary security header and MIC excluded).
    pub payload_at: usize,
    pub payload_len: usize,
    pub sec_level: i32,
    pub sec_key_mode: i32,
    pub sec_key_index: i32,
    pub frame_counter: u32,
    pub command: i32,
    pub superframe: bool,
    pub pan_coordinator: bool,
    pub assoc_permit: bool,
    pub beacon_order: i32,
    pub superframe_order: i32,
    pub zb_beacon: bool,
    pub stack_profile: i32,
    pub nwk_version: i32,
    pub router_capacity: bool,
    pub end_device_capacity: bool,
    pub depth: i32,
    pub nwk_update_id: i32,
    pub ext_pan_id: u64,
    pub has_nwk: bool,
    pub nwk_secured: bool,
    pub nwk_type: i32,
    pub nwk_protocol: i32,
    pub nwk_radius: i32,
    pub nwk_seq: i32,
    pub nwk_command: i32,
    pub nwk_route: bool,
    pub nwk_multicast: bool,
    pub nwk_source_route: bool,
    pub nwk_dest: u16,
    pub nwk_src: u16,
    pub nwk_has_dest_ext: bool,
    pub nwk_has_src_ext: bool,
    pub nwk_dest_ext: u64,
    pub nwk_src_ext: u64,
    pub nwk_relay_index: i32,
    pub nwk_relays: Vec<u16>,
    pub has_aps: bool,
    pub aps_secured: bool,
    pub aps_type: i32,
    pub aps_delivery: i32,
    pub aps_dest_ep: i32,
    pub aps_src_ep: i32,
    pub aps_counter: i32,
    pub aps_cluster: i32,
    pub aps_profile: i32,
    /// Where the APS frame starts within the MAC payload (-1 none).
    pub aps_at: i32,
    pub nwk_aux_at: i32,
    /// The payload is encrypted (MAC, NWK or APS security): shown as such, never decoded.
    pub encrypted: bool,
    /// One line: what the frame is.
    pub info: String,
}

impl Frame {
    fn new() -> Frame {
        Frame {
            seq: -1,
            sec_level: -1,
            sec_key_index: -1,
            command: -1,
            beacon_order: 15,
            superframe_order: 15,
            nwk_command: -1,
            nwk_relay_index: -1,
            aps_dest_ep: -1,
            aps_src_ep: -1,
            aps_counter: -1,
            aps_cluster: -1,
            aps_profile: -1,
            aps_at: -1,
            nwk_aux_at: -1,
            ..Frame::default()
        }
    }
}

/// True when the last two octets are the CRC-16 of the rest.
pub fn fcs_ok(psdu: &[u8]) -> bool {
    psdu.len() >= 3 && crc16_kermit(&psdu[..psdu.len() - 2]) == le16(psdu, psdu.len() - 2)
}
