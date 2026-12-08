// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! IEEE 802.15.4 / Zigbee frame layers, receive only (no decryption, no keys): the 2.4 GHz spreading table, channel numbers, the MAC
//! header (frame type, security, PAN IDs, short and extended addresses, sequence number, frame version), MAC commands, the Zigbee
//! beacon payload, the Zigbee NWK header and the APS header where the NWK payload is not encrypted, the vendor of an extended
//! address. Port of core/src/zigbee/zigbee_proto.cpp, with the frame builders used by the test signal.

use crate::util::{crc16_kermit, le16, le32, le64};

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

/// "src" in the frame log: the address the frame carries ("-" none).
pub fn src_text(f: &Frame) -> String {
    match f.src_mode {
        3 => addr_text(f.src_ext),
        2 => short_text(f.src_short),
        _ => "-".into(),
    }
}
pub fn dst_text(f: &Frame) -> String {
    match f.dest_mode {
        3 => addr_text(f.dest_ext),
        2 if f.dest_short == 0xFFFF => "broadcast".into(),
        2 => short_text(f.dest_short),
        _ => "-".into(),
    }
}

fn parse_aps(f: &mut Frame, p: &[u8]) {
    let n = p.len();
    if n < 1 {
        return;
    }
    let fc = p[0] as i32;
    f.aps_type = fc & 3;
    f.aps_delivery = fc >> 2 & 3;
    f.aps_secured = fc & 0x20 != 0;
    let mut i = 1;
    match f.aps_type {
        0 => {
            if f.aps_delivery == 0 || f.aps_delivery == 2 {
                if n < i + 1 {
                    return;
                }
                f.aps_dest_ep = p[i] as i32;
                i += 1;
            } else if f.aps_delivery == 3 {
                if n < i + 2 {
                    return;
                }
                f.aps_dest_ep = -1;
                i += 2;
            }
            if n < i + 6 {
                return;
            }
            f.aps_cluster = le16(p, i) as i32;
            f.aps_profile = le16(p, i + 2) as i32;
            f.aps_src_ep = p[i + 4] as i32;
            f.aps_counter = p[i + 5] as i32;
            f.has_aps = true;
        }
        1 => {
            if n < i + 1 {
                return;
            }
            f.aps_counter = p[i] as i32;
            f.has_aps = true;
        }
        2 => {
            if n >= i + 6 {
                f.aps_dest_ep = p[i] as i32;
                i += 1;
                f.aps_cluster = le16(p, i) as i32;
                f.aps_profile = le16(p, i + 2) as i32;
                f.aps_src_ep = p[i + 4] as i32;
                i += 5;
                if n > i {
                    f.aps_counter = p[i] as i32;
                }
            }
            f.has_aps = true;
        }
        _ => {}
    }
    if f.aps_secured {
        f.encrypted = true;
    }
}

fn parse_nwk(f: &mut Frame, p: &[u8]) -> bool {
    let n = p.len();
    if n < 8 {
        return false;
    }
    let fc = le16(p, 0) as i32;
    let proto = fc >> 2 & 15;
    if proto != 1 && proto != 2 {
        return false;
    }
    let t = fc & 3;
    if t == 2 || t == 3 {
        // reserved (3 is the inter-PAN frame, not NWK)
        return false;
    }
    f.nwk_type = t;
    f.nwk_protocol = proto;
    f.nwk_route = (fc >> 6 & 3) != 0;
    f.nwk_multicast = (fc >> 8 & 1) != 0;
    f.nwk_secured = (fc >> 9 & 1) != 0;
    f.nwk_source_route = (fc >> 10 & 1) != 0;
    f.nwk_has_dest_ext = (fc >> 11 & 1) != 0;
    f.nwk_has_src_ext = (fc >> 12 & 1) != 0;
    f.nwk_dest = le16(p, 2);
    f.nwk_src = le16(p, 4);
    f.nwk_radius = p[6] as i32;
    f.nwk_seq = p[7] as i32;
    let mut i = 8;
    if f.nwk_has_dest_ext {
        if n < i + 8 {
            return false;
        }
        f.nwk_dest_ext = le64(p, i);
        i += 8;
    }
    if f.nwk_has_src_ext {
        if n < i + 8 {
            return false;
        }
        f.nwk_src_ext = le64(p, i);
        i += 8;
    }
    if f.nwk_multicast {
        if n < i + 1 {
            return false;
        }
        i += 1;
    }
    if f.nwk_source_route {
        if n < i + 2 {
            return false;
        }
        let cnt = p[i] as usize;
        if n < i + 2 + 2 * cnt {
            return false;
        }
        f.nwk_relay_index = p[i + 1] as i32;
        f.nwk_relays = (0..cnt).map(|k| le16(p, i + 2 + 2 * k)).collect();
        i += 2 + 2 * cnt;
    }
    f.has_nwk = true;
    if f.nwk_secured {
        f.encrypted = true;
        f.nwk_aux_at = i as i32;
        return true;
    }
    if f.nwk_type == 0 {
        f.aps_at = i as i32;
        parse_aps(f, &p[i..]);
    } else if f.nwk_type == 1 && n > i {
        f.nwk_command = p[i] as i32;
    }
    true
}

fn parse_beacon_payload(f: &mut Frame, p: &[u8]) {
    if p.len() < 15 || p[0] != 0 {
        return;
    }
    f.zb_beacon = true;
    f.stack_profile = (p[1] & 15) as i32;
    f.nwk_version = (p[1] >> 4) as i32;
    f.router_capacity = p[2] >> 2 & 1 != 0;
    f.depth = (p[2] >> 3 & 15) as i32;
    f.end_device_capacity = p[2] >> 7 & 1 != 0;
    f.ext_pan_id = le64(p, 3);
    f.nwk_update_id = p[14] as i32;
}

/// Reads a PSDU (FCS included, not checked here). The header is decoded as far as it goes.
pub fn parse(d: &[u8]) -> Frame {
    let mut f = Frame::new();
    let total = d.len();
    if total < 3 {
        return f;
    }
    let n = total - 2;
    let fc = le16(d, 0) as i32;
    f.ftype = fc & 7;
    f.secured = fc >> 3 & 1 != 0;
    f.pending = fc >> 4 & 1 != 0;
    f.ack_req = fc >> 5 & 1 != 0;
    f.pan_compress = fc >> 6 & 1 != 0;
    f.seq_suppressed = fc >> 8 & 1 != 0;
    f.ie_list = fc >> 9 & 1 != 0;
    f.dest_mode = fc >> 10 & 3;
    f.version = fc >> 12 & 3;
    f.src_mode = fc >> 14 & 3;
    if f.dest_mode == 1 || f.src_mode == 1 || f.version == 3 {
        f.info = "reserved addressing".into();
        return f;
    }
    let mut i = 2;
    if f.version < 2 || !f.seq_suppressed {
        if n < i + 1 {
            return f;
        }
        f.seq = d[i] as i32;
        i += 1;
    }
    let (mut dest_pan, mut src_pan) = (false, false);
    if f.version < 2 {
        dest_pan = f.dest_mode != 0;
        src_pan = f.src_mode != 0 && !f.pan_compress;
    } else {
        let (dp, sp, c) = (f.dest_mode != 0, f.src_mode != 0, f.pan_compress);
        if !dp && !sp {
            dest_pan = c;
        } else if !dp && sp {
            src_pan = !c;
        } else if dp && !sp {
            dest_pan = !c;
        } else if f.dest_mode == 3 && f.src_mode == 3 {
            dest_pan = c;
        } else {
            dest_pan = true;
            src_pan = !c;
        }
    }
    if dest_pan {
        if n < i + 2 {
            return f;
        }
        f.dest_pan = le16(d, i);
        i += 2;
        f.has_dest_pan = true;
    }
    if f.dest_mode == 2 {
        if n < i + 2 {
            return f;
        }
        f.dest_short = le16(d, i);
        i += 2;
    } else if f.dest_mode == 3 {
        if n < i + 8 {
            return f;
        }
        f.dest_ext = le64(d, i);
        i += 8;
    }
    if src_pan {
        if n < i + 2 {
            return f;
        }
        f.src_pan = le16(d, i);
        i += 2;
        f.has_src_pan = true;
    } else if f.src_mode != 0 && f.has_dest_pan {
        f.src_pan = f.dest_pan;
        f.has_src_pan = true;
    }
    if f.src_mode == 2 {
        if n < i + 2 {
            return f;
        }
        f.src_short = le16(d, i);
        i += 2;
    } else if f.src_mode == 3 {
        if n < i + 8 {
            return f;
        }
        f.src_ext = le64(d, i);
        i += 8;
    }
    let mut mic = 0usize;
    if f.secured {
        if n < i + 1 {
            return f;
        }
        let sc = d[i] as i32;
        i += 1;
        let level = sc & 7;
        let key_mode = sc >> 3 & 3;
        let no_counter = f.version >= 2 && (sc >> 5 & 1) != 0;
        if !no_counter {
            if n < i + 4 {
                return f;
            }
            f.frame_counter = le32(d, i);
            i += 4;
        }
        i += [0, 1, 5, 9][key_mode as usize];
        if n < i {
            return f;
        }
        f.sec_level = level;
        f.sec_key_mode = key_mode;
        if key_mode != 0 {
            f.sec_key_index = d[i - 1] as i32;
        }
        // MIC 4, 8, 16 bytes for levels 1 / 5, 2 / 6, 3 / 7
        mic = if level & 3 == 0 {
            0
        } else {
            4 << ((level & 3) - 1)
        };
        f.encrypted = level >= 4;
    }
    if n < i + mic {
        return f;
    }
    f.payload_at = i;
    f.payload_len = n - i - mic;
    f.ok = true;
    let p = &d[i..i + f.payload_len];
    let pl = p.len();
    if f.ftype == ACK {
        f.info = format!("Ack #{}", f.seq);
        return f;
    }
    if f.encrypted {
        f.info = format!(
            "{}, MAC payload encrypted ({} bytes)",
            frame_type_name(f.ftype),
            pl
        );
        return f;
    }
    match f.ftype {
        BEACON => {
            if pl >= 2 {
                let sf = le16(p, 0) as i32;
                f.superframe = true;
                f.beacon_order = sf & 15;
                f.superframe_order = sf >> 4 & 15;
                f.pan_coordinator = sf >> 14 & 1 != 0;
                f.assoc_permit = sf >> 15 & 1 != 0;
                let mut k = 2;
                if pl > k {
                    let cnt = (p[k] & 7) as usize;
                    k += 1;
                    if cnt > 0 {
                        k += 1 + cnt * 3;
                    }
                }
                if pl > k {
                    let s = (p[k] & 7) as usize;
                    let e = (p[k] >> 4 & 7) as usize;
                    k += 1 + s * 2 + e * 8;
                }
                if k <= pl {
                    parse_beacon_payload(&mut f, &p[k..]);
                }
            }
            f.info = if f.zb_beacon {
                format!(
                    "Zigbee beacon: PAN 0x{:04X}, ext PAN {}, stack profile {}{}{}, join {}",
                    f.src_pan,
                    addr_text(f.ext_pan_id),
                    f.stack_profile,
                    if f.router_capacity {
                        ", router slots"
                    } else {
                        ""
                    },
                    if f.end_device_capacity {
                        ", end-device slots"
                    } else {
                        ""
                    },
                    if f.assoc_permit { "open" } else { "closed" }
                )
            } else {
                format!(
                    "Beacon: PAN 0x{:04X}{}{}",
                    f.src_pan,
                    if f.pan_coordinator {
                        ", PAN coordinator"
                    } else {
                        ""
                    },
                    if f.assoc_permit { ", join allowed" } else { "" }
                )
            };
        }
        COMMAND => {
            if pl >= 1 {
                f.command = p[0] as i32;
            }
            let mut extra = String::new();
            if f.command == 1 && pl >= 2 {
                let c = p[1];
                extra = format!(
                    ": {}{}{}",
                    if c & 2 != 0 {
                        "full-function"
                    } else {
                        "reduced-function"
                    },
                    if c & 4 != 0 {
                        ", mains powered"
                    } else {
                        ", battery"
                    },
                    if c & 8 != 0 { ", rx on when idle" } else { "" }
                );
            } else if f.command == 2 && pl >= 4 {
                let st = p[3];
                extra = format!(
                    ": address 0x{:04X}, {}",
                    le16(p, 1),
                    match st {
                        0 => "joined",
                        1 => "PAN at capacity",
                        2 => "access denied",
                        _ => "refused",
                    }
                );
            }
            f.info = format!("{}{}", mac_command_name(f.command), extra);
        }
        DATA => {
            if pl > 0 && parse_nwk(&mut f, p) {
                f.info = if f.encrypted && f.nwk_secured {
                    format!(
                        "Zigbee NWK {} 0x{:04X} > 0x{:04X}, radius {}, seq {}, payload encrypted (network key)",
                        if f.nwk_type == 1 { "command" } else { "data" },
                        f.nwk_src,
                        f.nwk_dest,
                        f.nwk_radius,
                        f.nwk_seq
                    )
                } else if f.nwk_type == 1 {
                    format!(
                        "Zigbee NWK {} 0x{:04X} > 0x{:04X}, radius {}",
                        nwk_command_name(f.nwk_command),
                        f.nwk_src,
                        f.nwk_dest,
                        f.nwk_radius
                    )
                } else if f.has_aps && f.aps_type == 0 {
                    let cn = cluster_name(f.aps_cluster, f.aps_profile);
                    let pn = profile_name(f.aps_profile);
                    format!(
                        "Zigbee 0x{:04X} > 0x{:04X}, APS cluster 0x{:04X}{}{}, profile 0x{:04X}{}, ep {} > {}{}",
                        f.nwk_src,
                        f.nwk_dest,
                        f.aps_cluster,
                        if cn.is_empty() { "" } else { " " },
                        cn,
                        f.aps_profile,
                        if pn.is_empty() {
                            String::new()
                        } else {
                            format!(" ({pn})")
                        },
                        f.aps_src_ep,
                        f.aps_dest_ep,
                        if f.aps_secured { ", APS encrypted" } else { "" }
                    )
                } else {
                    format!(
                        "Zigbee NWK data 0x{:04X} > 0x{:04X}, radius {}, seq {}",
                        f.nwk_src, f.nwk_dest, f.nwk_radius, f.nwk_seq
                    )
                };
            } else {
                f.info = format!("Data, {pl} bytes (not Zigbee NWK)");
            }
        }
        _ => {
            f.info = format!("{} > {}", src_text(&f), dst_text(&f));
        }
    }
    f
}

/// True when the last two octets are the CRC-16 of the rest.
pub fn fcs_ok(psdu: &[u8]) -> bool {
    psdu.len() >= 3 && crc16_kermit(&psdu[..psdu.len() - 2]) == le16(psdu, psdu.len() - 2)
}

// ------------------------------------------------------------------ builders

/// A MAC frame to build (test signal and tests).
#[derive(Clone, Debug)]
pub struct MacBuild {
    pub ftype: i32,
    pub version: i32,
    pub secured: bool,
    pub ack_req: bool,
    pub pending: bool,
    pub pan_compress: bool,
    pub dest_mode: i32,
    pub src_mode: i32,
    pub seq: u8,
    pub dest_pan: u16,
    pub src_pan: u16,
    pub dest_short: u16,
    pub src_short: u16,
    pub dest_ext: u64,
    pub src_ext: u64,
    pub payload: Vec<u8>,
}

impl Default for MacBuild {
    fn default() -> Self {
        MacBuild {
            ftype: DATA,
            version: 0,
            secured: false,
            ack_req: false,
            pending: false,
            pan_compress: true,
            dest_mode: 2,
            src_mode: 2,
            seq: 0,
            dest_pan: 0x1A62,
            src_pan: 0x1A62,
            dest_short: 0,
            src_short: 0,
            dest_ext: 0,
            src_ext: 0,
            payload: Vec::new(),
        }
    }
}

/// The MAC header and payload (the payload holds any auxiliary security header), FCS added.
pub fn build_mac(b: &MacBuild) -> Vec<u8> {
    let mut v = Vec::new();
    let mut fc = b.ftype & 7;
    if b.secured {
        fc |= 1 << 3;
    }
    if b.pending {
        fc |= 1 << 4;
    }
    if b.ack_req {
        fc |= 1 << 5;
    }
    let comp = b.pan_compress && b.dest_mode != 0 && b.src_mode != 0;
    if comp {
        fc |= 1 << 6;
    }
    fc |= (b.dest_mode & 3) << 10 | (b.version & 3) << 12 | (b.src_mode & 3) << 14;
    v.extend_from_slice(&(fc as u16).to_le_bytes());
    v.push(b.seq);
    if b.dest_mode != 0 {
        v.extend_from_slice(&b.dest_pan.to_le_bytes());
    }
    if b.dest_mode == 2 {
        v.extend_from_slice(&b.dest_short.to_le_bytes());
    } else if b.dest_mode == 3 {
        v.extend_from_slice(&b.dest_ext.to_le_bytes());
    }
    if b.src_mode != 0 && !comp {
        v.extend_from_slice(&b.src_pan.to_le_bytes());
    }
    if b.src_mode == 2 {
        v.extend_from_slice(&b.src_short.to_le_bytes());
    } else if b.src_mode == 3 {
        v.extend_from_slice(&b.src_ext.to_le_bytes());
    }
    v.extend_from_slice(&b.payload);
    let c = crc16_kermit(&v);
    v.extend_from_slice(&c.to_le_bytes());
    v
}

/// A Zigbee beacon payload (15 bytes).
pub fn zb_beacon_payload(
    sp: i32,
    ver: i32,
    router: bool,
    end_dev: bool,
    depth: i32,
    ext_pan: u64,
    upd: i32,
) -> Vec<u8> {
    let mut v = vec![
        0,
        ((sp & 15) | (ver & 15) << 4) as u8,
        ((if router { 4 } else { 0 }) | (depth & 15) << 3 | if end_dev { 0x80 } else { 0 }) as u8,
    ];
    v.extend_from_slice(&ext_pan.to_le_bytes());
    v.extend_from_slice(&[0xFF, 0xFF, 0xFF, upd as u8]);
    v
}

/// A Zigbee NWK frame to build.
#[derive(Clone, Debug)]
pub struct NwkBuild {
    pub ntype: i32,
    pub protocol: i32,
    pub radius: i32,
    pub seq: i32,
    pub secured: bool,
    pub route: bool,
    pub dest: u16,
    pub src: u16,
    pub dest_ext: Option<u64>,
    pub src_ext: Option<u64>,
    pub relays: Vec<u16>,
    pub relay_index: i32,
    pub payload: Vec<u8>,
}

impl Default for NwkBuild {
    fn default() -> Self {
        NwkBuild {
            ntype: 0,
            protocol: 2,
            radius: 30,
            seq: 0,
            secured: false,
            route: true,
            dest: 0,
            src: 0,
            dest_ext: None,
            src_ext: None,
            relays: Vec::new(),
            relay_index: 0,
            payload: Vec::new(),
        }
    }
}

pub fn build_nwk(b: &NwkBuild) -> Vec<u8> {
    let mut v = Vec::new();
    let mut fc = (b.ntype & 3) | (b.protocol & 15) << 2 | if b.route { 1 << 6 } else { 0 };
    if b.secured {
        fc |= 1 << 9;
    }
    if b.dest_ext.is_some() {
        fc |= 1 << 11;
    }
    if b.src_ext.is_some() {
        fc |= 1 << 12;
    }
    if !b.relays.is_empty() {
        fc |= 1 << 10;
    }
    v.extend_from_slice(&(fc as u16).to_le_bytes());
    v.extend_from_slice(&b.dest.to_le_bytes());
    v.extend_from_slice(&b.src.to_le_bytes());
    v.push(b.radius as u8);
    v.push(b.seq as u8);
    if let Some(e) = b.dest_ext {
        v.extend_from_slice(&e.to_le_bytes());
    }
    if let Some(e) = b.src_ext {
        v.extend_from_slice(&e.to_le_bytes());
    }
    if !b.relays.is_empty() {
        v.push(b.relays.len() as u8);
        v.push(b.relay_index as u8);
        for r in &b.relays {
            v.extend_from_slice(&r.to_le_bytes());
        }
    }
    v.extend_from_slice(&b.payload);
    v
}
