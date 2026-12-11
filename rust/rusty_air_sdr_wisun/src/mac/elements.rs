// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The information elements of a Wi-SUN frame: the Wi-SUN header IEs (WH-IE), the Wi-SUN payload IEs (WP-IE) and the MPX IE.

use super::{name, name_hex, Frame};
use crate::ie::{self, le16, le24, le64};

/// The Wi-SUN header IE (WH-IE, element ID 0x2A): its sub-ID first.
pub(super) fn read_wh(p: &[u8], f: &mut Frame) {
    if p.is_empty() {
        return;
    }
    let sub = p[0] as u32;
    let p = &p[1..];
    let n = p.len();
    match sub {
        0x01 => {
            if n >= 4 {
                f.utt = (p[0] & 0x0F) as i32;
                f.ufsi = le24(&p[1..]);
            }
            name(f, "UTT");
        }
        0x02 => {
            if n >= 5 {
                f.has_bt = 1;
                f.bsn = le16(p) as i32;
                f.bio = le24(&p[2..]);
            }
            name(f, "BT");
        }
        0x03 => {
            if n >= 2 {
                f.has_fc = 1;
                f.tx_flow = p[0] as i32;
                f.rx_flow = p[1] as i32;
            }
            name(f, "FC");
        }
        0x04 => {
            if n >= 1 {
                f.rsl_dbm = p[0] as i32 - 174;
            }
            name(f, "RSL");
        }
        0x05 => name(f, "MHDS"),
        0x06 => name(f, "VH"),
        0x09 => {
            if n >= 8 {
                f.ea_eui = le64(p);
            }
            name(f, "EA");
        }
        0x0A => name(f, "LUTT"),
        0x0B => name(f, "LBT"),
        0x0C => name(f, "NR"),
        0x0D => name(f, "LUS"),
        0x0E => name(f, "FLUS"),
        0x0F => name(f, "LBS"),
        0x10 => name(f, "LND"),
        0x11 => name(f, "LTO"),
        0x12 => name(f, "PANID"),
        0x80 => {
            if n >= 4 {
                f.has_lbc = 1;
                f.lfn_bcast_ms = le24(p);
            }
            name(f, "LBC");
        }
        _ => name_hex(f, "WH", sub, 2),
    }
}

/// The Wi-SUN payload IE (WP-IE, group 0x4): nested sub-IEs, short (8 bit length, 7 bit sub-ID) or long (11 bit length, 4 bit sub-ID).
pub(super) fn read_wp(p: &[u8], f: &mut Frame) {
    let n = p.len();
    let mut i = 0usize;
    while i + 2 <= n {
        let d = le16(&p[i..]);
        i += 2;
        let lng = d >> 15 != 0;
        let len = if lng { (d & 0x7FF) as usize } else { (d & 0xFF) as usize };
        let sub = if lng { ((d >> 11) & 0x0F) as u32 } else { ((d >> 8) & 0x7F) as u32 };
        if i + len > n {
            break;
        }
        let q = &p[i..i + len];
        if lng {
            match sub {
                1 => {
                    ie::read_us(q, &mut f.us);
                    name(f, "US");
                }
                2 => {
                    ie::read_bs(q, &mut f.bs);
                    name(f, "BS");
                }
                3 => name(f, "VP"),
                4 => name(f, "LCP"),
                _ => name_hex(f, "WPL", sub, 1),
            }
        } else {
            match sub {
                0x04 => {
                    if len >= 5 {
                        f.has_pan_ie = 1;
                        f.pan_size = le16(q) as i32;
                        f.routing_cost = le16(&q[2..]) as i32;
                        f.use_parent_bs = q[4] & 1;
                        f.rpl_routing = (q[4] >> 1) & 1;
                        f.tps_version = ((q[4] >> 5) & 7) as i32;
                    }
                    name(f, "PAN");
                }
                0x05 => {
                    f.has_net_name = 1;
                    f.net_name.set(&q[..len.min(32)]);
                    name(f, "NETNAME");
                }
                0x06 => {
                    if len >= 2 {
                        f.pan_version = le16(q) as i32;
                    }
                    name(f, "PANVER");
                }
                0x07 => {
                    f.has_gtk_hash = 1;
                    name(f, "GTKHASH");
                }
                0x08 => {
                    if len >= 1 {
                        let c = (q[0] & 0x0F) as usize;
                        let mut k = 0;
                        while k < c && 1 + k < len {
                            if (f.phy_mode_count as usize) < f.phy_modes.len() {
                                f.phy_modes[f.phy_mode_count as usize] = q[1 + k] as i32;
                                f.phy_mode_count += 1;
                            }
                            k += 1;
                        }
                    }
                    name(f, "POM");
                }
                0x40 => {
                    if len >= 2 {
                        f.lfn_version = le16(q) as i32;
                    }
                    name(f, "LFNVER");
                }
                0x41 => name(f, "LGTKHASH"),
                _ => name_hex(f, "WP", sub, 2),
            }
        }
        i += len;
    }
}

/// The MPX IE (group 0x3): transaction control, multiplex id or KMP id; for IEEE 802.1X (KMP 1) the EAPOL type and the EAP code / type.
pub(super) fn read_mpx(p: &[u8], f: &mut Frame) {
    let n = p.len();
    name(f, "MPX");
    if n < 1 {
        return;
    }
    let transfer = p[0] & 7;
    let mut i = 1usize;
    if transfer == 0 || transfer == 1 {
        // full frame (with multiplex ID), first fragment
        if i + 2 > n {
            return;
        }
        f.mpx_id = le16(&p[i..]) as i32;
        i += 2;
        if f.mpx_id == 0x0001 && i < n {
            f.kmp_id = p[i] as i32; // a KMP: its ID
            i += 1;
        }
    }
    if f.kmp_id == 1 && i + 4 <= n {
        // IEEE 802.1X: an EAPOL frame
        f.eapol_type = p[i + 1] as i32;
        if f.eapol_type == 0 && i + 4 + 4 <= n {
            f.eap_code = p[i + 4] as i32;
            if (f.eap_code == 1 || f.eap_code == 2) && i + 9 <= n {
                f.eap_type = p[i + 8] as i32;
            }
        }
    }
}
