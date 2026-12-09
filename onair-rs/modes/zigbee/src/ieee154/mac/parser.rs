// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// IEEE 802.15.4 / Zigbee frame layers, receive only (no decryption, no keys): the 2.4 GHz spreading table, channel numbers, the MAC
// header (frame type, security, PAN IDs, short and extended addresses, sequence number, frame version), MAC commands, the Zigbee
// beacon payload, the Zigbee NWK header and the APS header where the NWK payload is not encrypted, the vendor of an extended
// address. Port of core/src/zigbee/zigbee_proto.cpp, with the frame builders used by the test signal.

use super::*;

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

pub(super) fn parse_aps(f: &mut Frame, p: &[u8]) {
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

pub(super) fn parse_nwk(f: &mut Frame, p: &[u8]) -> bool {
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

pub(super) fn parse_beacon_payload(f: &mut Frame, p: &[u8]) {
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
