// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Parse one FEC block's octets, updating `s`; `lines` receives one plain-language line per broadcast PDU.
pub fn parse_block(d: &[u8], s: &mut CarrierSig, lines: &mut Vec<String>) -> BlockKind {
    if d.iter().all(|&b| b == 0) {
        return BlockKind::Empty;
    }
    let n = d.len();
    let mut any = false;
    let fail = |any: bool| if any { BlockKind::Good } else { BlockKind::Bad };
    let mut p = 0usize;
    while p + 2 < n {
        let b0 = d[p];
        if b0 == 0 {
            // padding: an all-zero header is not valid
            if d[p..].iter().all(|&b| b == 0) {
                break;
            }
            s.bad_pdus += 1;
            return fail(any);
        }
        let follows = b0 & 0x80 != 0;
        let len_flag = b0 & 0x40 != 0;
        let addr = b0 >> 4 & 3;
        let mut hdr = match header_len(b0) {
            Ok(h) => h,
            Err(true) => {
                // addressed common signalling (carries a subscriber identity): counted, not parsed
                s.addressed_pdus += 1;
                return fail(any);
            }
            Err(false) => {
                s.bad_pdus += 1;
                return fail(any);
            }
        };
        let content_end = if len_flag {
            if p + hdr >= n {
                break;
            }
            let l = usize::from(d[p + hdr]);
            hdr += 1;
            p + hdr + l
        } else {
            (n - 2).min(p + hdr + 256)
        };
        if content_end + 2 > n || !crc_good(&d[p..content_end + 2]) {
            s.bad_pdus += 1;
            return fail(any);
        }
        any = true;
        if addr != 0 {
            // a connection's traffic or control: counted only
            s.connection_pdus += 1;
            p = content_end + 2;
            continue;
        }
        s.broadcast_pdus += 1;
        let mut line = String::new();
        let mut q = p + hdr;
        let mut more = follows;
        while more && q < content_end {
            let sb = d[q];
            more = sb & 0x80 != 0;
            let (ty, slen, pay) = if sb & 0x40 == 0 {
                (sb >> 3 & 7, usize::from(sb & 7) + 1, q + 1)
            } else {
                if q + 1 >= content_end {
                    break;
                }
                (sb & 63, usize::from(d[q + 1]) + 1, q + 2)
            };
            if pay + slen > content_end {
                break;
            }
            let v = &d[pay..pay + slen];
            match ty {
                1 if slen >= 4 => {
                    // BulletinBoard
                    s.have_bb = true;
                    s.rnc = i32::from(v[0]);
                    s.net_ver = i32::from(v[1] >> 4);
                    s.frame_no = i32::from(v[1] & 15) << 8 | i32::from(v[2]);
                    let sp = v[3] & 0x80 != 0;
                    s.fbearer = i32::from(v[3] >> 4 & 7);
                    s.bct_id = i32::from(v[3] & 15);
                    let mut al = 4;
                    s.spot_beam = -1;
                    if sp {
                        if slen >= 5 {
                            s.spot_beam = i32::from(v[4]);
                        }
                        al = 5;
                    }
                    let _ = write!(
                        line,
                        "bulletin rnc {} frame {} bearer {}",
                        s.rnc, s.frame_no, s.fbearer
                    );
                    if s.spot_beam >= 0 {
                        let _ = write!(line, " spot {}", s.spot_beam);
                    }
                    if slen > al {
                        parse_avp_list(&v[al..], s, &mut line);
                    }
                }
                2 => parse_return_schedule(v, s, &mut line),
                7 => parse_avp_list(v, s, &mut line),
                8 if slen >= 3 => {
                    s.spot_map_version = i32::from(v[0]);
                    s.spot_map_total = i32::from(v[1]);
                    let _ = write!(line, " spot beam map v{} ({} spots)", v[0], v[1]);
                }
                9 => {
                    s.bearer_table_entries = s.bearer_table_entries.saturating_add(slen as i32);
                    line.push_str(" bearer tables");
                }
                10 if slen >= 2 => {
                    s.gps_eph_prn = i32::from(v[0] & 31);
                    line.push_str(" GPS ephemeris");
                }
                12 => {
                    const P1: [&str; 8] = [
                        "primary bearers",
                        "spot beam map",
                        "GPS ephemeris",
                        "PLMN",
                        "satellite location",
                        "state vectors",
                        "UTC time",
                        "timing interval",
                    ];
                    const P2: [&str; 8] = [
                        "retry",
                        "delays",
                        "randomising",
                        "access control",
                        "access burst",
                        "GPS policy",
                        "NAS info",
                        "return bearer",
                    ];
                    let mut c = String::new();
                    let present = v[0];
                    let mut off = 1usize;
                    for part in 0..7 {
                        if present >> (7 - part) & 1 == 0 {
                            continue;
                        }
                        if off >= slen {
                            break;
                        }
                        let bm = v[off];
                        if part < 2 {
                            for i in 0..8 {
                                if bm >> (7 - i) & 1 == 1 {
                                    if !c.is_empty() {
                                        c.push_str(", ");
                                    }
                                    c.push_str(if part == 0 { P1[i] } else { P2[i] });
                                }
                            }
                        }
                        off += 1 + bm.count_ones() as usize * 2;
                    }
                    if !c.is_empty() {
                        s.sys_info_index = c;
                    }
                }
                _ => {} // addressed or not useful for a display: skipped
            }
            q = pay + slen;
        }
        if !line.is_empty() && lines.len() < 256 {
            lines.push(line.trim_start().to_string());
        }
        p = content_end + 2;
    }
    fail(any)
}

/// Quick check that stops the turbo decoder: the octets begin with a PDU whose CRC is good, or are all zero.
pub fn block_looks_valid(d: &[u8]) -> bool {
    if d.iter().all(|&b| b == 0) {
        return true;
    }
    let n = d.len();
    let b0 = d[0];
    let Ok(mut hdr) = header_len(b0) else {
        return false;
    };
    let cend = if b0 & 0x40 != 0 {
        if hdr >= n {
            return false;
        }
        let l = usize::from(d[hdr]);
        hdr += 1;
        hdr + l
    } else {
        if n < 2 {
            return false;
        }
        (n - 2).min(hdr + 256)
    };
    cend + 2 <= n && crc_good(&d[..cend + 2])
}

impl Default for TxSig {
    fn default() -> Self {
        TxSig {
            rnc: 7,
            net_ver: 2,
            bct_id: 3,
            spot_beam: 42,
            fbearer: 1,
            beam_type: 2,
            sat_id: 3,
            lon_deg: 24.9,
            mcc: 901,
            mnc: 11,
            primary_mhz: 1545.0,
            empty_later_blocks: false,
        }
    }
}

pub(super) fn put(o: &mut Vec<u8>, v: &[i32]) {
    o.extend(v.iter().map(|&x| x as u8));
}

pub(super) fn sdu(o: &mut Vec<u8>, follows: bool, ty: u8, pay: &[u8]) {
    let f = if follows { 0x80 } else { 0 };
    if pay.len() <= 8 && ty < 8 {
        o.push(f | (ty & 7) << 3 | (pay.len() - 1) as u8);
    } else {
        o.push(f | 0x40 | (ty & 63));
        o.push((pay.len() - 1) as u8);
    }
    o.extend_from_slice(pay);
}

/// Broadcast PDU with a length field.
pub(super) fn pdu(o: &mut Vec<u8>, body: &[u8]) {
    let base = o.len();
    o.push(0x80 | 0x40 | 0x08 | 1);
    o.push(body.len() as u8);
    o.extend_from_slice(body);
    let c = crc_x25(&o[base..]);
    o.push((c & 255) as u8);
    o.push((c >> 8) as u8);
}

pub(super) fn conn_pdu(o: &mut Vec<u8>, tbcn: usize, content: usize) {
    let base = o.len();
    o.push(0x40 | 0x10 | (tbcn >> 8 & 15) as u8);
    o.push(tbcn as u8);
    o.push(content as u8);
    for i in 0..content {
        o.push(((i * 37 + tbcn) & 255) as u8);
    }
    let c = crc_x25(&o[base..]);
    o.push((c & 255) as u8);
    o.push((c >> 8) as u8);
}

/// FEC block `block` of frame `frame_no` (12 bits): `bytes` octets, zero padded. Block 0 carries the
/// bulletin board, AVPs and a return schedule; odd blocks a connection PDU.
pub fn build_block(tx: &TxSig, frame_no: i32, block: usize, bytes: usize) -> Vec<u8> {
    let mut out = Vec::with_capacity(bytes);
    if block == 0 {
        let mut avps = Vec::new();
        let loc = ((tx.lon_deg * 10.0).round() as i32) & 0xFFF;
        put(
            &mut avps,
            &[0xA9, (tx.sat_id & 15) << 4 | (loc >> 8), loc & 255],
        );
        put(&mut avps, &[0x21, tx.beam_type & 7, tx.spot_beam]);
        let (m1, m2, m3) = (tx.mcc / 100, tx.mcc / 10 % 10, tx.mcc % 10);
        let (n1, n2) = (tx.mnc / 10, tx.mnc % 10);
        put(&mut avps, &[0xF2, m1 << 4 | m2, m3 << 4 | n1, n2 << 4 | 15]);
        let ch = (((tx.primary_mhz - 1510.0) / 0.0025).round() as i32) & 0x7FFF;
        put(
            &mut avps,
            &[
                0x1C,
                tx.spot_beam,
                ch >> 8,
                ch & 255,
                (tx.fbearer & 7) << 4 | 3,
                0x3F,
            ],
        );
        put(
            &mut avps,
            &[
                0xD4,
                26 << 1 | (11 >> 3),
                (11 & 7) << 5 | 9,
                12 << 3 | (20 >> 3),
                (20 & 7) << 5 | (30 >> 1),
                (30 & 1) << 7,
            ],
        );
        let mut bb = Vec::new();
        put(
            &mut bb,
            &[
                tx.rnc,
                tx.net_ver << 4 | (frame_no >> 8 & 15),
                frame_no & 255,
                0x80 | (tx.fbearer & 7) << 4 | (tx.bct_id & 15),
                tx.spot_beam,
            ],
        );
        bb.extend_from_slice(&avps);
        let rch = (((1645.0 - 1611.5) / 0.0025f64).round() as i32) & 0x7FFF;
        let mut rs = Vec::new();
        // plan 12: 3 reserved slots, 3 connection slots
        put(
            &mut rs,
            &[
                rch >> 8,
                rch & 255,
                0x80 | 11,
                tx.spot_beam,
                0xC1,
                0x23,
                0x45,
                0x67,
                0x89,
            ],
        );
        let mut body = Vec::new();
        sdu(&mut body, true, 1, &bb);
        sdu(&mut body, false, 2, &rs);
        pdu(&mut out, &body);
    }
    if !tx.empty_later_blocks && block % 2 == 1 {
        let room = bytes.saturating_sub(out.len() + 12);
        if room > 0 {
            conn_pdu(&mut out, 100 + block, room.min(80));
        }
    }
    out.resize(bytes, 0);
    out
}
