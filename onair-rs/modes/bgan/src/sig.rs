// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! BGAN forward-bearer signalling (ETSI TS 102 744-3-1): the broadcast Bearer Control PDUs of a FEC block,
//! to plain language.
//!
//! Only broadcast system information is read. PDUs addressed to one terminal (common-signalling addresses
//! carrying IMSI / TMSI / IMEI, connection PDUs) are counted and never parsed or stored; no user data and no
//! subscriber identity leaves this file. The generator side (`build_block`) makes synthetic blocks for the
//! test signal only.

use std::collections::BTreeMap;
use std::fmt::Write;

/// CRC-16 of the Bearer Control PDU (X.25), ones' complement, low octet first when appended.
pub fn crc_x25(d: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in d {
        c ^= u16::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    !c
}

/// `d` includes the two CRC octets.
fn crc_good(d: &[u8]) -> bool {
    d.len() >= 2 && {
        let n = d.len();
        crc_x25(&d[..n - 2]) == (u16::from(d[n - 2]) | u16::from(d[n - 1]) << 8)
    }
}

/// Forward frequency = index x 0.0025 + offset x 0.00125 + 1510 MHz.
pub fn forward_mhz(offset_bit: i32, channel_index: i32) -> f64 {
    f64::from(channel_index) * 0.0025 + f64::from(offset_bit) * 0.00125 + 1510.0
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct SatLoc {
    pub id: i32,
    pub lon_deg: f64,
    pub primary_mhz: f64,
    pub alternate_mhz: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct PrimaryBearer {
    pub spot: i32,
    pub mhz: f64,
    pub fb_type: i32,
    pub fbearer: i32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Plmn {
    pub mcc: i32,
    pub mnc: i32,
    pub mnc_digits: usize,
}

impl Plmn {
    pub fn text(&self) -> String {
        format!("{:03}-{:0w$}", self.mcc, self.mnc, w = self.mnc_digits)
    }
}

/// What one carrier has said so far.
#[derive(Clone, Debug, PartialEq)]
pub struct CarrierSig {
    pub have_bb: bool,
    pub rnc: i32,
    pub net_ver: i32,
    pub frame_no: i32,
    pub fbearer: i32,
    pub bct_id: i32,
    pub spot_beam: i32,
    /// BeamInfo: 0 global, 1 regional, 2 narrow; -1 not heard.
    pub beam_type: i32,
    pub beam_spot: i32,
    /// The first entry is the satellite this bearer comes from.
    pub sats: Vec<SatLoc>,
    /// By spot-beam id.
    pub primaries: BTreeMap<i32, PrimaryBearer>,
    pub plmns: Vec<Plmn>,
    /// GPS time of frame number 0: year, month, day, hour, minute, second, ms.
    pub utc: Option<[i32; 7]>,
    /// Satellite state vector in units of 488 m.
    pub state: Option<[i32; 3]>,
    pub return_mhz: f64,
    pub return_bearer: i32,
    pub sched_reserved_sum: u32,
    pub sched_slots_sum: u32,
    pub schedules: u32,
    pub connections_listed: u32,
    pub spot_map_total: i32,
    pub spot_map_version: i32,
    pub bearer_table_entries: i32,
    pub gps_eph_prn: i32,
    /// The catalogue of the system information broadcast here.
    pub sys_info_index: String,
    pub broadcast_pdus: u64,
    pub connection_pdus: u64,
    pub addressed_pdus: u64,
    pub bad_pdus: u64,
    /// Per FEC block, subtype of the next frame (X4/16); -1 = as the unique word says.
    pub next_code_rate: [i32; 16],
    /// 1 = this block is 16-QAM in the next frame.
    pub next_code_mod16: [bool; 16],
    pub have_next_code: bool,
}

impl Default for CarrierSig {
    fn default() -> Self {
        CarrierSig {
            have_bb: false,
            rnc: -1,
            net_ver: -1,
            frame_no: -1,
            fbearer: -1,
            bct_id: -1,
            spot_beam: -1,
            beam_type: -1,
            beam_spot: -1,
            sats: Vec::new(),
            primaries: BTreeMap::new(),
            plmns: Vec::new(),
            utc: None,
            state: None,
            return_mhz: 0.0,
            return_bearer: -1,
            sched_reserved_sum: 0,
            sched_slots_sum: 0,
            schedules: 0,
            connections_listed: 0,
            spot_map_total: 0,
            spot_map_version: -1,
            bearer_table_entries: 0,
            gps_eph_prn: -1,
            sys_info_index: String::new(),
            broadcast_pdus: 0,
            connection_pdus: 0,
            addressed_pdus: 0,
            bad_pdus: 0,
            next_code_rate: [-1; 16],
            next_code_mod16: [false; 16],
            have_next_code: false,
        }
    }
}

fn sign12(v: i32) -> i32 {
    if v >= 2048 { v - 4096 } else { v }
}
fn sext(v: i32, bits: u32) -> i32 {
    let m = 1 << (bits - 1);
    (v ^ m) - m
}

pub fn describe_beam_type(t: i32) -> &'static str {
    match t {
        0 => "global",
        1 => "regional",
        2 => "narrow spot",
        _ => "unknown",
    }
}

pub fn fbearer_type_name(t: i32) -> &'static str {
    const N: [&str; 13] = [
        "?",
        "F80T1Q-4B",
        "F80T1X-4B",
        "F80T4.5X-8B",
        "F80T1Q-1B",
        "FR80T2.5X4/16-5B",
        "FR80T2.5X16-5B",
        "FR80T2.5X32-6B",
        "FR80T2.5X64-7B",
        "FR80T5X4/16-9B",
        "FR80T5X16-9B",
        "FR80T5X32-11B",
        "FR80T5X64-13B",
    ];
    usize::try_from(t)
        .ok()
        .and_then(|i| N.get(i))
        .copied()
        .unwrap_or("?")
}

pub fn return_bearer_type_name(t: i32) -> &'static str {
    const N: [&str; 16] = [
        "R20/80T0.5Q",
        "R20T1Q",
        "R5/20T2Q",
        "R5/20T4.5Q",
        "R20/80T1Q",
        "R5/20T1X",
        "R5/20T2X",
        "R5/20T4.5X",
        "R80T2.5X4",
        "R80T5X4",
        "R80T2.5X16",
        "R80T5X16",
        "R80T2.5X32",
        "R80T5X32",
        "R80T2.5X64",
        "R80T5X64",
    ];
    usize::try_from(t)
        .ok()
        .and_then(|i| N.get(i))
        .copied()
        .unwrap_or("?")
}

fn ew(lon: f64) -> String {
    format!("{:.1} {}", lon.abs(), if lon >= 0.0 { "E" } else { "W" })
}

/// "Inmarsat-4 F3 / Alphasat (98.0 W)" style name, or the longitude when not known.
pub fn describe_satellite(lon: f64) -> String {
    const K: [(f64, &str); 6] = [
        (-98.0, "Inmarsat-4 F3 / Alphasat"),
        (-53.0, "Inmarsat-3 / Atlantic West"),
        (24.9, "Alphasat"),
        (63.9, "Inmarsat-4 F1"),
        (143.5, "Inmarsat-4 F2"),
        (-15.0, "Inmarsat-5 region"),
    ];
    for (l, n) in K {
        if (lon - l).abs() < 1.5 {
            return format!("{n} ({})", ew(lon));
        }
    }
    ew(lon)
}

fn parse_avp_list(d: &[u8], s: &mut CarrierSig, line: &mut String) {
    let mut p = 0usize;
    while p < d.len() {
        let t = d[p];
        let len = usize::from(t & 7) + 1;
        if p + 1 + len > d.len() {
            break;
        }
        let v = &d[p + 1..p + 1 + len];
        let vi = |i: usize| i32::from(v[i]);
        match t {
            0xA9 | 0xAD => {
                // SatelliteLocation
                let mut sl = SatLoc {
                    id: vi(0) >> 4,
                    lon_deg: f64::from(sign12((vi(0) & 0xF) << 8 | vi(1))) / 10.0,
                    ..Default::default()
                };
                if t == 0xAD {
                    let a = vi(2) << 8 | vi(3);
                    let b = vi(4) << 8 | vi(5);
                    sl.primary_mhz = forward_mhz(a >> 15, a & 0x7FFF);
                    sl.alternate_mhz = forward_mhz(b >> 15, b & 0x7FFF);
                }
                let _ = write!(line, " satellite {} at {}", sl.id, ew(sl.lon_deg));
                if let Some(o) = s.sats.iter_mut().find(|o| o.id == sl.id) {
                    if t == 0xAD || o.lon_deg != sl.lon_deg {
                        *o = sl;
                    }
                } else if s.sats.len() < 16 {
                    s.sats.push(sl);
                }
            }
            0x21 => {
                // BeamInfo
                s.beam_type = vi(0) & 7;
                s.beam_spot = vi(1);
                let _ = write!(
                    line,
                    " beam {} {}",
                    describe_beam_type(s.beam_type),
                    s.beam_spot
                );
            }
            0xF2 | 0xF3 => {
                // PLMNInfo
                let (a, b, c) = (vi(0) >> 4, vi(0) & 15, vi(1) >> 4);
                let (m1, m2, m3) = (vi(1) & 15, vi(2) >> 4, vi(2) & 15);
                let pl = if m3 == 15 {
                    Plmn {
                        mcc: a * 100 + b * 10 + c,
                        mnc: m1 * 10 + m2,
                        mnc_digits: 2,
                    }
                } else {
                    Plmn {
                        mcc: a * 100 + b * 10 + c,
                        mnc: m1 * 100 + m2 * 10 + m3,
                        mnc_digits: 3,
                    }
                };
                let _ = write!(line, " network {}", pl.text());
                if !s.plmns.iter().any(|o| o.mcc == pl.mcc && o.mnc == pl.mnc) && s.plmns.len() < 16
                {
                    s.plmns.push(pl);
                }
            }
            0x1C..=0x1F if len >= 4 => {
                // PrimaryBearer
                let ch = vi(1) << 8 | vi(2);
                let b = PrimaryBearer {
                    spot: vi(0),
                    mhz: forward_mhz(ch >> 15, ch & 0x7FFF),
                    fbearer: (vi(3) >> 4) & 7,
                    fb_type: vi(3) & 15,
                };
                s.primaries.insert(b.spot, b);
            }
            0xD4 => {
                // UTCDateAndTime
                let u = [
                    2000 + (vi(0) >> 1),
                    (vi(0) & 1) << 3 | vi(1) >> 5,
                    vi(1) & 31,
                    vi(2) >> 3,
                    (vi(2) & 7) << 3 | vi(3) >> 5,
                    (vi(3) & 31) << 1 | vi(4) >> 7,
                    (vi(4) & 127) * 10,
                ];
                let _ = write!(
                    line,
                    " GPS time {:04}-{:02}-{:02} {:02}:{:02}:{:02}",
                    u[0], u[1], u[2], u[3], u[4], u[5]
                );
                s.utc = Some(u);
            }
            0xAC => {
                // SatelliteStateVectors
                s.state = Some([
                    sext(vi(0) << 3 | vi(1) >> 5, 11),
                    sext((vi(1) & 31) << 6 | vi(2) >> 2, 11),
                    sext((vi(2) & 3) << 12 | vi(3) << 4 | vi(4) >> 4, 14),
                ]);
            }
            0x90..=0x96 => {
                // ForwardBearerCodeRate
                s.have_next_code = true;
                s.next_code_rate = [-1; 16];
                s.next_code_mod16 = [false; 16];
                let mut base = 0i32;
                let mut last = -1i32;
                let mut ch: Vec<(i32, i32, bool)> = Vec::with_capacity(len);
                for &x in v {
                    let x = i32::from(x);
                    let (mii, bn, cr) = (x >> 7 == 1, x >> 4 & 7, sext(x & 15, 4));
                    if last >= 0 && bn <= last {
                        base += 8;
                    }
                    last = bn;
                    ch.push((base + bn, cr, mii));
                }
                for i in 0..ch.len() {
                    let from = ch[i].0.clamp(0, 15);
                    let to = ch.get(i + 1).map_or(16, |c| c.0.clamp(0, 16));
                    for b in from..to {
                        s.next_code_rate[b as usize] = ch[i].1 + 8;
                        s.next_code_mod16[b as usize] = ch[i].2;
                    }
                }
                line.push_str(" code-rate change");
            }
            0xAA => line.push_str(" access control"),
            0xF8..=0xFF => {
                let _ = write!(line, " NAS info ({len} octets)");
            }
            _ => {}
        }
        p += 1 + len;
    }
}

const PLAN_RESERVED_SHORT: [u32; 16] = [0, 8, 8, 7, 6, 5, 4, 8, 7, 6, 5, 4, 3, 2, 1, 0];
const PLAN_RESERVED_COUNT: [u32; 16] = [0, 2, 5, 4, 3, 2, 1, 8, 7, 6, 5, 4, 3, 2, 1, 0];

fn parse_return_schedule(d: &[u8], s: &mut CarrierSig, line: &mut String) {
    if d.len() < 3 {
        return;
    }
    let ch = i32::from(d[0]) << 8 | i32::from(d[1]);
    let mhz = f64::from(ch & 0x7FFF) * 0.0025 + f64::from(ch >> 15) * 0.00125 + 1611.5;
    let flags = d[2] >> 4;
    let bt_incl = flags & 8 != 0;
    let res_incl = flags & 4 != 0;
    let plans = usize::from(flags & 3) + 1;
    let mut nibble = 5usize;
    let mut get = || -> Option<u32> {
        let b = d.get(nibble / 2)?;
        let v = if nibble % 2 == 1 { b & 15 } else { b >> 4 };
        nibble += 1;
        Some(u32::from(v))
    };
    let (mut rbt, mut spot) = (-1i32, -1i32);
    if bt_incl {
        if let Some(r) = get() {
            rbt = r as i32;
        }
        if let (Some(a), Some(b)) = (get(), get()) {
            spot = (a * 16 + b) as i32;
        }
    }
    let (mut reserved, mut res, mut slots) = (0u32, 0u32, 0u32);
    for _ in 0..plans {
        let Some(p) = get() else { break };
        reserved += PLAN_RESERVED_SHORT[p as usize];
        res += PLAN_RESERVED_COUNT[p as usize];
        slots += 8;
    }
    if res_incl {
        for _ in 0..res.div_ceil(4) {
            let _ = get();
        }
    }
    let mut ids = 0u32;
    while let (Some(_), Some(_), Some(_)) = (get(), get(), get()) {
        ids += 1;
    }
    s.schedules = s.schedules.saturating_add(1);
    s.sched_reserved_sum = s.sched_reserved_sum.saturating_add(reserved);
    s.sched_slots_sum = s.sched_slots_sum.saturating_add(slots);
    s.connections_listed = s.connections_listed.saturating_add(ids);
    if ch != 0 && ch != 0xFFFF {
        s.return_mhz = mhz;
    }
    if rbt >= 0 {
        s.return_bearer = rbt;
    }
    let _ = write!(
        line,
        " return schedule {mhz:.4} MHz {reserved}/{slots} slots reserved, {ids} connection{}",
        if ids == 1 { "" } else { "s" }
    );
    if spot >= 0 && spot != 255 {
        let _ = write!(line, " spot {spot}");
    }
}

/// Header length of a PDU starting with `b0`; `None` for an addressed common-signalling PDU (not read)
/// and for a bad address field.
fn header_len(b0: u8) -> Result<usize, bool> {
    match b0 >> 4 & 3 {
        0 => Ok(1),
        1 => Ok(2),
        2 if b0 & 8 == 0 => Ok(4),
        2 => Err(true),
        _ => Err(false),
    }
}

/// Kind of a block from [`parse_block`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlockKind {
    /// No good PDU (decoder failure, or not this subtype).
    Bad,
    /// At least one valid CRC.
    Good,
    /// All zero.
    Empty,
}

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

// ---- test signal ----

/// What the test signal broadcasts.
#[derive(Clone, Debug)]
pub struct TxSig {
    pub rnc: i32,
    pub net_ver: i32,
    pub bct_id: i32,
    pub spot_beam: i32,
    pub fbearer: i32,
    pub beam_type: i32,
    pub sat_id: i32,
    pub lon_deg: f64,
    pub mcc: i32,
    pub mnc: i32,
    pub primary_mhz: f64,
    pub empty_later_blocks: bool,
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

fn put(o: &mut Vec<u8>, v: &[i32]) {
    o.extend(v.iter().map(|&x| x as u8));
}

fn sdu(o: &mut Vec<u8>, follows: bool, ty: u8, pay: &[u8]) {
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
fn pdu(o: &mut Vec<u8>, body: &[u8]) {
    let base = o.len();
    o.push(0x80 | 0x40 | 0x08 | 1);
    o.push(body.len() as u8);
    o.extend_from_slice(body);
    let c = crc_x25(&o[base..]);
    o.push((c & 255) as u8);
    o.push((c >> 8) as u8);
}

fn conn_pdu(o: &mut Vec<u8>, tbcn: usize, content: usize) {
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
