// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
pub(super) fn crc_good(d: &[u8]) -> bool {
    d.len() >= 2 && {
        let n = d.len();
        crc_x25(&d[..n - 2]) == (u16::from(d[n - 2]) | u16::from(d[n - 1]) << 8)
    }
}

/// Forward frequency = index x 0.0025 + offset x 0.00125 + 1510 MHz.
pub fn forward_mhz(offset_bit: i32, channel_index: i32) -> f64 {
    f64::from(channel_index) * 0.0025 + f64::from(offset_bit) * 0.00125 + 1510.0
}

impl Plmn {
    pub fn text(&self) -> String {
        format!("{:03}-{:0w$}", self.mcc, self.mnc, w = self.mnc_digits)
    }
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

pub(super) fn sign12(v: i32) -> i32 {
    if v >= 2048 { v - 4096 } else { v }
}

pub(super) fn sext(v: i32, bits: u32) -> i32 {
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

pub(super) fn ew(lon: f64) -> String {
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

pub(super) fn parse_avp_list(d: &[u8], s: &mut CarrierSig, line: &mut String) {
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

pub(super) fn parse_return_schedule(d: &[u8], s: &mut CarrierSig, line: &mut String) {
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
pub(super) fn header_len(b0: u8) -> Result<usize, bool> {
    match b0 >> 4 & 3 {
        0 => Ok(1),
        1 => Ok(2),
        2 if b0 & 8 == 0 => Ok(4),
        2 => Err(true),
        _ => Err(false),
    }
}
