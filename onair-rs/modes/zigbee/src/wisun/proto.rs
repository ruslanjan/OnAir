// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-SUN band and channel plans, the MPDU builder of the test signal and text helpers. Port of core/src/wisun/wisun_proto.cpp;
//! the PHY header, PN9 whitening, the FCS and the frame parser are rust/onair_wisun.

use crate::ieee154::mac::{addr_text, short_text};
use onair_common::text::Buf;
pub use onair_wisun::ie::Schedule;
pub use onair_wisun::mac::Frame;
use onair_wisun::{names, phy};

/// Start-of-frame delimiters (phyMRFSKSFD = 0), most significant bit first after the 0101 preamble.
pub const SFD_UNCODED: u16 = 0x904E;
pub const SFD_CODED: u16 = 0x6F4E;

pub const UTT_PA: i32 = 0;
pub const UTT_PAS: i32 = 1;
pub const UTT_PC: i32 = 2;
pub const UTT_PCS: i32 = 3;
pub const UTT_DATA: i32 = 4;
pub const UTT_ACK: i32 = 5;
pub const UTT_EAPOL: i32 = 6;
pub const UTT_LPA: i32 = 7;
pub const UTT_LPAS: i32 = 8;
pub const UTT_LPC: i32 = 9;
pub const UTT_LPCS: i32 = 10;

/// One region's band (the Wi-SUN frequency band table).
#[derive(Clone, Copy, Debug)]
pub struct BandPlan {
    pub id: &'static str,
    pub name: &'static str,
    pub reg_domain: i32,
    pub lo_mhz: f64,
    pub hi_mhz: f64,
    /// A part of the band without channels (Brazil), 0 none.
    pub gap_lo_mhz: f64,
    pub gap_hi_mhz: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhyRate {
    /// bit/s, 0 none.
    pub bit_rate: u32,
    pub mod_index: f64,
}

/// One channel spacing of a band plan with the FSK modes it carries.
#[derive(Clone, Copy, Debug)]
pub struct ChannelPlan {
    pub region: &'static str,
    pub op_class: i32,
    pub ch0_mhz: f64,
    pub spacing_khz: f64,
    pub channels: i32,
    pub rates: [PhyRate; 2],
}

const fn bp(
    id: &'static str,
    name: &'static str,
    rd: i32,
    lo: f64,
    hi: f64,
    glo: f64,
    ghi: f64,
) -> BandPlan {
    BandPlan {
        id,
        name,
        reg_domain: rd,
        lo_mhz: lo,
        hi_mhz: hi,
        gap_lo_mhz: glo,
        gap_hi_mhz: ghi,
    }
}

pub const BAND_PLANS: &[BandPlan] = &[
    bp(
        "ANZ",
        "Australia / New Zealand",
        0x08,
        915.0,
        928.0,
        0.0,
        0.0,
    ),
    bp("NA", "North America", 0x01, 902.0, 928.0, 0.0, 0.0),
    bp("MX", "Mexico", 0x06, 902.0, 928.0, 0.0, 0.0),
    bp("BZ", "Brazil", 0x07, 902.0, 928.0, 907.5, 915.0),
    bp("JP", "Japan", 0x02, 920.0, 928.0, 0.0, 0.0),
    bp("KR", "Korea", 0x09, 917.0, 923.5, 0.0, 0.0),
    bp("PH", "Philippines", 0x0A, 915.0, 918.0, 0.0, 0.0),
    bp("MY", "Malaysia", 0x0B, 919.0, 923.0, 0.0, 0.0),
    bp("HK", "Hong Kong", 0x0C, 920.0, 925.0, 0.0, 0.0),
    bp("SG", "Singapore (920 MHz)", 0x0D, 920.0, 925.0, 0.0, 0.0),
    bp("SG866", "Singapore (866 MHz)", 0x10, 866.0, 869.0, 0.0, 0.0),
    bp("TH", "Thailand", 0x0E, 920.0, 925.0, 0.0, 0.0),
    bp("VN", "Vietnam", 0x0F, 920.0, 925.0, 0.0, 0.0),
    bp("EU863", "Europe (863 MHz)", 0x03, 863.0, 870.0, 0.0, 0.0),
    bp("EU870", "Europe (870 MHz)", 0x03, 870.0, 876.0, 0.0, 0.0),
    bp("IN", "India", 0x05, 865.0, 867.0, 0.0, 0.0),
    bp("CN470", "China (470 MHz)", 0x04, 470.0, 510.0, 0.0, 0.0),
    bp("CN779", "China (779 MHz)", 0x04, 779.0, 787.0, 0.0, 0.0),
    bp("CN920", "China (920 MHz)", 0x04, 920.5, 924.5, 0.0, 0.0),
    bp("WW", "Worldwide 2.4 GHz", 0x00, 2400.0, 2483.5, 0.0, 0.0),
];

pub fn band_plan(id: &str) -> Option<&'static BandPlan> {
    BAND_PLANS.iter().find(|b| b.id == id)
}

/// The plan a receiver tuned here most likely wants.
pub fn band_plan_for(mhz: f64) -> &'static BandPlan {
    let id = if (900.0..914.5).contains(&mhz) {
        "NA"
    } else if (862.0..870.0).contains(&mhz) {
        "EU863"
    } else if (870.0..877.0).contains(&mhz) {
        "EU870"
    } else if (469.0..511.0).contains(&mhz) {
        "CN470"
    } else if (778.0..788.0).contains(&mhz) {
        "CN779"
    } else if (2399.0..2485.0).contains(&mhz) {
        "WW"
    } else {
        "ANZ"
    };
    band_plan(id).unwrap_or(&BAND_PLANS[0])
}

const R50H1: PhyRate = PhyRate {
    bit_rate: 50_000,
    mod_index: 1.0,
};
const R50: PhyRate = PhyRate {
    bit_rate: 50_000,
    mod_index: 0.5,
};
const R100: PhyRate = PhyRate {
    bit_rate: 100_000,
    mod_index: 0.5,
};
const R150: PhyRate = PhyRate {
    bit_rate: 150_000,
    mod_index: 0.5,
};
const R200: PhyRate = PhyRate {
    bit_rate: 200_000,
    mod_index: 0.5,
};
const R300: PhyRate = PhyRate {
    bit_rate: 300_000,
    mod_index: 0.5,
};
const NONE: PhyRate = PhyRate {
    bit_rate: 0,
    mod_index: 0.5,
};

const fn cp(
    region: &'static str,
    op: i32,
    ch0: f64,
    sp: f64,
    n: i32,
    a: PhyRate,
    b: PhyRate,
) -> ChannelPlan {
    ChannelPlan {
        region,
        op_class: op,
        ch0_mhz: ch0,
        spacing_khz: sp,
        channels: n,
        rates: [a, b],
    }
}

pub const CHANNEL_PLANS: &[ChannelPlan] = &[
    cp("ANZ", 1, 915.2, 200.0, 64, R50H1, NONE),
    cp("ANZ", 2, 915.4, 400.0, 32, R100, R150),
    cp("NA", 1, 902.2, 200.0, 129, R50H1, NONE),
    cp("NA", 2, 902.4, 400.0, 64, R100, R150),
    cp("NA", 3, 902.6, 600.0, 42, R200, R300),
    cp("MX", 1, 902.2, 200.0, 129, R50H1, NONE),
    cp("MX", 2, 902.4, 400.0, 64, R100, R150),
    cp("BZ", 1, 902.2, 200.0, 129, R50H1, NONE),
    cp("BZ", 2, 902.4, 400.0, 64, R100, R150),
    cp("BZ", 3, 902.6, 600.0, 42, R200, R300),
    cp("JP", 1, 920.6, 200.0, 38, R50H1, NONE),
    cp("JP", 2, 920.9, 400.0, 18, R100, R150),
    cp("JP", 3, 920.8, 600.0, 12, R200, R300),
    cp("KR", 1, 917.1, 200.0, 32, R50H1, NONE),
    cp("KR", 2, 917.3, 400.0, 16, R100, R150),
    cp("PH", 1, 915.2, 200.0, 14, R50H1, NONE),
    cp("PH", 2, 915.4, 400.0, 7, R100, R150),
    cp("MY", 1, 919.2, 200.0, 19, R50H1, NONE),
    cp("MY", 2, 919.4, 400.0, 10, R100, R150),
    cp("HK", 1, 920.2, 200.0, 24, R50H1, NONE),
    cp("HK", 2, 920.4, 400.0, 12, R100, R150),
    cp("SG", 1, 920.2, 200.0, 24, R50H1, NONE),
    cp("SG", 2, 920.4, 400.0, 12, R100, R150),
    cp("SG866", 1, 866.1, 100.0, 29, R50, NONE),
    cp("SG866", 2, 866.1, 200.0, 15, R100, NONE),
    cp("SG866", 3, 866.3, 400.0, 7, R150, NONE),
    cp("TH", 1, 920.2, 200.0, 24, R50H1, NONE),
    cp("TH", 2, 920.4, 400.0, 12, R100, R150),
    cp("VN", 1, 920.2, 200.0, 24, R50H1, NONE),
    cp("VN", 2, 920.4, 400.0, 12, R100, R150),
    cp("EU863", 1, 863.1, 100.0, 69, R50, NONE),
    cp("EU863", 2, 863.1, 200.0, 35, R100, NONE),
    cp("EU870", 1, 870.1, 100.0, 59, R50, NONE),
    cp("EU870", 2, 870.2, 200.0, 30, R100, NONE),
    cp("IN", 1, 865.1, 100.0, 19, R50, NONE),
    cp("IN", 2, 865.1, 200.0, 10, R100, NONE),
    cp("CN470", 1, 470.2, 200.0, 199, R50H1, NONE),
    cp("CN779", 1, 779.2, 200.0, 39, R50H1, NONE),
    cp("CN779", 2, 779.4, 400.0, 19, R100, R150),
    cp("CN920", 1, 920.625, 250.0, 16, R50H1, R100),
    cp("WW", 1, 2400.2, 200.0, 416, R50H1, NONE),
    cp("WW", 2, 2400.4, 400.0, 207, R100, R150),
];

pub fn plans_of(region: &str) -> Vec<ChannelPlan> {
    CHANNEL_PLANS
        .iter()
        .filter(|p| p.region == region)
        .copied()
        .collect()
}

pub fn channel_mhz(p: &ChannelPlan, ch: i32) -> f64 {
    p.ch0_mhz + ch as f64 * p.spacing_khz / 1000.0
}

/// The channel exists: inside the plan and not in the band plan's gap.
pub fn channel_usable(p: &ChannelPlan, ch: i32) -> bool {
    if ch < 0 || ch >= p.channels {
        return false;
    }
    match band_plan(p.region) {
        Some(b) if b.gap_hi_mhz > b.gap_lo_mhz => {
            let f = channel_mhz(p, ch);
            let h = p.spacing_khz / 2000.0;
            f + h <= b.gap_lo_mhz || f - h >= b.gap_hi_mhz
        }
        _ => true,
    }
}

/// The nearest channel of the plan (-1 outside it or in the gap).
pub fn channel_of(p: &ChannelPlan, mhz: f64) -> i32 {
    let k = (mhz - p.ch0_mhz) * 1000.0 / p.spacing_khz;
    if !k.is_finite() || k.abs() > 1e6 {
        return -1;
    }
    let ch = (k + if k >= 0.0 { 0.5 } else { -0.5 }) as i32;
    if !channel_usable(p, ch) {
        return -1;
    }
    if (k - ch as f64).abs() <= 0.5 { ch } else { -1 }
}

pub fn add_fcs(m: &mut Vec<u8>, fcs2: bool) {
    if fcs2 {
        let c = phy::crc16(m);
        m.extend_from_slice(&c.to_le_bytes());
    } else {
        let c = phy::crc32(m);
        m.extend_from_slice(&c.to_le_bytes());
    }
}

pub fn bytes_text(b: &[u8]) -> String {
    String::from_utf8_lossy(b).into_owned()
}

pub fn eui_text(e: u64) -> String {
    addr_text(e)
}

pub fn src_text(f: &Frame) -> String {
    match f.src_mode {
        3 => eui_text(f.src_ext),
        2 => short_text(f.src_short),
        _ => "-".into(),
    }
}

pub fn dst_text(f: &Frame) -> String {
    match f.dest_mode {
        3 => eui_text(f.dest_ext),
        2 if f.dest_short == 0xFFFF => "broadcast".into(),
        2 => short_text(f.dest_short),
        _ if f.kind == 1 || f.kind == 2 => "broadcast".into(),
        _ => "-".into(),
    }
}

fn fixed_fmt(prec: u8, v: f64, out: &mut [u8; 64]) -> usize {
    let s = format!("{:.*}", prec as usize, v);
    let n = s.len().min(64);
    out[..n].copy_from_slice(&s.as_bytes()[..n]);
    n
}

/// One line about a schedule; empty when it is not present.
pub fn schedule_text(s: &Schedule) -> String {
    let mut b = [0u8; 256];
    let mut w = Buf::new(&mut b);
    names::schedule_text(&mut w, s, fixed_fmt);
    bytes_text(w.as_bytes())
}

pub fn utt_name(t: i32) -> &'static str {
    names::utt_name(t)
}

pub fn frame_type_name(t: i32) -> &'static str {
    names::frame_type_name(t)
}

// ---------------------------------------------------------------- building (test signal)

/// A frame to build (wisun_proto.h Build).
#[derive(Clone)]
pub struct Build {
    pub utt: i32,
    pub secured: bool,
    pub key_index: u8,
    pub frame_counter: u32,
    /// None: suppressed.
    pub seq: Option<u8>,
    /// 0: none.
    pub src: u64,
    pub dst: u64,
    pub src_pan_present: bool,
    pub pan: u16,
    pub ack_req: bool,
    pub ufsi: u32,
    pub bt: bool,
    pub bsn: u16,
    pub bio: u32,
    pub rsl_dbm: Option<i32>,
    pub ea: u64,
    pub lbc: bool,
    pub lfn_bcast_ms: u32,
    pub us: Option<Schedule>,
    pub bs: Option<Schedule>,
    pub pan_ie: bool,
    pub pan_size: u16,
    pub routing_cost: u16,
    pub tps_version: u8,
    pub use_parent_bs: bool,
    pub net_name: String,
    pub pan_version: Option<u16>,
    pub gtk_hash: bool,
    pub phy_modes: Vec<u8>,
    pub mpx_id: Option<u16>,
    pub kmp_id: Option<u8>,
    pub payload: Vec<u8>,
}

impl Default for Build {
    fn default() -> Self {
        Build {
            utt: UTT_DATA,
            secured: false,
            key_index: 1,
            frame_counter: 0,
            seq: None,
            src: 0,
            dst: 0,
            src_pan_present: false,
            pan: 0xFFFF,
            ack_req: false,
            ufsi: 0,
            bt: false,
            bsn: 0,
            bio: 0,
            rsl_dbm: None,
            ea: 0,
            lbc: false,
            lfn_bcast_ms: 60000,
            us: None,
            bs: None,
            pan_ie: false,
            pan_size: 0,
            routing_cost: 0,
            tps_version: 1,
            use_parent_bs: true,
            net_name: String::new(),
            pan_version: None,
            gtk_hash: false,
            phy_modes: Vec::new(),
            mpx_id: None,
            kmp_id: None,
            payload: Vec::new(),
        }
    }
}

fn put24(v: &mut Vec<u8>, x: u32) {
    v.extend_from_slice(&x.to_le_bytes()[..3]);
}

fn header_ie(v: &mut Vec<u8>, id: u16, body: &[u8]) {
    v.extend_from_slice(&(((body.len() & 0x7F) as u16) | (id << 7)).to_le_bytes());
    v.extend_from_slice(body);
}

fn wh(v: &mut Vec<u8>, sub: u8, body: &[u8]) {
    let mut b = vec![sub];
    b.extend_from_slice(body);
    header_ie(v, 0x2A, &b);
}

fn channels(v: &mut Vec<u8>, s: &Schedule) {
    v.push(((s.ch_plan & 7) | ((s.ch_function & 7) << 3)) as u8);
    match s.ch_plan {
        0 => v.extend_from_slice(&[s.reg_domain as u8, s.op_class as u8]),
        1 => {
            put24(v, (s.ch0_mhz * 1000.0 + 0.5) as u32);
            v.push(s.spacing_code as u8);
            v.extend_from_slice(&(s.num_channels as u16).to_le_bytes());
        }
        _ => v.extend_from_slice(&[s.reg_domain as u8, s.ch_plan_id as u8]),
    }
    if s.ch_function == 0 {
        v.extend_from_slice(&(s.fixed_channel as u16).to_le_bytes());
    }
}

fn sub_short(v: &mut Vec<u8>, sub: u16, body: &[u8]) {
    v.extend_from_slice(&(((body.len() & 0xFF) as u16) | (sub << 8)).to_le_bytes());
    v.extend_from_slice(body);
}

fn sub_long(v: &mut Vec<u8>, sub: u16, body: &[u8]) {
    v.extend_from_slice(&(((body.len() & 0x7FF) as u16) | (sub << 11) | 0x8000).to_le_bytes());
    v.extend_from_slice(body);
}

/// A MAC frame without the FCS.
pub fn build_mpdu(b: &Build) -> Vec<u8> {
    let mut v = Vec::new();
    let dm: u16 = if b.dst != 0 { 3 } else { 0 };
    let sm: u16 = if b.src != 0 { 3 } else { 0 };
    let seq_sup = b.seq.is_none();
    let pan_comp = if dm != 0 { true } else { !b.src_pan_present };
    let fc: u16 = 1
        | if b.secured { 1 << 3 } else { 0 }
        | if b.ack_req { 1 << 5 } else { 0 }
        | if pan_comp { 1 << 6 } else { 0 }
        | if seq_sup { 1 << 8 } else { 0 }
        | (1 << 9)
        | (dm << 10)
        | (2 << 12)
        | (sm << 14);
    v.extend_from_slice(&fc.to_le_bytes());
    if let Some(s) = b.seq {
        v.push(s);
    }
    if dm == 0 && sm == 3 && b.src_pan_present {
        v.extend_from_slice(&b.pan.to_le_bytes());
    }
    if dm == 3 {
        v.extend_from_slice(&b.dst.to_le_bytes());
    }
    if sm == 3 {
        v.extend_from_slice(&b.src.to_le_bytes());
    }
    if b.secured {
        v.push(0x0E);
        v.extend_from_slice(&b.frame_counter.to_le_bytes());
        v.push(b.key_index);
    }
    let mut u = vec![(b.utt & 0x0F) as u8];
    put24(&mut u, b.ufsi);
    wh(&mut v, 0x01, &u);
    if b.bt {
        let mut u = b.bsn.to_le_bytes().to_vec();
        put24(&mut u, b.bio);
        wh(&mut v, 0x02, &u);
    }
    if let Some(r) = b.rsl_dbm {
        wh(&mut v, 0x04, &[(r + 174) as u8]);
    }
    if b.ea != 0 {
        wh(&mut v, 0x09, &b.ea.to_le_bytes());
    }
    if b.lbc {
        let mut u = Vec::new();
        put24(&mut u, b.lfn_bcast_ms);
        u.push(5);
        wh(&mut v, 0x80, &u);
    }
    let mut pies = Vec::new();
    if !b.secured {
        let mut wp = Vec::new();
        if let Some(us) = &b.us {
            let mut u = vec![
                us.dwell_ms as u8,
                us.clock_drift as u8,
                us.timing_accuracy as u8,
            ];
            channels(&mut u, us);
            sub_long(&mut wp, 1, &u);
        }
        if let Some(bs) = &b.bs {
            let mut u = bs.bcast_interval_ms.to_le_bytes().to_vec();
            u.extend_from_slice(&(bs.bsi as u16).to_le_bytes());
            u.extend_from_slice(&[
                bs.dwell_ms as u8,
                bs.clock_drift as u8,
                bs.timing_accuracy as u8,
            ]);
            channels(&mut u, bs);
            sub_long(&mut wp, 2, &u);
        }
        if b.pan_ie {
            let mut u = b.pan_size.to_le_bytes().to_vec();
            u.extend_from_slice(&b.routing_cost.to_le_bytes());
            u.push((b.use_parent_bs as u8) | 2 | ((b.tps_version & 7) << 5));
            sub_short(&mut wp, 0x04, &u);
        }
        if !b.net_name.is_empty() {
            sub_short(&mut wp, 0x05, b.net_name.as_bytes());
        }
        if let Some(pv) = b.pan_version {
            sub_short(&mut wp, 0x06, &pv.to_le_bytes());
        }
        if b.gtk_hash {
            sub_short(&mut wp, 0x07, &[0x5A; 32]);
        }
        if !b.phy_modes.is_empty() {
            let mut u = vec![b.phy_modes.len() as u8];
            u.extend_from_slice(&b.phy_modes);
            sub_short(&mut wp, 0x08, &u);
        }
        if !wp.is_empty() {
            sub_long(&mut pies, 0x4, &wp);
        }
        if let Some(mpx) = b.mpx_id {
            let mut u = vec![0u8];
            u.extend_from_slice(&mpx.to_le_bytes());
            if let Some(k) = b.kmp_id {
                u.push(k);
            }
            u.extend_from_slice(&b.payload);
            sub_long(&mut pies, 0x3, &u);
        }
    }
    if !pies.is_empty() || b.secured {
        header_ie(&mut v, 0x7E, &[]);
        v.extend_from_slice(&pies);
    } else {
        header_ie(&mut v, 0x7F, &[]);
    }
    if b.secured || b.mpx_id.is_none() {
        v.extend_from_slice(&b.payload);
    }
    v
}
