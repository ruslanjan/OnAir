// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-SUN band and channel plans, the MPDU builder of the test signal and text helpers. Port of core/src/wisun/wisun_proto.cpp;
// the PHY header, PN9 whitening, the FCS and the frame parser are rust/rusty_air_sdr_wisun.

use super::*;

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

pub(super) fn put24(v: &mut Vec<u8>, x: u32) {
    v.extend_from_slice(&x.to_le_bytes()[..3]);
}

pub(super) fn header_ie(v: &mut Vec<u8>, id: u16, body: &[u8]) {
    v.extend_from_slice(&(((body.len() & 0x7F) as u16) | (id << 7)).to_le_bytes());
    v.extend_from_slice(body);
}

pub(super) fn wh(v: &mut Vec<u8>, sub: u8, body: &[u8]) {
    let mut b = vec![sub];
    b.extend_from_slice(body);
    header_ie(v, 0x2A, &b);
}

pub(super) fn channels(v: &mut Vec<u8>, s: &Schedule) {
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

pub(super) fn sub_short(v: &mut Vec<u8>, sub: u16, body: &[u8]) {
    v.extend_from_slice(&(((body.len() & 0xFF) as u16) | (sub << 8)).to_le_bytes());
    v.extend_from_slice(body);
}

pub(super) fn sub_long(v: &mut Vec<u8>, sub: u16, body: &[u8]) {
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
