// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! EDACS control channel frames and messages (a port of `edacs_proto.cpp` and `edacs_msg.cpp`).
//!
//! A 30 ms frame of 288 bits at 9600 bit/s: 48 sync bits (dotting, the Barker word, dotting: 0x555557125555), then two
//! 28-bit messages with 12 BCH check bits each, every message sent three times with the middle copy inverted. The check
//! bits are the shortened BCH (40,28) code with g(x) = x^12 + x^10 + x^8 + x^5 + x^4 + x^3 + 1. The message layouts
//! (Standard / Networked and Extended Addressing) follow TIA/EIA TSB-69.3 as implemented in DSD-FME's edacs-fme.c and
//! US 7,546,135 B2 (credited in THIRD_PARTY.md); no code of them is copied.

pub const BAUD: f64 = 9600.0;
pub const SYNC_BITS: usize = 48;
pub const FRAME_BITS: usize = 288;
pub const SYNC: u64 = 0x5555_5712_5555;

pub fn bch(data28: u32) -> u32 {
    const G: u64 = 0x1539;
    let mut r = u64::from(data28 & 0xFFF_FFFF) << 12;
    for i in (12..=39).rev() {
        if (r >> i) & 1 == 1 {
            r ^= G << (i - 12);
        }
    }
    (r & 0xFFF) as u32
}

pub fn bch_ok(v: u64) -> bool {
    bch(((v >> 12) & 0xFFF_FFFF) as u32) == (v & 0xFFF) as u32
}

fn put(b: &mut Vec<u8>, v: u64, n: usize) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}

/// The bits of one frame (1 = the higher frequency).
pub fn encode_frame(a: u32, b: u32) -> Vec<u8> {
    let mut o = Vec::with_capacity(FRAME_BITS);
    put(&mut o, SYNC, SYNC_BITS);
    for w in [a, b] {
        let m = (u64::from(w & 0xFFF_FFFF) << 12) | u64::from(bch(w));
        put(&mut o, m, 40);
        put(&mut o, !m & 0xFF_FFFF_FFFF, 40);
        put(&mut o, m, 40);
    }
    o
}

/// Majority vote of a message (120 bits: copy, inverted copy, copy): the 40 bits and the disagreeing positions.
pub fn vote(b: &[u8]) -> (u64, u32) {
    let mut v = 0u64;
    let mut dis = 0;
    for i in 0..40 {
        let s = (b[i] & 1) + ((b[40 + i] & 1) ^ 1) + (b[80 + i] & 1);
        if s == 1 || s == 2 {
            dis += 1;
        }
        v = (v << 1) | u64::from(s >= 2);
    }
    (v, dis)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Layout {
    pub extended: bool,
    pub esk: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MsgType {
    #[default]
    Unknown,
    GroupAssign,
    IndividualAssign,
    DataAssign,
    InterconnectAssign,
    SiteId,
    AdjacentSite,
    CallEnd,
    LoginAck,
    StatusRequest,
    AllCall,
    SystemAssignedId,
    Other,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Msg {
    pub typ: MsgType,
    pub lcn: i32,
    pub gid: i32,
    pub lid: i32,
    pub source: i32,
    pub site: i32,
    pub area: i32,
    pub priority: i32,
    pub port: i32,
    pub status: i32,
    pub index: i32,
    pub emergency: bool,
    pub digital: bool,
    pub update: bool,
    pub failsoft: bool,
    pub scat: bool,
    pub aux: bool,
    pub tx_trunk: bool,
    pub individual: bool,
    pub raw: u32,
    pub other: &'static str,
}

impl Default for Msg {
    fn default() -> Self {
        Msg {
            typ: MsgType::Unknown,
            lcn: -1,
            gid: -1,
            lid: -1,
            source: -1,
            site: -1,
            area: -1,
            priority: -1,
            port: -1,
            status: -1,
            index: -1,
            emergency: false,
            digital: false,
            update: false,
            failsoft: false,
            scat: false,
            aux: false,
            tx_trunk: false,
            individual: false,
            raw: 0,
            other: "",
        }
    }
}

mod parse;
pub use parse::*;

/// The two words of a message (the test signal).
pub fn build(m: &Msg, l: &Layout) -> (u32, u32) {
    let (mut w1, mut w2) = (0u32, 0u32);
    let src = i64::from(m.source.max(0));
    if l.extended {
        match m.typ {
            MsgType::GroupAssign => {
                putw(&mut w1, 23, 5, if m.digital { 0x3 } else { 0x6 });
                putw(&mut w1, 17, 5, m.lcn.into());
                putw(&mut w1, 16, 1, m.update.into());
                putw(&mut w1, 0, 16, m.gid.into());
                putw(&mut w2, 21, 1, m.tx_trunk.into());
                putw(&mut w2, 20, 1, m.emergency.into());
                putw(&mut w2, 0, 20, src);
            }
            MsgType::IndividualAssign => {
                putw(&mut w1, 23, 5, 0x10);
                putw(&mut w1, 21, 1, m.digital.into());
                putw(&mut w1, 20, 1, m.update.into());
                putw(&mut w1, 0, 20, m.gid.into());
                putw(&mut w2, 20, 5, m.lcn.into());
                putw(&mut w2, 0, 20, src);
            }
            MsgType::SiteId => {
                putw(&mut w1, 23, 5, 0x1F);
                putw(&mut w1, 19, 4, 0xA);
                putw(&mut w1, 5, 7, m.area.max(0).into());
                putw(&mut w1, 12, 3, i64::from(m.site) >> 5);
                putw(&mut w1, 0, 5, m.site.into());
            }
            _ => {}
        }
    } else {
        match m.typ {
            MsgType::GroupAssign => {
                let lid = i64::from(m.lid.max(0));
                putw(
                    &mut w1,
                    25,
                    3,
                    i64::from(m.digital) * 2 + i64::from(m.emergency),
                );
                putw(&mut w1, 18, 7, lid >> 7);
                putw(&mut w2, 17, 7, lid);
                putw(&mut w1, 12, 5, m.lcn.into());
                putw(&mut w1, 11, 1, m.tx_trunk.into());
                putw(&mut w1, 0, 11, m.gid.into());
            }
            MsgType::IndividualAssign => {
                putw(&mut w1, 25, 3, 7);
                putw(&mut w1, 22, 3, 5);
                putw(&mut w1, 21, 1, m.tx_trunk.into());
                putw(&mut w1, 15, 5, m.lcn.into());
                putw(&mut w1, 14, 1, m.digital.into());
                putw(&mut w1, 0, 14, m.gid.into());
                putw(&mut w2, 0, 14, src);
            }
            MsgType::StatusRequest => {
                putw(&mut w1, 25, 3, 7);
                putw(&mut w1, 14, 8, m.status.into());
                putw(&mut w1, 0, 14, m.lid.into());
            }
            MsgType::LoginAck => {
                putw(&mut w1, 25, 3, 6);
                putw(&mut w1, 14, 11, m.gid.into());
                putw(&mut w1, 0, 14, m.lid.into());
            }
            MsgType::CallEnd => {
                putw(&mut w1, 25, 3, 7);
                putw(&mut w1, 22, 3, 6);
                putw(&mut w1, 19, 1, 1);
                putw(&mut w1, 14, 5, m.lcn.into());
                putw(&mut w1, 0, 14, m.lid.max(0).into());
            }
            MsgType::SiteId => {
                putw(&mut w1, 25, 3, 7);
                putw(&mut w1, 22, 3, 7);
                putw(&mut w1, 17, 5, 0x08);
                putw(&mut w1, 12, 5, m.lcn.into());
                putw(&mut w1, 9, 3, m.priority.max(0).into());
                putw(&mut w1, 7, 1, m.scat.into());
                putw(&mut w1, 6, 1, m.failsoft.into());
                putw(&mut w1, 5, 1, m.aux.into());
                putw(&mut w1, 0, 5, m.site.into());
            }
            MsgType::AdjacentSite => {
                putw(&mut w1, 25, 3, 7);
                putw(&mut w1, 22, 3, 7);
                putw(&mut w1, 17, 5, 0x01);
                putw(&mut w1, 12, 5, m.lcn.into());
                putw(&mut w1, 9, 3, m.index.into());
                putw(&mut w1, 4, 5, m.site.into());
            }
            _ => {}
        }
    }
    if l.esk != 0 {
        w1 = (w1 ^ ((l.esk & 0xFF) << 20)) & 0xFFF_FFFF;
        w2 = (w2 ^ ((l.esk & 0xFF) << 20)) & 0xFFF_FFFF;
    }
    (w1, w2)
}

pub fn type_name(t: MsgType) -> &'static str {
    match t {
        MsgType::GroupAssign => "group call assignment",
        MsgType::IndividualAssign => "individual call assignment",
        MsgType::DataAssign => "data call assignment",
        MsgType::InterconnectAssign => "interconnect assignment",
        MsgType::SiteId => "site ID",
        MsgType::AdjacentSite => "adjacent site",
        MsgType::CallEnd => "call end",
        MsgType::LoginAck => "login acknowledge",
        MsgType::StatusRequest => "status",
        MsgType::AllCall => "system all-call",
        MsgType::SystemAssignedId => "system assigned ID",
        MsgType::Other => "other command",
        MsgType::Unknown => "unknown",
    }
}

pub fn describe(m: &Msg) -> String {
    let e = if m.emergency { ", emergency" } else { "" };
    let dg = if m.digital { ", digital" } else { "" };
    match m.typ {
        MsgType::GroupAssign => {
            let k = if m.update { "update" } else { "call" };
            if m.lid >= 0 {
                format!(
                    "group {k}, LCN {}, group {}, unit {}{e}{dg}",
                    m.lcn, m.gid, m.lid
                )
            } else {
                format!("group {k}, LCN {}, group {}{e}{dg}", m.lcn, m.gid)
            }
        }
        MsgType::IndividualAssign => format!(
            "individual call, LCN {}, unit {}, from {}{dg}",
            m.lcn, m.gid, m.source
        ),
        MsgType::DataAssign => format!(
            "data call, LCN {}, {} {}, port {}",
            m.lcn,
            if m.lid >= 0 { "unit" } else { "group" },
            if m.lid >= 0 { m.lid } else { m.gid },
            m.port
        ),
        MsgType::InterconnectAssign => format!(
            "interconnect, LCN {}, {} {}",
            m.lcn,
            if m.individual { "unit" } else { "group" },
            if m.individual { m.lid } else { m.gid }
        ),
        MsgType::SiteId => {
            if m.area >= 0 {
                format!("site {}, area {}", m.site, m.area)
            } else {
                format!(
                    "site {}, control channel LCN {}, priority {}{}{}{}",
                    m.site,
                    m.lcn,
                    m.priority,
                    if m.failsoft { ", failsoft" } else { "" },
                    if m.scat { ", SCAT" } else { "" },
                    if m.aux { ", auxiliary" } else { "" }
                )
            }
        }
        MsgType::AdjacentSite => format!(
            "adjacent site {}, control channel LCN {}, index {}",
            m.site, m.lcn, m.index
        ),
        MsgType::CallEnd => format!("call end (drop), LCN {}", m.lcn),
        MsgType::LoginAck => format!("login, group {}, unit {}", m.gid, m.lid),
        MsgType::StatusRequest => {
            if m.status == 248 {
                format!("status request, unit {}", m.lid)
            } else {
                format!("status {:03}, unit {}", m.status, m.lid)
            }
        }
        MsgType::AllCall => format!("system all-call, LCN {}", m.lcn),
        MsgType::SystemAssignedId => format!("system assigned ID {}, group {}", m.status, m.gid),
        MsgType::Other => m.other.to_string(),
        MsgType::Unknown => "not interpreted".into(),
    }
}

#[cfg(test)]
mod tests;
