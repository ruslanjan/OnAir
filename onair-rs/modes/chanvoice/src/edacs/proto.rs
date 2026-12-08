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

fn bits(w: u32, shift: u32, n: u32) -> i32 {
    ((w >> shift) & ((1u32 << n) - 1)) as i32
}
fn bit(w: u32, shift: u32) -> bool {
    (w >> shift) & 1 == 1
}
fn putw(w: &mut u32, shift: u32, n: u32, v: i64) {
    let m = (1u32 << n) - 1;
    *w &= !(m << shift);
    *w |= ((v as u32) & m) << shift;
}

pub fn parse(mut w1: u32, mut w2: u32, l: &Layout) -> Msg {
    let mut m = Msg::default();
    w1 &= 0xFFF_FFFF;
    w2 &= 0xFFF_FFFF;
    if l.esk != 0 {
        w1 = (w1 ^ ((l.esk & 0xFF) << 20)) & 0xFFF_FFFF;
        w2 = (w2 ^ ((l.esk & 0xFF) << 20)) & 0xFFF_FFFF;
    }
    m.raw = w1;
    let other = |m: &mut Msg, s: &'static str| {
        m.typ = MsgType::Other;
        m.other = s;
    };
    if l.extended {
        let (mt1, mt2) = (bits(w1, 23, 5), bits(w1, 19, 4));
        if mt1 == 0x1F {
            match mt2 {
                0x1 => {
                    m.typ = MsgType::AdjacentSite;
                    m.lcn = bits(w1, 12, 5);
                    m.index = bits(w1, 8, 4);
                    m.site = bits(w1, 0, 8);
                }
                0xA => {
                    m.typ = MsgType::SiteId;
                    m.site = (((w1 & 0x7000) >> 7) | (w1 & 0x1F)) as i32;
                    m.area = bits(w1, 5, 7);
                }
                0x0 => other(&mut m, "initiate test call"),
                0xB => other(&mut m, "dynamic regroup plan bitmap"),
                0xC => other(&mut m, "supergroup patch"),
                0x4 | 0x7 | 0x8 | 0xD => other(&mut m, "system command"),
                _ => {}
            }
        } else if mt1 == 0x3 || mt1 == 0x6 {
            m.typ = MsgType::GroupAssign;
            m.digital = mt1 == 0x3;
            m.lcn = bits(w1, 17, 5);
            m.update = bit(w1, 16);
            m.gid = bits(w1, 0, 16);
            m.tx_trunk = bit(w2, 21);
            m.emergency = bit(w2, 20);
            m.lid = bits(w2, 0, 20);
            m.source = m.lid;
        } else if mt1 == 0x10 {
            m.typ = MsgType::IndividualAssign;
            m.individual = true;
            m.lcn = bits(w2, 20, 5);
            m.digital = bit(w1, 21);
            m.update = bit(w1, 20);
            m.gid = bits(w1, 0, 20);
            m.lid = bits(w2, 0, 20);
            m.source = m.lid;
        } else if mt1 == 0x2 {
            m.typ = MsgType::DataAssign;
            m.gid = bits(w1, 0, 16);
            m.source = bits(w2, 0, 20);
        } else if mt1 == 0x1 {
            other(&mut m, "TDMA group grant");
        } else if mt1 == 0x12 {
            other(&mut m, "call end / unkey");
        } else if mt1 == 0x16 {
            m.typ = MsgType::AllCall;
            m.digital = bit(w1, 16);
            m.update = bit(w1, 15);
            m.source = bits(w2, 0, 20);
        } else if mt1 == 0x19 {
            other(&mut m, "group message");
        }
    } else {
        let (a, b, d) = (bits(w1, 25, 3), bits(w1, 22, 3), bits(w1, 17, 5));
        if a <= 3 {
            m.typ = MsgType::GroupAssign;
            m.digital = a & 2 != 0;
            m.emergency = a & 1 != 0;
            m.lid = (bits(w1, 18, 7) << 7) | bits(w2, 17, 7);
            m.lcn = bits(w1, 12, 5);
            m.tx_trunk = bit(w1, 11);
            m.gid = bits(w1, 0, 11);
            m.source = m.lid;
        } else if a == 5 {
            m.typ = MsgType::DataAssign;
            m.individual = bit(w1, 24);
            m.port = (bits(w1, 20, 3) << 3) | bits(w2, 20, 3);
            m.lcn = bits(w1, 15, 5);
            if bit(w1, 14) {
                m.lid = bits(w1, 0, 14);
            } else {
                m.gid = bits(w1, 0, 11);
            }
        } else if a == 6 {
            m.typ = MsgType::LoginAck;
            m.gid = bits(w1, 14, 11);
            m.lid = bits(w1, 0, 14);
        } else if a == 7 {
            match b {
                0 => {
                    m.typ = MsgType::StatusRequest;
                    m.status = bits(w1, 14, 8);
                    m.lid = bits(w1, 0, 14);
                }
                1 => {
                    m.typ = MsgType::InterconnectAssign;
                    m.lcn = bits(w1, 15, 5);
                    if bit(w1, 14) {
                        m.individual = true;
                        m.lid = bits(w1, 0, 14);
                    } else {
                        m.gid = bits(w1, 0, 11);
                    }
                    let c = bits(w1, 20, 2);
                    m.digital = c & 1 != 0;
                    m.tx_trunk = c & 2 != 0;
                }
                3 => {
                    m.typ = MsgType::GroupAssign;
                    m.update = true;
                    m.lcn = bits(w1, 15, 5);
                    let c = bits(w1, 20, 2);
                    m.digital = c & 1 != 0;
                    m.tx_trunk = c & 2 != 0;
                    if bit(w1, 14) {
                        m.typ = MsgType::IndividualAssign;
                        m.individual = true;
                        m.gid = bits(w1, 0, 14);
                        m.lid = m.gid;
                        m.source = bits(w2, 0, 14);
                    } else {
                        m.gid = bits(w1, 0, 11);
                        m.emergency = bit(w1, 13);
                    }
                }
                4 => {
                    m.typ = MsgType::SystemAssignedId;
                    m.gid = bits(w1, 0, 11);
                    m.status = bits(w1, 11, 11);
                }
                5 => {
                    m.typ = MsgType::IndividualAssign;
                    m.individual = true;
                    m.tx_trunk = bit(w1, 21);
                    m.lcn = bits(w1, 15, 5);
                    m.digital = bit(w1, 14);
                    m.gid = bits(w1, 0, 14);
                    m.source = bits(w2, 0, 14);
                    m.lid = m.source;
                }
                6 => {
                    m.lcn = bits(w1, 14, 5);
                    m.lid = bits(w1, 0, 14);
                    if bit(w1, 19) {
                        m.typ = MsgType::CallEnd;
                    } else {
                        other(&mut m, "console unkey");
                    }
                }
                7 => match d {
                    0x01 => {
                        m.typ = MsgType::AdjacentSite;
                        m.lcn = bits(w1, 12, 5);
                        m.index = bits(w1, 9, 3);
                        m.site = bits(w1, 4, 5);
                    }
                    0x08..=0x0B => {
                        m.typ = MsgType::SiteId;
                        m.lcn = bits(w1, 12, 5);
                        m.priority = bits(w1, 9, 3);
                        m.scat = bit(w1, 7);
                        m.failsoft = bit(w1, 6);
                        m.aux = bit(w1, 5);
                        m.site = bits(w1, 0, 5);
                    }
                    0x0F => {
                        m.typ = MsgType::AllCall;
                        m.lcn = bits(w1, 12, 5);
                        m.digital = bit(w1, 11);
                        m.update = bit(w1, 10);
                        m.tx_trunk = bit(w1, 9);
                        m.lid = bits(w1, 0, 7) | (bits(w2, 1, 7) << 6);
                    }
                    0x00 => other(&mut m, "cancel dynamic regroup"),
                    0x02 => other(&mut m, "extended site options"),
                    0x04 => other(&mut m, "regroup plan bitmap"),
                    0x05 => other(&mut m, "auxiliary control channel"),
                    0x06 => other(&mut m, "initiate test call"),
                    0x07 => other(&mut m, "unit enable / disable"),
                    0x10 => other(&mut m, "dynamic regrouping"),
                    _ => {}
                },
                _ => {}
            }
        }
    }
    if matches!(
        m.typ,
        MsgType::GroupAssign | MsgType::IndividualAssign | MsgType::CallEnd
    ) && !(1..=25).contains(&m.lcn)
    {
        m.typ = MsgType::Unknown;
    }
    m
}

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
mod tests {
    use super::*;
    #[test]
    fn roundtrip() {
        for ext in [false, true] {
            let l = Layout {
                extended: ext,
                esk: 0,
            };
            let m = Msg {
                typ: MsgType::GroupAssign,
                lcn: 3,
                gid: 777,
                lid: 4321,
                source: 4321,
                ..Msg::default()
            };
            let (a, b) = build(&m, &l);
            let p = parse(a, b, &l);
            assert_eq!(
                (p.typ, p.lcn, p.gid, p.lid),
                (MsgType::GroupAssign, 3, 777, 4321)
            );
        }
        let f = encode_frame(0x1234567, 0xABCDEF0);
        let (v, d) = vote(&f[48..168]);
        assert!(bch_ok(v) && d == 0 && (v >> 12) as u32 == 0x1234567);
    }
}
