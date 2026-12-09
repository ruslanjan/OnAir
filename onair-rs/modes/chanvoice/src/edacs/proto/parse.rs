// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Message layouts follow TIA/EIA TSB-69.3 as implemented in DSD-FME's edacs-fme.c and US 7,546,135 B2
// (credited in THIRD_PARTY.md); no code of them is copied.

//! Parse a message from the two words of a frame.

use super::*;

pub(super) fn bits(w: u32, shift: u32, n: u32) -> i32 {
    ((w >> shift) & ((1u32 << n) - 1)) as i32
}
pub(super) fn bit(w: u32, shift: u32) -> bool {
    (w >> shift) & 1 == 1
}
pub(super) fn putw(w: &mut u32, shift: u32, n: u32, v: i64) {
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
