// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MPT 1327 control channel codewords (a port of `core/src/mpt1327/mpt1327_proto.cpp`), written from the public
//! signalling standard (MPT 1327, 1997 issue, sections 3 and 5): 64-bit codewords (48 information bits + 15 check bits
//! of a (63,48) cyclic code + 1 parity bit), the codeword synchronisation sequence and the address codeword layouts.
//!
//! A codeword is held in a `u64` with codeword bit 1 (the first one transmitted) as bit 63 and bit 64 as bit 0.

/// Control channel codeword synchronisation sequence SYNC, bit 1 first (section 3.2.1.1).
pub const SYNC: u16 = 0xC4D7;
/// Traffic channel sequence SYNT (section 3.2.1.2); not used by the control channel receiver.
pub const SYNT: u16 = 0x3B28;

/// Generator polynomial X15 + X14 + X13 + X11 + X4 + X2 + 1 without the X15 term (section 3.2.3).
const POLY: u32 = 0x6815;

fn crc15(info48: u64) -> u32 {
    let mut reg = 0u32;
    for i in (0..48).rev() {
        let inb = ((info48 >> i) & 1) as u32;
        let fb = ((reg >> 14) & 1) ^ inb;
        reg = (reg << 1) & 0x7FFF;
        if fb != 0 {
            reg ^= POLY;
        }
    }
    reg
}

/// Codeword bits 49 .. 64 of the information bits 1 .. 48 (bit 1 in bit 47).
pub fn check_bits(info48: u64) -> u16 {
    let info48 = info48 & 0xFFFF_FFFF_FFFF;
    let c = crc15(info48) ^ 1; // the final check bit of the (63,48) code is inverted
    let w63 = (info48 << 15) | u64::from(c);
    ((c << 1) | (w63.count_ones() & 1)) as u16 // even parity over the whole codeword
}

/// The 64-bit codeword of 48 information bits.
pub fn encode(info48: u64) -> u64 {
    let info48 = info48 & 0xFFFF_FFFF_FFFF;
    (info48 << 16) | u64::from(check_bits(info48))
}

/// The check bits and the parity agree with the information bits.
pub fn valid(cw: u64) -> bool {
    check_bits(cw >> 16) == (cw & 0xFFFF) as u16
}

/// A word with exactly one wrong bit is repaired; true when it was (the code has distance 6: Appendix 2).
pub fn correct(cw: &mut u64) -> bool {
    if valid(*cw) {
        return false;
    }
    for i in 0..64 {
        if valid(*cw ^ (1u64 << i)) {
            *cw ^= 1u64 << i;
            return true;
        }
    }
    false
}

/// Codeword bits `first .. first+count-1` (1-based) as a number, first bit most significant.
pub fn field(cw: u64, first: u32, count: u32) -> u32 {
    let shift = 64 - (first - 1) - count;
    ((cw >> shift) & ((1u64 << count) - 1)) as u32
}

/// The special idents of section 4, Table 4-1.
pub fn special_ident(ident: i32) -> Option<&'static str> {
    Some(match ident {
        8191 => "ALLI",
        8190 => "TSCI",
        8189 => "IPFIXI",
        8188 => "SDMI",
        8187 => "DIVERTI",
        8186 => "INCI",
        8185 => "REGI",
        8103 => "DNI",
        8102 => "PABXI",
        8101 => "PSTNGI",
        0 => "DUMMYI",
        _ => return None,
    })
}

/// A unit address: 7-bit prefix and 13-bit ident, -1 where absent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Address {
    pub pfix: i32,
    pub ident: i32,
}

impl Default for Address {
    fn default() -> Self {
        Address {
            pfix: -1,
            ident: -1,
        }
    }
}

impl Address {
    pub fn new(pfix: i32, ident: i32) -> Address {
        Address { pfix, ident }
    }
    /// "prefix/ident", "ident N" without a prefix, "-" when absent.
    pub fn text(&self) -> String {
        if self.ident < 0 {
            return "-".into();
        }
        if let Some(s) = special_ident(self.ident) {
            return s.into();
        }
        if (8121..=8135).contains(&self.ident) {
            return format!("short-form ident {}", self.ident - 8120);
        }
        if self.pfix < 0 {
            return format!("ident {}", self.ident);
        }
        format!("{}/{}", self.pfix, self.ident)
    }
}

/// One address codeword in words.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Message {
    /// Mnemonic: GTC, ALH, ACK, AHY, BCAST ...
    pub kind: String,
    pub detail: String,
    /// PFIX/IDENT1.
    pub called: Address,
    /// IDENT2 (without a prefix of its own).
    pub caller: Address,
    /// Channel number (GTC: the allocated channel; BCAST: the control channel announced), -1 none.
    pub channel: i32,
    /// System identity (BCAST, MARK), -1 none.
    pub sys: i32,
    pub cw: u64,
}

const ALOHA: [&str; 8] = [
    "ALH", "ALHS", "ALHD", "ALHE", "ALHR", "ALHX", "ALHF", "reserved",
];
const ALOHA_TEXT: [&str; 8] = [
    "any single codeword message invited",
    "invited, except RQD",
    "invited, except RQS",
    "emergency requests only",
    "registration or emergency requests",
    "invited, except RQR",
    "fall-back mode",
    "reserved",
];
const ACK: [&str; 8] = [
    "ACK", "ACKI", "ACKQ", "ACKX", "ACKV", "ACKE", "ACKT", "ACKB",
];
const ACK_TEXT: [&str; 8] = [
    "acknowledgement",
    "intermediate acknowledgement",
    "call queued",
    "message rejected",
    "called unit unavailable",
    "emergency call acknowledged",
    "try on the given address",
    "call-back or negative acknowledgement",
];
const AHOY: [&str; 8] = [
    "AHY", "spare", "AHYX", "reserved", "reserved", "AHYP", "AHYQ", "AHYC",
];
const AHOY_TEXT: [&str; 8] = [
    "availability check",
    "spare (customisation)",
    "cancel alert / waiting state",
    "reserved",
    "reserved",
    "called unit presence check",
    "status message",
    "short data invitation",
];
const MISC: [&str; 8] = [
    "MARK", "MAINT", "CLEAR", "MOVE", "BCAST", "reserved", "reserved", "reserved",
];
const MISC_TEXT: [&str; 8] = [
    "control channel marker",
    "call maintenance",
    "clear down from allocated channel",
    "move to control channel",
    "system parameter broadcast",
    "reserved",
    "reserved",
    "reserved",
];
const OPER: [&str; 8] = [
    "pressel on",
    "pressel off",
    "periodic message",
    "disconnect",
    "customised",
    "reserved",
    "clear down units not labelled by this address",
    "disable user transmission",
];

/// The control channel system codeword: bit 1 = 0, SYS in bits 2 .. 16, final 16 bits = SYNC.
pub fn decode_ccsc(cw: u64) -> Option<i32> {
    if field(cw, 1, 1) != 0 || (cw & 0xFFFF) as u16 != SYNC {
        return None;
    }
    Some(field(cw, 2, 15) as i32)
}

/// An address codeword (bit 1 = 1); None for a data codeword. The check bits are not tested here.
pub fn decode_address(cw: u64) -> Option<Message> {
    if field(cw, 1, 1) != 1 {
        return None;
    }
    let mut m = Message {
        cw,
        channel: -1,
        sys: -1,
        ..Message::default()
    };
    let f = |a, b| field(cw, a, b);
    let pfix = f(2, 7) as i32;
    let ident1 = f(9, 13) as i32;
    if f(22, 1) == 0 {
        // the go-to-channel structure (section 5.4)
        m.kind = "GTC".into();
        m.called = Address::new(pfix, ident1);
        m.channel = f(24, 10) as i32;
        m.caller = Address::new(-1, f(34, 13) as i32);
        m.detail = format!(
            "go to channel {}, {}",
            m.channel,
            if f(23, 1) != 0 {
                "data (audio muted)"
            } else {
                "speech"
            }
        );
        return Some(m);
    }
    let cat = f(23, 3);
    if cat == 0 {
        let typ = f(26, 2);
        let func = f(28, 3) as usize;
        if typ == 3 {
            // miscellaneous (5.5.4)
            m.kind = MISC[func].into();
            m.detail = MISC_TEXT[func].into();
            match func {
                0 => {
                    // MARK: CHAN4 (bits 2-5), A, SYS (7-21)
                    m.sys = f(7, 15) as i32;
                    m.detail = format!(
                        "{}, system {}, control channel (low 4 bits) {}",
                        MISC_TEXT[0],
                        m.sys,
                        f(2, 4)
                    );
                }
                1 => {
                    // MAINT: PFIX/IDENT1, CHAN (31-40), OPER (41-43)
                    m.called = Address::new(pfix, ident1);
                    m.channel = f(31, 10) as i32;
                    m.detail = format!(
                        "call maintenance on channel {}: {}",
                        m.channel,
                        OPER[f(41, 3) as usize]
                    );
                }
                2 => {
                    // CLEAR: CHAN (2-11), CONT (12-21)
                    m.channel = f(2, 10) as i32;
                    let cont = f(12, 10);
                    m.detail = if cont != 0 {
                        format!(
                            "clear down from channel {}, move to control channel {cont}",
                            m.channel
                        )
                    } else {
                        format!("clear down from channel {}", m.channel)
                    };
                }
                3 => {
                    // MOVE: PFIX/IDENT1, CONT (31-40), (M) (41-45)
                    m.called = Address::new(pfix, ident1);
                    m.channel = f(31, 10) as i32;
                    m.detail = format!(
                        "move to control channel {} (address qualifier {})",
                        m.channel,
                        f(41, 5)
                    );
                }
                4 => {
                    // BCAST: SYSDEF in bits 2 .. 6, SYS in bits 7 .. 21 (section 5.5.4.5)
                    let sysdef = f(2, 5);
                    m.sys = f(7, 15) as i32;
                    match sysdef {
                        0 | 1 | 4 | 5 => {
                            m.channel = f(31, 10) as i32;
                            let what = match sysdef {
                                0 => "control channel announced",
                                1 => "control channel withdrawn",
                                4 => "adjacent site control channel",
                                _ => "vote now advice",
                            };
                            m.detail =
                                format!("{what}, system {}, control channel {}", m.sys, m.channel);
                            if sysdef >= 4 {
                                let adj = f(45, 4);
                                if adj != 0 {
                                    m.detail += &format!(", site {adj}");
                                }
                            }
                        }
                        2 => {
                            // PER (31), IVAL (32-36), PON (37), ID (38)
                            let per = f(31, 1) == 0;
                            m.detail = format!(
                                "call maintenance parameters, system {}: {}, pressel on {}, MAINT address {}",
                                m.sys,
                                if per {
                                    format!("periodic messages every {} s", f(32, 5))
                                } else {
                                    "no periodic messages".into()
                                },
                                if f(37, 1) != 0 { "not sent" } else { "sent" },
                                if f(38, 1) != 0 { "individual" } else { "group" }
                            );
                        }
                        3 => m.detail = format!("registration parameters, system {}", m.sys),
                        _ => {
                            m.detail = format!(
                                "broadcast type {sysdef}, system {} (reserved or spare)",
                                m.sys
                            )
                        }
                    }
                }
                _ => m.called = Address::new(pfix, ident1), // reserved functions: shown as sent
            }
            return Some(m);
        }
        m.called = Address::new(pfix, ident1);
        match typ {
            0 => {
                // Aloha (5.5.1): CHAN4 31-34, WT 35-37, RSVD 38-39, (M) 40-44, (N) 45-48
                m.kind = ALOHA[func].into();
                m.detail = format!(
                    "{}, control channel (low 4 bits) {}, wait {}, address bits {}, aloha number {}",
                    ALOHA_TEXT[func],
                    f(31, 4),
                    f(35, 3),
                    f(40, 5),
                    f(45, 4)
                );
            }
            1 => {
                // acknowledgements (5.5.2): IDENT2 31-43, QUAL 44, (N) 45-48
                m.kind = ACK[func].into();
                m.caller = Address::new(-1, f(31, 13) as i32);
                m.detail = format!("{}, qualifier {}", ACK_TEXT[func], f(44, 1));
            }
            _ => {
                // ahoys (5.5.3.2), IDENT2 31-43
                m.kind = AHOY[func].into();
                m.caller = Address::new(-1, f(31, 13) as i32);
                m.detail = AHOY_TEXT[func].into();
                if func == 0 {
                    // AHY: D 44, POINT 45, CHECK 46, E 47, AD 48
                    m.detail = format!(
                        "availability check of the {} unit, {}{}{}{}",
                        if f(45, 1) != 0 { "calling" } else { "called" },
                        if f(44, 1) != 0 { "data" } else { "speech" },
                        if f(46, 1) != 0 {
                            ", readiness checked"
                        } else {
                            ""
                        },
                        if f(47, 1) != 0 { ", emergency" } else { "" },
                        if f(48, 1) != 0 {
                            ", data codeword follows"
                        } else {
                            ""
                        }
                    );
                } else if func == 6 {
                    m.detail = format!("status message {}", f(44, 5));
                } else if func == 7 {
                    m.detail = format!(
                        "short data invitation, descriptor {}, {} slots",
                        f(46, 3),
                        f(44, 2)
                    );
                }
            }
        }
        return Some(m);
    }
    m.called = Address::new(pfix, ident1);
    match cat {
        1 => {
            if f(26, 1) != 0 {
                // HEAD (5.6.2): LEN 27-28, PFIX2 29-35, IDENT2 36-48
                m.kind = "HEAD".into();
                m.caller = Address::new(f(29, 7) as i32, f(36, 13) as i32);
                let n = f(27, 2);
                m.detail = format!(
                    "short data message header, {} data codeword{} follow",
                    n + 1,
                    if n != 0 { "s" } else { "" }
                );
            } else {
                m.kind = "SAM".into();
                m.detail = "single address message".into();
            }
        }
        2 => {
            m.kind = "STDDATA".into();
            m.detail = "standard data call set-up".into();
        }
        5 => {
            m.kind = "STDACK".into();
            m.detail = "standard data acknowledgement or selective acknowledgement".into();
        }
        _ => {
            m.kind = "RSVD".into();
            m.detail = format!("category {cat} (reserved or spare)");
        }
    }
    Some(m)
}

// ---- codeword builders (the test signal; a port of `mpt1327_gen.cpp`)

fn put(info: u64, first: u32, count: u32, v: u32) -> u64 {
    let shift = 48 - (first - 1) - count;
    let mask = ((1u64 << count) - 1) << shift;
    (info & !mask) | ((u64::from(v) << shift) & mask)
}

fn general(pfix: u32, ident1: u32, cat: u32, typ: u32, func: u32, params18: u32) -> u64 {
    let mut i = put(0, 1, 1, 1);
    i = put(i, 2, 7, pfix);
    i = put(i, 9, 13, ident1);
    i = put(i, 22, 1, 1);
    i = put(i, 23, 3, cat);
    i = put(i, 26, 2, typ);
    i = put(i, 28, 3, func);
    i = put(i, 31, 18, params18);
    encode(i)
}

/// The control channel system codeword: CCS chosen so that the check bits equal SYNC (a 16 x 16 system over GF(2):
/// the check bits are affine in the information bits).
pub fn make_ccsc(sys: u32) -> u64 {
    let mut base = put(0, 2, 15, sys);
    base = put(base, 33, 16, 0xAAAA);
    let c0 = check_bits(base);
    let mut col = [0u16; 16];
    for (k, c) in col.iter_mut().enumerate() {
        *c = check_bits(put(base, 17, 16, 1 << (15 - k))) ^ c0;
    }
    let want = SYNC ^ c0;
    let mut rows = [0u32; 16];
    for (r, row) in rows.iter_mut().enumerate() {
        for (k, c) in col.iter().enumerate() {
            if (c >> r) & 1 != 0 {
                *row |= 1 << k;
            }
        }
        if (want >> r) & 1 != 0 {
            *row |= 1 << 16;
        }
    }
    let mut pivot = [usize::MAX; 16];
    let mut next = 0;
    for (k, pv) in pivot.iter_mut().enumerate() {
        let Some(p) = (next..16).find(|&r| (rows[r] >> k) & 1 != 0) else {
            continue;
        };
        rows.swap(p, next);
        let pr = rows[next];
        for (r, row) in rows.iter_mut().enumerate() {
            if r != next && (*row >> k) & 1 != 0 {
                *row ^= pr;
            }
        }
        *pv = next;
        next += 1;
    }
    let mut ccs = 0u32;
    for (k, &p) in pivot.iter().enumerate() {
        if p != usize::MAX && (rows[p] >> 16) & 1 != 0 {
            ccs |= 1 << (15 - k);
        }
    }
    encode(put(base, 17, 16, ccs))
}

pub fn make_gtc(pfix: u32, ident1: u32, d: u32, chan: u32, ident2: u32, n: u32) -> u64 {
    let mut i = put(0, 1, 1, 1);
    i = put(i, 2, 7, pfix);
    i = put(i, 9, 13, ident1);
    i = put(i, 22, 1, 0);
    i = put(i, 23, 1, d);
    i = put(i, 24, 10, chan);
    i = put(i, 34, 13, ident2);
    i = put(i, 47, 2, n);
    encode(i)
}

pub fn make_aloha(pfix: u32, ident1: u32, func: u32, chan4: u32, wt: u32, m: u32, n: u32) -> u64 {
    general(
        pfix,
        ident1,
        0,
        0,
        func,
        (chan4 << 14) | (wt << 11) | (m << 4) | n,
    )
}

pub fn make_ack(pfix: u32, ident1: u32, func: u32, ident2: u32, qual: u32, n: u32) -> u64 {
    general(pfix, ident1, 0, 1, func, (ident2 << 5) | (qual << 4) | n)
}

pub fn make_ahy(pfix: u32, ident1: u32, func: u32, params18: u32) -> u64 {
    general(pfix, ident1, 0, 2, func, params18)
}

pub fn make_bcast(sysdef: u32, sys: u32, params18: u32) -> u64 {
    let mut i = put(0, 1, 1, 1);
    i = put(i, 2, 5, sysdef);
    i = put(i, 7, 15, sys);
    i = put(i, 22, 1, 1);
    i = put(i, 23, 3, 0);
    i = put(i, 26, 2, 3);
    i = put(i, 28, 3, 4);
    i = put(i, 31, 18, params18);
    encode(i)
}

/// Announce (0), withdraw (1) or adjacent site (4) control channel.
pub fn make_bcast_channel(sysdef: u32, sys: u32, chan: u32, adjsite: u32) -> u64 {
    let mut p = chan << 8;
    if sysdef == 4 {
        p |= adjsite & 15;
    }
    make_bcast(sysdef, sys, p)
}

/// A data codeword with 47 bits of information (bit 1 = 0).
pub fn make_data(info47: u64) -> u64 {
    encode(info47 & 0x7FFF_FFFF_FFFF)
}

/// Bits of a control channel transmission: a preamble of bit reversals ending in 0, SYNC, the first address codeword,
/// then a CCSC and an address codeword for every further one, and a final CCSC.
pub fn control_channel_bits(sys: u32, addr: &[u64], preamble: usize) -> Vec<u8> {
    let mut b = Vec::with_capacity(preamble + 16 + addr.len() * 128 + 64);
    for i in 0..preamble {
        b.push(((i & 1) ^ 1) as u8);
    }
    crate::common::push_bits(&mut b, u64::from(SYNC), 16);
    let ccsc = make_ccsc(sys);
    for (k, &a) in addr.iter().enumerate() {
        if k > 0 {
            crate::common::push_bits(&mut b, ccsc, 64);
        }
        crate::common::push_bits(&mut b, a, 64);
    }
    crate::common::push_bits(&mut b, ccsc, 64);
    b
}
