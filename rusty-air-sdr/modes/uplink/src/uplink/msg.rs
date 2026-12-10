// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Mode S uplink (1030 MHz) message layer (C++ `uplink_msg.cpp`): the uplink formats UF0, 4, 5, 11, 16, 20, 21
//! and 24, their fields, and the address / parity field.
//!
//! Source: ICAO Annex 10 Vol. IV 3.1.2 (formats, fields, codes) and 4.3.8.4 (ACAS resolution messages in UF16).
//! Bit numbers are the standard's (bit 1 is the first, most significant bit). The AP field is the 24 parity bits
//! XOR the address (all ones for the UF11 all-call), so the address comes back as AP XOR the CRC of the rest.

use rusty_air_sdr_adsb::crc;

/// One uplink message as bits (56 or 112).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    pub b: [u8; 14],
    pub nbits: usize,
}

impl Default for Frame {
    fn default() -> Self {
        Frame {
            b: [0; 14],
            nbits: 56,
        }
    }
}

/// The decoded fields of one uplink message.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Uplink {
    pub uf: i32,
    pub nbits: usize,
    pub b: [u8; 14],
    pub ap: u32,
    /// AP XOR parity (UF11: 0xFFFFFF for a good all-call).
    pub addr: u32,
    /// UF11 whose address came back as all ones.
    pub all_call_ok: bool,
    // UF11
    pub pr: i32,
    pub ic: i32,
    pub cl: i32,
    /// The interrogator code: II 0-15 or SI 1-63 (-1 none), from UF11 IC/CL or the IIS / SIS of SD.
    pub ii: i32,
    pub si: i32,
    // UF4 / 5 / 20 / 21
    pub pc: i32,
    pub rr: i32,
    pub di: i32,
    pub sd: i32,
    pub rrs: i32,
    pub lss: i32,
    /// The Comm-B register asked for (RR >= 16); bds1 0: air-initiated Comm-B; -1 none.
    pub bds1: i32,
    pub bds2: i32,
    // UF0 / 16
    pub rl: i32,
    pub aq: i32,
    pub ds: i32,
    // UF16 resolution message (UDS 0x30)
    pub ra: bool,
    pub uds: i32,
    pub mtb: i32,
    pub cvc: i32,
    pub vrc: i32,
    pub chc: i32,
    pub hrc: i32,
    pub hsb: i32,
    pub vsb: i32,
    /// The address of the ACAS aircraft sending it.
    pub mid: u32,
    // UF24
    pub rc: i32,
    pub nc: i32,
}

/// Bits `first ..= first + count - 1` (1-based, MSB first).
pub fn get_bits(m: &[u8], first: usize, count: usize) -> u32 {
    let mut v = 0u32;
    for i in 0..count {
        let b = first - 1 + i;
        let byte = m.get(b >> 3).copied().unwrap_or(0);
        v = (v << 1) | ((byte >> (7 - (b & 7))) & 1) as u32;
    }
    v
}

/// Write `count` bits of `value` from bit `first` (1-based, MSB first).
pub fn set_bits(m: &mut [u8], first: usize, count: usize, value: u32) {
    for i in 0..count {
        let b = first - 1 + i;
        let Some(byte) = m.get_mut(b >> 3) else {
            return;
        };
        let mask = 0x80u8 >> (b & 7);
        if (value >> (count - 1 - i)) & 1 != 0 {
            *byte |= mask;
        } else {
            *byte &= !mask;
        }
    }
}

/// The parity of the first `nbits - 24` bits.
pub fn parity(b: &[u8], nbits: usize) -> u32 {
    crc::parity(b, nbits as i32)
}

/// 56, 112, or 0 for a format that is not defined.
pub fn uf_length(uf: i32) -> usize {
    match uf {
        0 | 4 | 5 | 11 => 56,
        16 | 20 | 21 | 24 => 112,
        _ => 0,
    }
}

/// The uplink format of the first byte (UF24 and up: 24).
pub fn uf_of(b0: u8) -> i32 {
    if b0 >> 6 == 3 { 24 } else { (b0 >> 3) as i32 }
}

/// Fill AP: parity XOR address.
pub fn finish(f: &mut Frame, addr: u32) {
    let ap = parity(&f.b, f.nbits) ^ (addr & 0xFF_FFFF);
    let n = f.nbits;
    set_bits(&mut f.b, n - 23, 24, ap);
}

pub fn uf0(addr: u32, rl: i32, aq: i32, ds: i32) -> Frame {
    let mut f = Frame::default();
    set_bits(&mut f.b, 1, 5, 0);
    set_bits(&mut f.b, 9, 1, rl as u32);
    set_bits(&mut f.b, 14, 1, aq as u32);
    set_bits(&mut f.b, 15, 8, ds as u32);
    finish(&mut f, addr);
    f
}

pub fn uf45(uf: i32, addr: u32, pc: i32, rr: i32, di: i32, sd: i32) -> Frame {
    let mut f = Frame::default();
    head45(&mut f, uf, pc, rr, di, sd);
    finish(&mut f, addr);
    f
}

fn head45(f: &mut Frame, uf: i32, pc: i32, rr: i32, di: i32, sd: i32) {
    set_bits(&mut f.b, 1, 5, uf as u32);
    set_bits(&mut f.b, 6, 3, pc as u32);
    set_bits(&mut f.b, 9, 5, rr as u32);
    set_bits(&mut f.b, 14, 3, di as u32);
    set_bits(&mut f.b, 17, 16, sd as u32);
}

pub fn uf11(pr: i32, ic: i32, cl: i32) -> Frame {
    let mut f = Frame::default();
    set_bits(&mut f.b, 1, 5, 11);
    set_bits(&mut f.b, 6, 4, pr as u32);
    set_bits(&mut f.b, 10, 4, ic as u32);
    set_bits(&mut f.b, 14, 3, cl as u32);
    finish(&mut f, 0xFF_FFFF);
    f
}

pub fn uf16(addr: u32, rl: i32, aq: i32, mu: &[u8; 7]) -> Frame {
    let mut f = Frame {
        nbits: 112,
        ..Frame::default()
    };
    set_bits(&mut f.b, 1, 5, 16);
    set_bits(&mut f.b, 9, 1, rl as u32);
    set_bits(&mut f.b, 14, 1, aq as u32);
    f.b[4..11].copy_from_slice(mu);
    finish(&mut f, addr);
    f
}

pub fn uf2021(uf: i32, addr: u32, pc: i32, rr: i32, di: i32, sd: i32, ma: &[u8; 7]) -> Frame {
    let mut f = Frame {
        nbits: 112,
        ..Frame::default()
    };
    head45(&mut f, uf, pc, rr, di, sd);
    f.b[4..11].copy_from_slice(ma);
    finish(&mut f, addr);
    f
}

pub fn uf24(addr: u32, rc: i32, nc: i32, mc: &[u8; 10]) -> Frame {
    let mut f = Frame {
        nbits: 112,
        ..Frame::default()
    };
    set_bits(&mut f.b, 1, 2, 3);
    set_bits(&mut f.b, 3, 2, rc as u32);
    set_bits(&mut f.b, 5, 4, nc as u32);
    for (i, &m) in mc.iter().enumerate() {
        set_bits(&mut f.b, 9 + 8 * i, 8, m as u32);
    }
    finish(&mut f, addr);
    f
}

/// SD for DI 7 (and 0 / 1 with rrs 0).
pub fn sd_iis(iis: i32, rrs: i32) -> i32 {
    (iis & 15) << 12 | (rrs & 15) << 8
}

/// SD for DI 3.
pub fn sd_sis(sis: i32, lss: i32, rrs: i32) -> i32 {
    (sis & 63) << 10 | (lss & 1) << 9 | (rrs & 15) << 5
}

/// The MU field of a UF16 ACAS resolution message (UDS 0x30).
pub fn ra_mu(
    mid: u32,
    mtb: i32,
    cvc: i32,
    vrc: i32,
    chc: i32,
    hrc: i32,
    hsb: i32,
    vsb: i32,
) -> [u8; 7] {
    let mut m = [0u8; 14];
    // MU is bits 33-88 of the message; written here at the same bit numbers, then copied out
    set_bits(&mut m, 33, 8, 0x30);
    set_bits(&mut m, 42, 1, mtb as u32);
    set_bits(&mut m, 43, 2, cvc as u32);
    set_bits(&mut m, 45, 2, vrc as u32);
    set_bits(&mut m, 47, 3, chc as u32);
    set_bits(&mut m, 50, 3, hrc as u32);
    set_bits(&mut m, 56, 5, hsb as u32);
    set_bits(&mut m, 61, 4, vsb as u32);
    set_bits(&mut m, 65, 24, mid);
    let mut mu = [0u8; 7];
    mu.copy_from_slice(&m[4..11]);
    mu
}

/// The fields of a message; None when the length does not fit the format.
pub fn decode(b: &[u8], nbits: usize) -> Option<Uplink> {
    if b.len() < nbits / 8 || b.is_empty() {
        return None;
    }
    let mut u = Uplink {
        uf: uf_of(b[0]),
        ii: -1,
        si: -1,
        bds1: -1,
        bds2: -1,
        ..Uplink::default()
    };
    if uf_length(u.uf) != nbits {
        return None;
    }
    u.nbits = nbits;
    u.b[..nbits / 8].copy_from_slice(&b[..nbits / 8]);
    let g = |first, count| get_bits(b, first, count) as i32;
    u.ap = get_bits(b, nbits - 23, 24);
    u.addr = (u.ap ^ parity(b, nbits)) & 0xFF_FFFF;
    match u.uf {
        11 => {
            u.pr = g(6, 4);
            u.ic = g(10, 4);
            u.cl = g(14, 3);
            u.all_call_ok = u.addr == 0xFF_FFFF;
            if u.cl == 0 {
                u.ii = u.ic;
            } else if u.cl <= 4 {
                u.si = u.ic + 16 * (u.cl - 1);
            }
        }
        4 | 5 | 20 | 21 => {
            u.pc = g(6, 3);
            u.rr = g(9, 5);
            u.di = g(14, 3);
            u.sd = g(17, 16);
            if u.di == 0 || u.di == 1 || u.di == 7 {
                u.ii = u.sd >> 12;
            }
            if u.di == 7 {
                u.rrs = (u.sd >> 8) & 15;
            }
            if u.di == 3 {
                u.si = (u.sd >> 10) & 63;
                u.lss = (u.sd >> 9) & 1;
                u.rrs = (u.sd >> 5) & 15;
                if u.si == 0 {
                    u.si = -1;
                }
            }
            if u.rr >= 16 {
                u.bds1 = u.rr - 16;
                u.bds2 = u.rrs;
            }
        }
        0 | 16 => {
            u.rl = g(9, 1);
            u.aq = g(14, 1);
            if u.uf == 0 {
                u.ds = g(15, 8);
            } else {
                u.uds = g(33, 8);
                if u.uds == 0x30 {
                    u.ra = true;
                    u.mtb = g(42, 1);
                    u.cvc = g(43, 2);
                    u.vrc = g(45, 2);
                    u.chc = g(47, 3);
                    u.hrc = g(50, 3);
                    u.hsb = g(56, 5);
                    u.vsb = g(61, 4);
                    u.mid = get_bits(b, 65, 24);
                }
            }
        }
        24 => {
            u.rc = g(3, 2);
            u.nc = g(5, 4);
        }
        _ => {}
    }
    Some(u)
}

/// "4,0"
pub fn bds_text(bds1: i32, bds2: i32) -> String {
    format!("{:X},{:X}", bds1 & 15, bds2 & 15)
}

pub fn vrc_text(v: i32) -> &'static str {
    match v {
        1 => "don't pass below",
        2 => "don't pass above",
        3 => "(3)",
        _ => "no restriction",
    }
}

pub fn cvc_text(v: i32) -> &'static str {
    match v {
        1 => "cancel don't pass below",
        2 => "cancel don't pass above",
        3 => "(3)",
        _ => "no cancel",
    }
}

/// "II 3", "SI 17" or "".
pub fn ic_text(u: &Uplink) -> String {
    if u.ii >= 0 {
        format!("II {}", u.ii)
    } else if u.si >= 0 {
        format!("SI {}", u.si)
    } else {
        String::new()
    }
}

/// One line for the log.
pub fn describe(u: &Uplink) -> String {
    const PR: [&str; 5] = [
        "reply 1",
        "reply 1/2",
        "reply 1/4",
        "reply 1/8",
        "reply 1/16",
    ];
    match u.uf {
        11 => format!(
            "all-call {}, {}{}{}",
            ic_text(u),
            PR.get((u.pr & 7) as usize).copied().unwrap_or("PR ?"),
            if u.pr >= 8 { ", lockout override" } else { "" },
            if u.all_call_ok { "" } else { ", bad parity" }
        ),
        4 | 5 | 20 | 21 => {
            let what = match u.uf {
                4 => "altitude",
                5 => "identity",
                20 => "Comm-A, altitude",
                _ => "Comm-A, identity",
            };
            let rr = if u.bds1 == 0 {
                ", air-initiated Comm-B".to_owned()
            } else if u.bds1 > 0 {
                format!(", Comm-B BDS {}", bds_text(u.bds1, u.bds2))
            } else {
                String::new()
            };
            let c = ic_text(u);
            format!(
                "{what} request{rr}{}{c}, DI {} PC {}",
                if c.is_empty() { "" } else { ", " },
                u.di,
                u.pc
            )
        }
        0 => format!(
            "ACAS surveillance{}{}",
            if u.rl != 0 { ", long reply" } else { "" },
            if u.aq != 0 { ", acquisition" } else { "" }
        ),
        16 if u.ra => format!(
            "ACAS coordination from {:06X}: {}, {}",
            u.mid,
            vrc_text(u.vrc),
            cvc_text(u.cvc)
        ),
        16 => format!("ACAS long air-air, UDS {:02X}", u.uds),
        24 => format!("Comm-C (ELM) segment {}, RC {}", u.nc, u.rc),
        _ => format!("UF{}", u.uf),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_formats() {
        let u = decode(&uf11(0, 3, 0).b, 56).unwrap();
        assert_eq!((u.uf, u.ii, u.all_call_ok), (11, 3, true));
        let u = decode(&uf11(1, 1, 2).b, 56).unwrap();
        assert_eq!(u.si, 17);
        let u = decode(&uf45(4, 0x4CA2B1, 0, 16 + 4, 7, sd_iis(3, 0)).b, 56).unwrap();
        assert_eq!((u.uf, u.addr, u.ii, u.bds1, u.bds2), (4, 0x4CA2B1, 3, 4, 0));
        assert!(describe(&u).contains("BDS 4,0"));
        let u = decode(&uf45(5, 0x3C6586, 0, 16 + 6, 3, sd_sis(17, 0, 0)).b, 56).unwrap();
        assert_eq!((u.uf, u.si, u.bds1), (5, 17, 6));
        let ma = [1, 2, 3, 4, 5, 6, 7];
        let f = uf2021(21, 0x471F02, 0, 0, 0, 0, &ma);
        let u = decode(&f.b, 112).unwrap();
        assert_eq!((u.uf, u.addr), (21, 0x471F02));
        let u = decode(&uf0(0x3C6586, 0, 1, 0).b, 56).unwrap();
        assert_eq!((u.uf, u.aq, u.addr), (0, 1, 0x3C6586));
        let mu = ra_mu(0x4CA2B1, 0, 0, 2, 0, 0, 0, 0);
        let u = decode(&uf16(0x3C6586, 0, 0, &mu).b, 112).unwrap();
        assert!(u.ra);
        assert_eq!((u.mid, u.vrc, u.addr), (0x4CA2B1, 2, 0x3C6586));
        let u = decode(&uf24(0x123456, 1, 5, &[9; 10]).b, 112).unwrap();
        assert_eq!((u.uf, u.rc, u.nc, u.addr), (24, 1, 5, 0x123456));
        // a bit error in UF11 spoils the all-call parity
        let mut f = uf11(0, 3, 0);
        f.b[2] ^= 4;
        assert!(!decode(&f.b, 56).unwrap().all_call_ok);
        // wrong length, short buffer
        assert!(decode(&uf11(0, 3, 0).b, 112).is_none());
        assert!(decode(&[], 56).is_none());
        assert!(decode(&[0x58], 56).is_none());
    }
}
