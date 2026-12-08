// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ASN.1 unaligned PER of the LTE broadcast system information (3GPP TS 36.331): the bit reader and writer, and
//! SystemInformationBlockType1 (operator, tracking area, cell identity, band, scheduling). Nothing subscriber-related
//! exists in these messages.

pub struct BitReader<'a> {
    b: &'a [u8],
    p: usize,
    err: bool,
}

pub fn bits_for(n: u64) -> usize {
    let mut b = 0;
    while (1u64 << b) < n {
        b += 1;
    }
    b
}

impl<'a> BitReader<'a> {
    pub fn new(b: &'a [u8]) -> BitReader<'a> {
        BitReader {
            b,
            p: 0,
            err: false,
        }
    }
    /// n <= 32 bits; past the end reads as 0 and sets the error flag.
    pub fn u(&mut self, n: usize) -> u32 {
        let mut v = 0u32;
        for _ in 0..n {
            let bit = match self.b.get(self.p) {
                Some(&x) => x as u32 & 1,
                None => {
                    self.err = true;
                    0
                }
            };
            self.p += 1;
            v = (v << 1) | bit;
        }
        v
    }
    pub fn bit(&mut self) -> bool {
        self.u(1) != 0
    }
    pub fn range(&mut self, lo: i32, hi: i32) -> i32 {
        lo + self.u(bits_for((hi - lo + 1) as u64)) as i32
    }
    pub fn skip(&mut self, n: usize) {
        self.p += n;
        if self.p > self.b.len() {
            self.err = true;
        }
    }
    pub fn fail(&mut self) {
        self.err = true;
    }
    pub fn ok(&self) -> bool {
        !self.err
    }
}

#[derive(Default)]
pub struct BitWriter {
    pub b: Vec<u8>,
}

impl BitWriter {
    pub fn u(&mut self, v: u32, n: usize) {
        for i in (0..n).rev() {
            self.b.push(((v >> i) & 1) as u8);
        }
    }
    pub fn bit(&mut self, v: bool) {
        self.b.push(v as u8);
    }
    pub fn range(&mut self, v: i32, lo: i32, hi: i32) {
        self.u(
            (v.clamp(lo, hi) - lo) as u32,
            bits_for((hi - lo + 1) as u64),
        );
    }
    pub fn pad_octet(&mut self) {
        while !self.b.len().is_multiple_of(8) {
            self.b.push(0);
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Plmn {
    pub mcc: u32,
    pub mnc: u32,
    pub mnc_digits: u32,
    pub reserved: bool,
}

impl Plmn {
    pub fn text(&self) -> String {
        format!(
            "{:03}-{:0w$}",
            self.mcc,
            self.mnc,
            w = self.mnc_digits as usize
        )
    }
}

/// PLMN-Identity (the MCC may be left out: the previous one's).
pub fn plmn_read(r: &mut BitReader, prev: &Plmn) -> Plmn {
    let mut p = *prev;
    if r.bit() {
        p.mcc = 0;
        for _ in 0..3 {
            let d = r.u(4);
            if d > 9 {
                r.fail();
            }
            p.mcc = p.mcc * 10 + d;
        }
    }
    p.mnc_digits = if r.bit() { 3 } else { 2 };
    p.mnc = 0;
    for _ in 0..p.mnc_digits {
        let d = r.u(4);
        if d > 9 {
            r.fail();
        }
        p.mnc = p.mnc * 10 + d;
    }
    p
}

pub fn plmn_write(w: &mut BitWriter, p: &Plmn) {
    w.bit(true);
    for d in [p.mcc / 100 % 10, p.mcc / 10 % 10, p.mcc % 10] {
        w.u(d, 4);
    }
    w.bit(p.mnc_digits == 3);
    if p.mnc_digits == 3 {
        w.u(p.mnc / 100 % 10, 4);
    }
    w.u(p.mnc / 10 % 10, 4);
    w.u(p.mnc % 10, 4);
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Sib1 {
    pub plmns: Vec<Plmn>,
    pub tac: u32,
    /// 28 bits: eNB id (20) and cell (8).
    pub cell_id: u32,
    pub barred: bool,
    pub intra_freq_resel: bool,
    pub csg: bool,
    pub q_rx_lev_min_dbm: i32,
    /// dBm, None absent.
    pub p_max: Option<i32>,
    /// freqBandIndicator 1..64 (64: the band is in an extension, not read).
    pub band: u32,
    /// Per SI message: its period (radio frames) and the SIBs (3 = SIB3 ...; SIB2 is always in the first).
    pub sched: Vec<(u32, Vec<u32>)>,
    pub tdd: Option<(u32, u32)>,
    pub si_window_ms: u32,
    pub value_tag: u32,
}

const SI_PER: [u32; 7] = [8, 16, 32, 64, 128, 256, 512];
const SI_WIN: [u32; 7] = [1, 2, 5, 10, 15, 20, 40];

/// BCCH-DL-SCH-Message with SystemInformationBlockType1; None for anything else (or when it does not parse).
pub fn sib1_parse(b: &[u8]) -> Option<Sib1> {
    let mut r = BitReader::new(b);
    if r.bit() || !r.bit() {
        return None;
    }
    let mut s = Sib1::default();
    let has_pmax = r.bit();
    let has_tdd = r.bit();
    let _has_nce = r.bit();
    let has_csg_id = r.bit();
    let n = r.range(1, 6);
    let mut prev = Plmn::default();
    for _ in 0..n {
        let mut p = plmn_read(&mut r, &prev);
        p.reserved = r.u(1) == 0;
        s.plmns.push(p);
        prev = p;
    }
    s.tac = r.u(16);
    s.cell_id = r.u(28);
    s.barred = r.u(1) == 0;
    s.intra_freq_resel = r.u(1) == 0;
    s.csg = r.bit();
    if has_csg_id {
        r.skip(27);
    }
    let has_off = r.bit();
    s.q_rx_lev_min_dbm = 2 * r.range(-70, -22);
    if has_off {
        r.range(1, 8);
    }
    if has_pmax {
        s.p_max = Some(r.range(-30, 33));
    }
    s.band = r.range(1, 64) as u32;
    let ns = r.range(1, 32);
    for _ in 0..ns {
        let per = SI_PER.get(r.range(0, 6) as usize).copied().unwrap_or(0);
        let m = r.range(0, 31);
        let mut sibs = Vec::new();
        for _ in 0..m {
            if r.bit() {
                if r.bit() {
                    r.fail();
                    return None;
                }
                sibs.push(r.range(0, 63) as u32 + 12);
            } else {
                sibs.push(r.range(0, 15) as u32 + 3);
            }
        }
        s.sched.push((per, sibs));
        if !r.ok() {
            return None;
        }
    }
    if has_tdd {
        s.tdd = Some((r.range(0, 6) as u32, r.range(0, 8) as u32));
    }
    s.si_window_ms = SI_WIN.get(r.range(0, 6) as usize).copied().unwrap_or(0);
    s.value_tag = r.range(0, 31) as u32;
    (r.ok() && !s.plmns.is_empty()).then_some(s)
}

/// The complete BCCH-DL-SCH-Message, padded to whole octets (the test signal).
pub fn sib1_encode(s: &Sib1) -> Vec<u8> {
    let mut w = BitWriter::default();
    w.bit(false);
    w.bit(true);
    w.bit(s.p_max.is_some());
    w.bit(s.tdd.is_some());
    w.bit(false);
    w.bit(false);
    w.range(s.plmns.len() as i32, 1, 6);
    for p in &s.plmns {
        plmn_write(&mut w, p);
        w.u(u32::from(!p.reserved), 1);
    }
    w.u(s.tac & 0xFFFF, 16);
    w.u(s.cell_id & 0xFFF_FFFF, 28);
    w.u(u32::from(!s.barred), 1);
    w.u(u32::from(!s.intra_freq_resel), 1);
    w.bit(s.csg);
    w.bit(false);
    w.range(s.q_rx_lev_min_dbm / 2, -70, -22);
    if let Some(p) = s.p_max {
        w.range(p, -30, 33);
    }
    w.range(s.band.clamp(1, 64) as i32, 1, 64);
    w.range(s.sched.len() as i32, 1, 32);
    for (per, sibs) in &s.sched {
        w.range(
            SI_PER.iter().position(|x| x == per).unwrap_or(0) as i32,
            0,
            6,
        );
        w.range(sibs.len() as i32, 0, 31);
        for &t in sibs {
            if t >= 12 {
                w.bit(true);
                w.bit(false);
                w.range(t as i32 - 12, 0, 63);
            } else {
                w.bit(false);
                w.range(t as i32 - 3, 0, 15);
            }
        }
    }
    if let Some((a, b)) = s.tdd {
        w.range(a as i32, 0, 6);
        w.range(b as i32, 0, 8);
    }
    w.range(
        SI_WIN
            .iter()
            .position(|&x| x == s.si_window_ms)
            .unwrap_or(0) as i32,
        0,
        6,
    );
    w.range(s.value_tag as i32, 0, 31);
    w.pad_octet();
    w.b
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sib1_round_trip() {
        let s = Sib1 {
            plmns: vec![
                Plmn {
                    mcc: 1,
                    mnc: 1,
                    mnc_digits: 2,
                    reserved: false,
                },
                Plmn {
                    mcc: 310,
                    mnc: 410,
                    mnc_digits: 3,
                    reserved: true,
                },
            ],
            tac: 0x1234,
            cell_id: 0x1A2B3C4,
            barred: false,
            intra_freq_resel: true,
            csg: false,
            q_rx_lev_min_dbm: -124,
            p_max: Some(23),
            band: 3,
            sched: vec![(16, vec![3]), (32, vec![4, 5, 13])],
            tdd: None,
            si_window_ms: 20,
            value_tag: 5,
        };
        assert_eq!(sib1_parse(&sib1_encode(&s)), Some(s));
    }
}
