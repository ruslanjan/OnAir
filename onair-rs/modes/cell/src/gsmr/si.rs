// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GSM-R: the System Information messages of the broadcast control channel (3GPP TS 44.018 9.1.31 - 9.1.36), parsed and,
//! for the test signal, encoded. Each is one 23-octet layer 2 frame: L2 pseudo length, protocol discriminator (RR,
//! 0x06), message type, the fields. Only the cell's public broadcast is read. The common control channel is only counted
//! by message kind; its contents are never parsed.

pub type Frame23 = [u8; 23];

pub const SI1: u8 = 0x19;
pub const SI2: u8 = 0x1A;
pub const SI2BIS: u8 = 0x02;
pub const SI2TER: u8 = 0x03;
pub const SI2QUATER: u8 = 0x07;
pub const SI3: u8 = 0x1B;
pub const SI4: u8 = 0x1C;
pub const SI13: u8 = 0x00;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lai {
    pub mcc: u32,
    pub mnc: u32,
    pub mnc_digits: u32,
    pub lac: u32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Si3 {
    pub cell_id: u32,
    pub lai: Lai,
    pub attach: bool,
    pub ag_blks: u32,
    pub ccch_conf: u32,
    pub pag_mfrms: u32,
    pub t3212: u32,
    pub rl_timeout: u32,
    pub dtx: u32,
    pub pwrc: u32,
    pub resel_hyst_db: u32,
    pub ms_tx_pwr_max: u32,
    pub rx_lev_access_min: u32,
    pub neci: bool,
    pub acs: bool,
    pub max_retrans: u32,
    pub tx_integer: u32,
    pub cell_bar: bool,
    pub ac_barred: u16,
}

impl Default for Si3 {
    fn default() -> Self {
        Si3 {
            cell_id: 0,
            lai: Lai {
                mnc_digits: 2,
                ..Lai::default()
            },
            attach: true,
            ag_blks: 1,
            ccch_conf: 0,
            pag_mfrms: 3,
            t3212: 10,
            rl_timeout: 11,
            dtx: 2,
            pwrc: 0,
            resel_hyst_db: 4,
            ms_tx_pwr_max: 5,
            rx_lev_access_min: 12,
            neci: true,
            acs: false,
            max_retrans: 3,
            tx_integer: 9,
            cell_bar: false,
            ac_barred: 0,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Bcch {
    pub typ: u8,
    pub has_lai: bool,
    pub has_si3: bool,
    pub has_list: bool,
    pub list_unparsed: bool,
    pub si3: Si3,
    pub arfcns: Vec<u32>,
    pub has_ext_list: bool,
    pub ext_unparsed: bool,
    pub ext_arfcns: Vec<u32>,
    pub ncc_permitted: u8,
    pub raw: Frame23,
}

fn put_lai(f: &mut Frame23, at: usize, l: &Lai) {
    let (m1, m2, m3) = ((l.mcc / 100) % 10, (l.mcc / 10) % 10, l.mcc % 10);
    let (n1, n2, n3) = if l.mnc_digits == 3 {
        ((l.mnc / 100) % 10, (l.mnc / 10) % 10, l.mnc % 10)
    } else {
        ((l.mnc / 10) % 10, l.mnc % 10, 0xF)
    };
    f[at] = ((m2 << 4) | m1) as u8;
    f[at + 1] = ((n3 << 4) | m3) as u8;
    f[at + 2] = ((n2 << 4) | n1) as u8;
    f[at + 3] = (l.lac >> 8) as u8;
    f[at + 4] = l.lac as u8;
}

fn get_lai(m: &[u8]) -> Option<Lai> {
    let (m1, m2, m3) = ((m[0] & 15) as u32, (m[0] >> 4) as u32, (m[1] & 15) as u32);
    let (n3, n1, n2) = ((m[1] >> 4) as u32, (m[2] & 15) as u32, (m[2] >> 4) as u32);
    if m1 > 9 || m2 > 9 || m3 > 9 || n1 > 9 || n2 > 9 || (n3 > 9 && n3 != 15) {
        return None;
    }
    let (mnc, d) = if n3 == 15 {
        (n1 * 10 + n2, 2)
    } else {
        (n1 * 100 + n2 * 10 + n3, 3)
    };
    Some(Lai {
        mcc: m1 * 100 + m2 * 10 + m3,
        mnc,
        mnc_digits: d,
        lac: ((m[3] as u32) << 8) | m[4] as u32,
    })
}

fn put_selection(f: &mut Frame23, at: usize, s: &Si3) {
    f[at] = ((((s.resel_hyst_db / 2) & 7) << 5) | (s.ms_tx_pwr_max & 31)) as u8;
    f[at + 1] = (if s.acs { 0x80 } else { 0 }
        | if s.neci { 0x40 } else { 0 }
        | (s.rx_lev_access_min & 63)) as u8;
}

fn put_rach(f: &mut Frame23, at: usize, s: &Si3) {
    f[at] = (((s.max_retrans & 3) << 6)
        | ((s.tx_integer & 15) << 2)
        | if s.cell_bar { 2 } else { 0 }) as u8;
    f[at + 1] = (s.ac_barred >> 8) as u8;
    f[at + 2] = s.ac_barred as u8;
}

fn base(pseudo_len: u8, typ: u8) -> Frame23 {
    let mut f = [0x2B; 23];
    f[0] = (pseudo_len << 2) | 1;
    f[1] = 0x06;
    f[2] = typ;
    f
}

pub fn idle_frame() -> Frame23 {
    [0x2B; 23]
}

fn put_list(f: &mut Frame23, at: usize, a: &[u32]) {
    let mut cd = [0u8; 16];
    encode_freq_list(a, &mut cd);
    f[at..at + 16].copy_from_slice(&cd);
}

pub fn encode_si1(alloc: &[u32], s: &Si3) -> Frame23 {
    let mut f = base(21, SI1);
    put_list(&mut f, 3, alloc);
    put_rach(&mut f, 19, s);
    f
}

pub fn encode_si2(neigh: &[u32], ncc: u8, s: &Si3) -> Frame23 {
    let mut f = base(22, SI2);
    put_list(&mut f, 3, neigh);
    f[19] = ncc;
    put_rach(&mut f, 20, s);
    f
}

pub fn encode_si3(s: &Si3) -> Frame23 {
    let mut f = base(18, SI3);
    f[3] = (s.cell_id >> 8) as u8;
    f[4] = s.cell_id as u8;
    put_lai(&mut f, 5, &s.lai);
    f[10] = (if s.attach { 0x40 } else { 0 } | ((s.ag_blks & 7) << 3) | (s.ccch_conf & 7)) as u8;
    f[11] = (s.pag_mfrms.wrapping_sub(2) & 7) as u8;
    f[12] = s.t3212 as u8;
    f[13] = (((s.pwrc & 1) << 6) | ((s.dtx & 3) << 4) | (s.rl_timeout & 15)) as u8;
    put_selection(&mut f, 14, s);
    put_rach(&mut f, 16, s);
    f
}

pub fn encode_si4(s: &Si3) -> Frame23 {
    let mut f = base(12, SI4);
    put_lai(&mut f, 3, &s.lai);
    put_selection(&mut f, 8, s);
    put_rach(&mut f, 10, s);
    f
}

/// SI2ter with an empty extended neighbour list (the C++ sent fill octets there, which read as a list of channels).
pub fn encode_si2ter() -> Frame23 {
    let mut f = base(18, SI2TER);
    f[3..19].iter_mut().for_each(|v| *v = 0);
    f
}

/// The test signal: a frame of that RR message type with an all-zero (no identity) body.
pub fn encode_paging_kind(typ: u8) -> Frame23 {
    let mut f = [0x2B; 23];
    f[0] = (2 << 2) | 1;
    f[1] = 0x06;
    f[2] = typ;
    f[3..8].iter_mut().for_each(|v| *v = 0);
    f
}

/// Common control channel blocks by message kind (the cell's paging and access load). No contents are read.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CcchCount {
    pub paging: u64,
    pub assign: u64,
    pub reject: u64,
    pub idle: u64,
    pub other: u64,
    pub bad: u64,
}

impl CcchCount {
    pub fn add_frame(&mut self, m: &Frame23) {
        if m.iter().all(|&b| b == 0x2B) {
            self.idle += 1;
            return;
        }
        if (m[0] & 3) != 1 || (m[1] & 0x0F) != 0x06 {
            self.other += 1;
            return;
        }
        match m[2] {
            0x21 | 0x22 | 0x24 => self.paging += 1,
            0x3F | 0x39 => self.assign += 1,
            0x3A => self.reject += 1,
            _ => self.other += 1,
        }
    }
    pub fn merge(&mut self, o: &CcchCount) {
        self.paging += o.paging;
        self.assign += o.assign;
        self.reject += o.reject;
        self.idle += o.idle;
        self.other += o.other;
        self.bad += o.bad;
    }
    pub fn blocks(&self) -> u64 {
        self.paging + self.assign + self.reject + self.idle + self.other
    }
}

fn smod(n: i32, m: i32) -> i32 {
    ((n - 1) % m + m) % m + 1
}

fn level(k: usize) -> u32 {
    usize::BITS - 1 - k.leading_zeros()
}

/// The tree of Annex J: the value of node k from W(1) .. W(k).
fn range_value(w: &[i32], k: usize, root_bits: u32) -> i32 {
    let mut res = w[k];
    let mut child = k;
    while child != 1 {
        let lvl = level(child);
        let j = child - (1 << lvl);
        let up = 1 << (lvl - 1);
        let parent = up + (j % up);
        let left = j / up == 0;
        let plvl = level(parent);
        let m = (1i32 << (root_bits - plvl)) - 1;
        let half = (m + 1) / 2;
        res = smod(w[parent] + if left { -half } else { 0 } + res, m);
        child = parent;
    }
    res
}

struct BitReader<'a> {
    d: &'a [u8],
    pos: usize,
}
impl BitReader<'_> {
    fn get(&mut self, n: u32) -> i32 {
        let mut v = 0;
        for _ in 0..n {
            let b = self
                .d
                .get(self.pos >> 3)
                .map_or(0, |x| (x >> (7 - (self.pos & 7))) & 1);
            v = (v << 1) | b as i32;
            self.pos += 1;
        }
        v
    }
}

/// The 16-octet frequency list of SI1 / SI2 (44.018 10.5.2.13 and Annex J): bit map 0, the 1024 / 512 / 256 / 128 range
/// formats and the variable bit map. None for another format.
pub fn decode_freq_list(cd: &[u8]) -> Option<Vec<u32>> {
    if cd.len() < 16 {
        return None;
    }
    let mut inn = [false; 1024];
    if cd[0] & 0xC0 == 0 {
        for n in 1..=124 {
            if cd[15 - ((n - 1) >> 3)] & (1 << ((n - 1) & 7)) != 0 {
                inn[n] = true;
            }
        }
    } else {
        let (root_bits, nw, start_bit, r1024, var_map) = match cd[0] {
            c if c & 0xC8 == 0x80 => (10, 16, 6, true, false),
            c if c & 0xCE == 0x88 => (9, 17, 7, false, false),
            c if c & 0xCE == 0x8A => (8, 21, 7, false, false),
            c if c & 0xCE == 0x8C => (7, 28, 7, false, false),
            c if c & 0xCE == 0x8E => (0, 0, 7, false, true),
            _ => return None,
        };
        let mut br = BitReader {
            d: &cd[..16],
            pos: start_bit,
        };
        let read_w = |br: &mut BitReader| {
            let mut w = vec![0i32; nw + 1];
            for (k, v) in w.iter_mut().enumerate().skip(1) {
                *v = br.get(root_bits - level(k));
            }
            w
        };
        if r1024 {
            if cd[0] & 0x04 != 0 {
                inn[0] = true;
            }
            let w = read_w(&mut br);
            for k in 1..=nw {
                if w[k] != 0 {
                    let v = if k == 1 {
                        w[1]
                    } else {
                        range_value(&w, k, root_bits)
                    };
                    inn[(v.rem_euclid(1024)) as usize] = true;
                }
            }
        } else if var_map {
            let orig = br.get(10) as usize;
            inn[orig] = true;
            let mut i = 1;
            while br.pos < 128 {
                if br.get(1) != 0 {
                    inn[(orig + i) % 1024] = true;
                }
                i += 1;
            }
        } else {
            let orig = br.get(10);
            inn[orig as usize] = true;
            let w = read_w(&mut br);
            for k in 1..=nw {
                if w[k] != 0 {
                    let v = if k == 1 {
                        w[1]
                    } else {
                        range_value(&w, k, root_bits)
                    };
                    inn[((orig + v).rem_euclid(1024)) as usize] = true;
                }
            }
        }
    }
    Some((0..1024u32).filter(|&n| inn[n as usize]).collect())
}

/// The extended neighbour list of SI2ter (10.5.2.22a), octets 3 - 18.
pub fn decode_si2ter_list(m: &[u8; 23]) -> Option<Vec<u32>> {
    let mut cd = [0u8; 16];
    cd.copy_from_slice(&m[3..19]);
    cd[0] &= !0x70;
    decode_freq_list(&cd)
}

/// The encoder of the test signal: the bit map when every ARFCN is 1 - 124, else the 1024 range format (up to 17
/// channels); false when the list does not fit.
pub fn encode_freq_list(list: &[u32], cd: &mut [u8; 16]) -> bool {
    *cd = [0; 16];
    let mut t: Vec<i32> = list.iter().map(|&v| v as i32).collect();
    t.sort_unstable();
    t.dedup();
    if t.iter().all(|&n| (1..=124).contains(&n)) {
        for &n in &t {
            let n = n as usize;
            cd[15 - ((n - 1) >> 3)] |= 1 << ((n - 1) & 7);
        }
        return true;
    }
    cd[0] = 0x80;
    if t.first() == Some(&0) {
        cd[0] |= 0x04;
        t.remove(0);
    }
    if t.is_empty() {
        return true;
    }
    if t.iter().any(|&n| n > 1023) || t.len() > 16 {
        return false;
    }
    fn go(t: &[i32], w: &mut [i32; 17], done: &mut [bool], k: usize, left: usize) -> bool {
        if left == 0 {
            return true;
        }
        if k > 16 || 17 - k < left {
            return false;
        }
        let max_w = (1 << (10 - level(k))) - 1;
        for i in 0..t.len() {
            if done[i] {
                continue;
            }
            for x in 1..=max_w {
                w[k] = x;
                if range_value(&w[..], k, 10).rem_euclid(1024) != t[i] {
                    continue;
                }
                done[i] = true;
                if go(t, w, done, k + 1, left - 1) {
                    return true;
                }
                done[i] = false;
                break;
            }
            w[k] = 0;
        }
        w[k] = 0;
        go(t, w, done, k + 1, left)
    }
    let mut w = [0i32; 17];
    let mut ok = false;
    for r in 0..t.len() {
        w = [0; 17];
        let mut done = vec![false; t.len()];
        w[1] = t[r];
        done[r] = true;
        if go(&t, &mut w, &mut done, 2, t.len() - 1) {
            ok = true;
            break;
        }
    }
    if !ok {
        return false;
    }
    let mut pos = 6;
    for k in 1..=16 {
        for b in (0..(10 - level(k))).rev() {
            if (w[k] >> b) & 1 != 0 {
                cd[pos >> 3] |= 0x80 >> (pos & 7);
            }
            pos += 1;
        }
    }
    true
}

pub fn parse_bcch(m: &Frame23) -> Option<Bcch> {
    if (m[0] & 3) != 1 || m[1] != 0x06 {
        return None;
    }
    let mut o = Bcch {
        typ: m[2],
        raw: *m,
        ..Bcch::default()
    };
    let list = |o: &mut Bcch, at: usize| {
        o.has_list = true;
        match decode_freq_list(&m[at..at + 16]) {
            Some(v) => o.arfcns = v,
            None => o.list_unparsed = true,
        }
    };
    let rach = |o: &mut Bcch, at: usize| {
        o.si3.max_retrans = (m[at] >> 6) as u32;
        o.si3.tx_integer = ((m[at] >> 2) & 15) as u32;
        o.si3.cell_bar = m[at] & 2 != 0;
        o.si3.ac_barred = ((m[at + 1] as u16) << 8) | m[at + 2] as u16;
    };
    let selection = |o: &mut Bcch, at: usize| {
        o.si3.resel_hyst_db = ((m[at] >> 5) & 7) as u32 * 2;
        o.si3.ms_tx_pwr_max = (m[at] & 31) as u32;
        o.si3.acs = m[at + 1] & 0x80 != 0;
        o.si3.neci = m[at + 1] & 0x40 != 0;
        o.si3.rx_lev_access_min = (m[at + 1] & 63) as u32;
    };
    match o.typ {
        SI1 | SI2BIS => {
            list(&mut o, 3);
            rach(&mut o, 19);
        }
        SI2 => {
            list(&mut o, 3);
            o.ncc_permitted = m[19];
            rach(&mut o, 20);
        }
        SI2TER => {
            o.has_ext_list = true;
            match decode_si2ter_list(m) {
                Some(v) => o.ext_arfcns = v,
                None => o.ext_unparsed = true,
            }
        }
        SI2QUATER | SI13 => {}
        SI3 => {
            o.si3.lai = get_lai(&m[5..10])?;
            o.has_lai = true;
            o.has_si3 = true;
            o.si3.cell_id = ((m[3] as u32) << 8) | m[4] as u32;
            o.si3.attach = m[10] & 0x40 != 0;
            o.si3.ag_blks = ((m[10] >> 3) & 7) as u32;
            o.si3.ccch_conf = (m[10] & 7) as u32;
            o.si3.pag_mfrms = (m[11] & 7) as u32 + 2;
            o.si3.t3212 = m[12] as u32;
            o.si3.pwrc = ((m[13] >> 6) & 1) as u32;
            o.si3.dtx = ((m[13] >> 4) & 3) as u32;
            o.si3.rl_timeout = (m[13] & 15) as u32;
            selection(&mut o, 14);
            rach(&mut o, 16);
        }
        SI4 => {
            o.si3.lai = get_lai(&m[3..8])?;
            o.has_lai = true;
            selection(&mut o, 8);
            rach(&mut o, 10);
        }
        _ => return None,
    }
    Some(o)
}

pub fn si_name(t: u8) -> &'static str {
    match t {
        SI1 => "SI1",
        SI2 => "SI2",
        SI2BIS => "SI2bis",
        SI2TER => "SI2ter",
        SI2QUATER => "SI2quater",
        SI3 => "SI3",
        SI4 => "SI4",
        SI13 => "SI13",
        _ => "?",
    }
}

/// SI3 (octet 19) / SI4 (octet 13) rest octets: CBQ, cell reselection offset, temporary offset, penalty time.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CellRest {
    pub present: bool,
    pub cbq: bool,
    pub resel_offset: u8,
    pub temp_offset: u8,
    pub penalty_time: u8,
}

pub fn parse_cell_rest(m: &Frame23, at: usize) -> CellRest {
    if at + 1 >= m.len() || m[at] & 0x80 == 0 {
        return CellRest::default();
    }
    CellRest {
        present: true,
        cbq: m[at] & 0x40 != 0,
        resel_offset: m[at] & 0x3F,
        temp_offset: (m[at + 1] >> 5) & 7,
        penalty_time: m[at + 1] & 0x1F,
    }
}

/// SI13 rest octets (10.5.2.37b); `decoded` false when the GPRS mobile allocation or the PBCCH is present.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Si13Rest {
    pub decoded: bool,
    pub bcch_change_mark: u8,
    pub si_change_field: u8,
    pub rac: u8,
    pub spgc_ccch_sup: bool,
    pub priority_access_thr: u8,
    pub network_control_order: u8,
}

pub fn parse_si13_rest(m: &Frame23) -> Si13Rest {
    let mut r = Si13Rest {
        bcch_change_mark: (m[3] >> 4) & 7,
        si_change_field: m[3] & 0x0F,
        ..Si13Rest::default()
    };
    if m[4] & 0xC0 != 0 {
        return r;
    }
    r.decoded = true;
    r.rac = ((m[4] & 0x3F) << 2) | (m[5] >> 6);
    r.spgc_ccch_sup = (m[5] >> 5) & 1 != 0;
    r.priority_access_thr = (m[5] >> 2) & 7;
    r.network_control_order = m[5] & 3;
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn freq_lists_round_trip() {
        for l in [
            vec![1u32, 5, 124],
            vec![955, 958, 961, 967, 970, 973],
            vec![0, 20, 975, 1000],
        ] {
            let mut cd = [0u8; 16];
            assert!(encode_freq_list(&l, &mut cd), "{l:?}");
            let mut want = l.clone();
            want.sort_unstable();
            assert_eq!(decode_freq_list(&cd).unwrap(), want);
        }
        let s = Si3 {
            cell_id: 12001,
            lai: Lai {
                mcc: 1,
                mnc: 1,
                mnc_digits: 2,
                lac: 4711,
            },
            ..Si3::default()
        };
        let b = parse_bcch(&encode_si3(&s)).unwrap();
        assert_eq!(b.si3, s);
    }
}
