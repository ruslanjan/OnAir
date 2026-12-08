// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ISDB-T (ARIB STD-B31): parameters, carrier layout, pilots, TMCC and the constellations. Port of
//! `core/src/isdbt/isdbt.cpp`. The generator and the receiver share everything here.

use super::tables as t;
use onair_core::Complex32;
use std::sync::OnceLock;

pub const DQPSK: u8 = 0;
pub const QPSK: u8 = 1;
pub const QAM16: u8 = 2;
pub const QAM64: u8 = 3;

pub const GI32: u8 = 0;
pub const GI16: u8 = 1;
pub const GI8: u8 = 2;
pub const GI4: u8 = 3;

pub const R12: u8 = 0;
pub const R23: u8 = 1;
pub const R34: u8 = 2;
pub const R56: u8 = 3;
pub const R78: u8 = 4;

pub const SEGMENTS: usize = 13;
pub const SYMBOLS_PER_FRAME: usize = 204;
/// IFFT sampling frequency of a 6 MHz channel (512/63 MHz).
pub const SAMPLE_RATE: f64 = 512e6 / 63.0;
pub const PILOT_AMP: f32 = 4.0 / 3.0;

/// The IFFT rate of a 6, 7 or 8 MHz channel (every time quantity scales with the width).
pub fn sample_rate_for(bw_mhz: u32) -> f64 {
    let w = if bw_mhz == 7 || bw_mhz == 8 {
        bw_mhz
    } else {
        6
    };
    SAMPLE_RATE * w as f64 / 6.0
}

/// One hierarchical layer. `segments == 0`: not used.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Layer {
    pub segments: u8,
    pub modulation: u8,
    pub rate: u8,
    /// Time interleaving code 0..3 (I = 0, 4, 8, 16 in mode 1; 0, 2, 4, 8 in mode 2; 0, 1, 2, 4 in mode 3).
    pub ti: u8,
}

impl Layer {
    pub const fn new(segments: u8, modulation: u8, rate: u8, ti: u8) -> Layer {
        Layer {
            segments,
            modulation,
            rate,
            ti,
        }
    }
    pub fn used(&self) -> bool {
        self.segments > 0
    }
    fn same(&self, o: &Layer) -> bool {
        self.segments == o.segments
            && (self.segments == 0
                || (self.modulation == o.modulation && self.rate == o.rate && self.ti == o.ti))
    }
}

/// The parameters of a signal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Params {
    /// 1, 2, 3.
    pub mode: u8,
    pub guard: u8,
    /// Segment 0 is a partial-reception (one-seg) layer A of one segment.
    pub partial: bool,
    pub layer: [Layer; 3],
    /// Transmitter model only: the bit interleaving delay adjustment makes two symbols (default a frame).
    pub bit_delay_two_symbols: bool,
    /// Channel width 6, 7 or 8 MHz (rates only).
    pub bw_mhz: u32,
    /// ISDB-TSB: 1 or 3 segments in a narrow band; 0 for 13-segment ISDB-T.
    pub tsb: u8,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            mode: 3,
            guard: GI8,
            partial: false,
            layer: [Layer::default(); 3],
            bit_delay_two_symbols: false,
            bw_mhz: 6,
            tsb: 0,
        }
    }
}

impl Params {
    pub fn total_segments(&self) -> usize {
        self.layer.iter().map(|l| l.segments as usize).sum()
    }

    /// Same signal layout (mode, guard, partial, layers).
    pub fn same(&self, o: &Params) -> bool {
        self.mode == o.mode
            && self.guard == o.guard
            && self.partial == o.partial
            && (0..3).all(|i| self.layer[i].same(&o.layer[i]))
    }

    pub fn check(&self) -> Result<(), &'static str> {
        if !(1..=3).contains(&self.mode) {
            return Err("mode must be 1, 2 or 3");
        }
        if self.guard > 3 {
            return Err("guard interval");
        }
        let mut n = 0;
        for l in &self.layer {
            if l.segments as usize > SEGMENTS {
                return Err("segments per layer");
            }
            if !l.used() {
                continue;
            }
            if l.modulation > 3 || l.rate > 4 || l.ti > 3 {
                return Err("layer parameters");
            }
            n += l.segments as usize;
        }
        if !(1..=SEGMENTS).contains(&n) {
            return Err("the layers must use between 1 and 13 segments");
        }
        if !matches!(self.tsb, 0 | 1 | 3) {
            return Err("ISDB-TSB has one or three segments");
        }
        if self.tsb != 0 && n != self.tsb as usize {
            return Err("the layers must fill the ISDB-TSB band");
        }
        let u = |i: usize| self.layer[i].used();
        if (!u(0) && (u(1) || u(2))) || (!u(1) && u(2)) {
            return Err("unused layer before a used one");
        }
        if self.partial && self.layer[0].segments != 1 {
            return Err("partial reception needs layer A with one segment");
        }
        if segment_layout(self).is_none() {
            return Err("differential segments must come before the synchronous ones");
        }
        Ok(())
    }

    pub fn valid(&self) -> bool {
        self.check().is_ok()
    }
}

// ---- geometry

pub fn fft_n(mode: u8) -> usize {
    2048 << (mode.clamp(1, 3) - 1)
}
/// ISDB-TSB: the FFT is smaller by this factor (one segment 1/8, three segments 1/4).
pub fn tsb_decimation(tsb: u8) -> usize {
    match tsb {
        1 => 8,
        3 => 4,
        _ => 1,
    }
}
/// Frequency positions (0..12) used by the band.
pub fn first_position(tsb: u8) -> usize {
    match tsb {
        1 => 6,
        3 => 5,
        _ => 0,
    }
}
pub fn last_position(tsb: u8) -> usize {
    match tsb {
        1 => 6,
        3 => 7,
        _ => 12,
    }
}
/// Hz occupied by the carriers of `tsb` segments (0: 13).
pub fn occupied_hz(tsb: u8, bw_mhz: u32) -> f64 {
    let w = if bw_mhz == 7 || bw_mhz == 8 {
        bw_mhz
    } else {
        6
    };
    let seg = w as f64 * 1e6 / 14.0;
    seg * (if tsb != 0 { tsb as f64 } else { 13.0 }) + seg / 108.0
}
pub fn carriers_per_segment(mode: u8) -> usize {
    108 << (mode.clamp(1, 3) - 1)
}
pub fn data_per_segment(mode: u8) -> usize {
    96 << (mode.clamp(1, 3) - 1)
}
pub fn total_carriers(mode: u8) -> usize {
    SEGMENTS * carriers_per_segment(mode) + 1
}
pub fn center_carrier(mode: u8) -> usize {
    (total_carriers(mode) - 1) / 2
}
pub fn guard_samples(mode: u8, guard: u8) -> usize {
    fft_n(mode) >> (5 - guard.min(3))
}
pub fn frame_seconds(mode: u8, guard: u8, bw_mhz: u32) -> f64 {
    ((fft_n(mode) + guard_samples(mode, guard)) * SYMBOLS_PER_FRAME) as f64
        / sample_rate_for(bw_mhz)
}
/// The carrier above the band (always a pilot).
pub fn edge_carrier(mode: u8, tsb: u8) -> usize {
    if tsb != 0 {
        (last_position(tsb) + 1) * carriers_per_segment(mode)
    } else {
        total_carriers(mode) - 1
    }
}
pub fn bits_per_cell(m: u8) -> usize {
    match m {
        QAM64 => 6,
        QAM16 => 4,
        _ => 2,
    }
}
pub fn interleaving_length(mode: u8, ti: u8) -> usize {
    const L: [[usize; 4]; 3] = [[0, 4, 8, 16], [0, 2, 4, 8], [0, 1, 2, 4]];
    if !(1..=3).contains(&mode) || ti > 3 {
        return 0;
    }
    L[mode as usize - 1][ti as usize]
}
/// Delay adjustment before the time interleaver (Table 3-12), in symbols.
pub fn time_interleave_adjust(mode: u8, ti: u8) -> usize {
    let total = 95 * interleaving_length(mode, ti);
    if total == 0 {
        0
    } else {
        (SYMBOLS_PER_FRAME - total % SYMBOLS_PER_FRAME) % SYMBOLS_PER_FRAME
    }
}
pub fn guard_name(g: u8) -> &'static str {
    ["1/32", "1/16", "1/8", "1/4"][(g & 3) as usize]
}
pub fn mod_name(m: u8) -> &'static str {
    ["DQPSK", "QPSK", "16QAM", "64QAM"][(m & 3) as usize]
}
pub fn rate_name(r: u8) -> &'static str {
    ["1/2", "2/3", "3/4", "5/6", "7/8"][r.min(4) as usize]
}
const RATE_NUM: [usize; 5] = [1, 2, 3, 5, 7];
const RATE_DEN: [usize; 5] = [2, 3, 4, 6, 8];

/// Transport packets per frame of a layer.
pub fn packets_per_frame(mode: u8, l: &Layer) -> usize {
    if !l.used() {
        return 0;
    }
    let cells = SYMBOLS_PER_FRAME * data_per_segment(mode) * l.segments as usize;
    let r = l.rate.min(4) as usize;
    cells * bits_per_cell(l.modulation) * RATE_NUM[r] / RATE_DEN[r] / (204 * 8)
}
/// Net bit rate of one layer.
pub fn layer_bitrate(p: &Params, i: usize) -> f64 {
    (packets_per_frame(p.mode, &p.layer[i]) * 188 * 8) as f64
        / frame_seconds(p.mode, p.guard, p.bw_mhz)
}

// ---- segments

/// Segment numbers at the frequency positions, low to high.
pub const SEGMENT_AT_POSITION: [usize; SEGMENTS] = [11, 9, 7, 5, 3, 1, 0, 2, 4, 6, 8, 10, 12];

pub fn position_of_segment(seg: usize) -> usize {
    SEGMENT_AT_POSITION
        .iter()
        .position(|&s| s == seg)
        .unwrap_or(0)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SegmentInfo {
    /// 0..2, None for an unused segment.
    pub layer: Option<usize>,
    pub diff: bool,
    pub partial: bool,
    /// Frequency-interleaving group: 0 partial reception, 1 differential, 2 synchronous.
    pub group: usize,
    pub index: usize,
    pub group_size: usize,
}

/// The segments' layers and groups; None for an impossible configuration.
pub fn segment_layout(p: &Params) -> Option<[SegmentInfo; SEGMENTS]> {
    let mut info = [SegmentInfo::default(); SEGMENTS];
    let mut s = 0;
    let mut saw_sync = false;
    for li in 0..3 {
        for _ in 0..p.layer[li].segments {
            if s >= SEGMENTS {
                return None;
            }
            info[s].layer = Some(li);
            info[s].diff = p.layer[li].modulation == DQPSK;
            if s == 0 && p.partial {
                info[s].partial = true;
                info[s].group = 0;
                s += 1;
                continue;
            }
            if info[s].diff && saw_sync {
                return None;
            }
            if !info[s].diff {
                saw_sync = true;
            }
            info[s].group = if info[s].diff { 1 } else { 2 };
            s += 1;
        }
    }
    let mut cnt = [0; 3];
    let mut idx = [0; 3];
    for i in info.iter() {
        if i.layer.is_some() {
            cnt[i.group] += 1;
        }
    }
    for i in info.iter_mut() {
        if i.layer.is_some() {
            i.index = idx[i.group];
            idx[i.group] += 1;
            i.group_size = cnt[i.group];
        }
    }
    Some(info)
}

// ---- carrier roles

pub const ROLE_DATA: u8 = 0;
pub const ROLE_SP: u8 = 1;
pub const ROLE_CP: u8 = 2;
pub const ROLE_TMCC: u8 = 3;
pub const ROLE_AC1: u8 = 4;
pub const ROLE_AC2: u8 = 5;

fn mark<const N: usize>(roles: &mut [u8], tab: &[[u16; 13]; N], col: usize, role: u8) {
    for row in tab.iter() {
        let c = row[col] as usize;
        if c < roles.len() {
            roles[c] = role;
        }
    }
}

/// Roles of the carriers of segment `seg` in symbol `sym` (carriers_per_segment entries).
pub fn segment_roles(mode: u8, seg: usize, diff: bool, sym: usize, roles: &mut [u8]) {
    let col = position_of_segment(seg);
    roles.fill(ROLE_DATA);
    if roles.is_empty() {
        return;
    }
    if diff {
        roles[0] = ROLE_CP;
        match mode {
            1 => {
                mark(roles, &t::DIFF_AC11, col, ROLE_AC1);
                mark(roles, &t::DIFF_AC21, col, ROLE_AC2);
                mark(roles, &t::DIFF_TMCC1, col, ROLE_TMCC);
            }
            2 => {
                mark(roles, &t::DIFF_AC12, col, ROLE_AC1);
                mark(roles, &t::DIFF_AC22, col, ROLE_AC2);
                mark(roles, &t::DIFF_TMCC2, col, ROLE_TMCC);
            }
            _ => {
                mark(roles, &t::DIFF_AC13, col, ROLE_AC1);
                mark(roles, &t::DIFF_AC23, col, ROLE_AC2);
                mark(roles, &t::DIFF_TMCC3, col, ROLE_TMCC);
            }
        }
    } else {
        let ph = 3 * (sym % 4);
        let n = roles.len();
        let mut i = ph;
        while i < n {
            roles[i] = ROLE_SP;
            i += 12;
        }
        match mode {
            1 => {
                mark(roles, &t::SYNC_AC11, col, ROLE_AC1);
                mark(roles, &t::SYNC_TMCC1, col, ROLE_TMCC);
            }
            2 => {
                mark(roles, &t::SYNC_AC12, col, ROLE_AC1);
                mark(roles, &t::SYNC_TMCC2, col, ROLE_TMCC);
            }
            _ => {
                mark(roles, &t::SYNC_AC13, col, ROLE_AC1);
                mark(roles, &t::SYNC_TMCC3, col, ROLE_TMCC);
            }
        }
    }
}

/// The pilot sequence W_i of segment `seg` (one bit per carrier of the segment).
pub fn prbs_w(mode: u8, seg: usize) -> &'static [u8] {
    static CACHE: OnceLock<Vec<Vec<Vec<u8>>>> = OnceLock::new();
    let c = CACHE.get_or_init(|| {
        (1..=3u8)
            .map(|m| {
                let init = match m {
                    1 => &t::PRBS_INIT1,
                    2 => &t::PRBS_INIT2,
                    _ => &t::PRBS_INIT3,
                };
                (0..SEGMENTS)
                    .map(|s| {
                        let s0 = &init[position_of_segment(s)];
                        let mut r = [0u8; 11];
                        r.copy_from_slice(s0);
                        let cps = carriers_per_segment(m);
                        let mut v = vec![0u8; cps];
                        for x in v.iter_mut() {
                            *x = r[10];
                            let fb = r[8] ^ r[10];
                            for k in (1..11).rev() {
                                r[k] = r[k - 1];
                            }
                            r[0] = fb;
                        }
                        v
                    })
                    .collect()
            })
            .collect()
    });
    &c[mode.clamp(1, 3) as usize - 1][seg.min(SEGMENTS - 1)]
}

pub fn pilot_value(w: u8) -> f32 {
    if w != 0 { -PILOT_AMP } else { PILOT_AMP }
}

/// The pilot above the band.
pub fn edge_carrier_value(mode: u8, tsb: u8) -> f32 {
    if tsb == 0 {
        return if mode == 1 { -PILOT_AMP } else { PILOT_AMP };
    }
    pilot_value(prbs_w(mode, SEGMENT_AT_POSITION[last_position(tsb) + 1])[0])
}

// ---- TMCC

/// The raw 3 + 3 + 3 + 4 bit fields of a layer (all ones: unused).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LayerInfo {
    pub modulation: u8,
    pub rate: u8,
    pub ti: u8,
    pub segments: u8,
}

impl Default for LayerInfo {
    fn default() -> Self {
        LayerInfo {
            modulation: 7,
            rate: 7,
            ti: 7,
            segments: 15,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tmcc {
    /// 0 ISDB-T, 1 ISDB-TSB.
    pub sys_id: u8,
    pub switching: u8,
    pub emergency: bool,
    pub partial: bool,
    pub cur: [LayerInfo; 3],
    pub next_partial: bool,
    pub next: [LayerInfo; 3],
}

impl Default for Tmcc {
    fn default() -> Self {
        Tmcc {
            sys_id: 0,
            switching: 15,
            emergency: false,
            partial: false,
            cur: [LayerInfo::default(); 3],
            next_partial: true,
            next: [LayerInfo::default(); 3],
        }
    }
}

pub const TMCC_INFO_BITS: usize = 102;
pub const TMCC_SYNC0: [u8; 16] = [0, 0, 1, 1, 0, 1, 0, 1, 1, 1, 1, 0, 1, 1, 1, 0];

fn put(bits: &mut [u8], pos: &mut usize, v: u32, n: usize) {
    for i in (0..n).rev() {
        if *pos < bits.len() {
            bits[*pos] = ((v >> i) & 1) as u8;
        }
        *pos += 1;
    }
}
fn get(bits: &[u8], pos: &mut usize, n: usize) -> u32 {
    let mut v = 0;
    for _ in 0..n {
        v = (v << 1) | (bits.get(*pos).copied().unwrap_or(0) & 1) as u32;
        *pos += 1;
    }
    v
}

pub fn tmcc_pack(t: &Tmcc) -> [u8; TMCC_INFO_BITS] {
    let mut b = [0u8; TMCC_INFO_BITS];
    let mut p = 0;
    put(&mut b, &mut p, t.sys_id as u32, 2);
    put(&mut b, &mut p, t.switching as u32, 4);
    put(&mut b, &mut p, t.emergency as u32, 1);
    put(&mut b, &mut p, t.partial as u32, 1);
    for l in &t.cur {
        put(&mut b, &mut p, l.modulation as u32, 3);
        put(&mut b, &mut p, l.rate as u32, 3);
        put(&mut b, &mut p, l.ti as u32, 3);
        put(&mut b, &mut p, l.segments as u32, 4);
    }
    put(&mut b, &mut p, t.next_partial as u32, 1);
    for l in &t.next {
        put(&mut b, &mut p, l.modulation as u32, 3);
        put(&mut b, &mut p, l.rate as u32, 3);
        put(&mut b, &mut p, l.ti as u32, 3);
        put(&mut b, &mut p, l.segments as u32, 4);
    }
    put(&mut b, &mut p, 7, 3);
    put(&mut b, &mut p, 0xFFF, 12);
    b
}

pub fn tmcc_unpack(b: &[u8]) -> Tmcc {
    let mut p = 0;
    let mut t = Tmcc {
        sys_id: get(b, &mut p, 2) as u8,
        switching: get(b, &mut p, 4) as u8,
        emergency: get(b, &mut p, 1) != 0,
        partial: get(b, &mut p, 1) != 0,
        ..Tmcc::default()
    };
    for i in 0..3 {
        t.cur[i] = LayerInfo {
            modulation: get(b, &mut p, 3) as u8,
            rate: get(b, &mut p, 3) as u8,
            ti: get(b, &mut p, 3) as u8,
            segments: get(b, &mut p, 4) as u8,
        };
    }
    t.next_partial = get(b, &mut p, 1) != 0;
    for i in 0..3 {
        t.next[i] = LayerInfo {
            modulation: get(b, &mut p, 3) as u8,
            rate: get(b, &mut p, 3) as u8,
            ti: get(b, &mut p, 3) as u8,
            segments: get(b, &mut p, 4) as u8,
        };
    }
    t
}

// The (184,102) shortened difference cyclic code: syndromes as 82-bit polynomials in a u128.
const GEN_EXP: [u32; 18] = [
    82, 77, 76, 71, 67, 66, 56, 52, 48, 40, 36, 34, 24, 22, 18, 10, 4, 0,
];
const MASK82: u128 = (1u128 << 82) - 1;

fn gen_low() -> u128 {
    GEN_EXP
        .iter()
        .filter(|&&x| x < 82)
        .fold(0u128, |a, &x| a | (1u128 << x))
}

/// Syndrome contribution of bit j (0 = B20 .. 183 = B203): x^(183 - j) mod g.
fn unit_syndromes() -> &'static [u128; 184] {
    static T: OnceLock<[u128; 184]> = OnceLock::new();
    T.get_or_init(|| {
        let g = gen_low();
        let mut tab = [0u128; 184];
        let mut cur = 1u128;
        for e in 0..184 {
            tab[183 - e] = cur;
            let top = (cur >> 81) & 1 != 0;
            cur = (cur << 1) & MASK82;
            if top {
                cur ^= g;
            }
        }
        tab
    })
}

fn syndrome(bits: &[u8]) -> u128 {
    let t = unit_syndromes();
    let mut s = 0;
    for (j, &b) in bits.iter().take(184).enumerate() {
        if b & 1 != 0 {
            s ^= t[j];
        }
    }
    s
}

/// Parity B122..B203 of the information bits B20..B121.
pub fn tmcc_parity(info: &[u8; TMCC_INFO_BITS]) -> [u8; 82] {
    let mut w = [0u8; 184];
    w[..TMCC_INFO_BITS].copy_from_slice(info);
    let s = syndrome(&w);
    let mut p = [0u8; 82];
    for e in 0..82 {
        p[81 - e] = ((s >> e) & 1) as u8;
    }
    p
}

pub fn tmcc_valid(bits: &[u8; 184]) -> bool {
    syndrome(bits) == 0
}

/// Corrects a received word with the reliabilities (larger = more reliable): up to four flips among the 18 least
/// reliable bits, found by meeting in the middle. True when the word is (now) a code word.
pub fn tmcc_correct(bits: &mut [u8; 184], rel: &[f32; 184]) -> bool {
    let s = syndrome(bits);
    if s == 0 {
        return true;
    }
    let t = unit_syndromes();
    const N: usize = 18;
    let mut idx: Vec<usize> = (0..184).collect();
    idx.sort_by(|&a, &b| {
        rel[a]
            .partial_cmp(&rel[b])
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    // all sets of at most two of the N positions with their syndromes
    let mut subs: Vec<(u128, i8, i8)> = Vec::with_capacity(1 + N + N * (N - 1) / 2);
    subs.push((0, -1, -1));
    for i in 0..N {
        subs.push((t[idx[i]], i as i8, -1));
    }
    for i in 0..N {
        for j in i + 1..N {
            subs.push((t[idx[i]] ^ t[idx[j]], i as i8, j as i8));
        }
    }
    let mut map: std::collections::HashMap<u128, usize> =
        std::collections::HashMap::with_capacity(subs.len() * 2);
    for (k, sub) in subs.iter().enumerate() {
        map.entry(sub.0).or_insert(k);
    }
    let count = |x: &(u128, i8, i8)| (x.1 >= 0) as usize + (x.2 >= 0) as usize;
    let mut best: Option<(usize, usize, usize)> = None;
    for (bi, b) in subs.iter().enumerate() {
        if let Some(&ai) = map.get(&(s ^ b.0)) {
            let a = &subs[ai];
            let overlap = (a.1 >= 0 && (a.1 == b.1 || a.1 == b.2))
                || (a.2 >= 0 && (a.2 == b.1 || a.2 == b.2));
            let n = count(a) + count(b);
            if !overlap && n > 0 && best.is_none_or(|x| n < x.0) {
                best = Some((n, ai, bi));
            }
        }
    }
    let Some((_, ai, bi)) = best else {
        return false;
    };
    for k in [subs[bi].1, subs[bi].2, subs[ai].1, subs[ai].2] {
        if k >= 0 {
            bits[idx[k as usize]] ^= 1;
        }
    }
    true
}

/// The 204 bits B0..B203 of a frame.
pub fn tmcc_frame_bits(
    info: &[u8; TMCC_INFO_BITS],
    even: bool,
    diff: bool,
) -> [u8; SYMBOLS_PER_FRAME] {
    let mut b = [0u8; SYMBOLS_PER_FRAME];
    for i in 0..16 {
        b[1 + i] = if even {
            TMCC_SYNC0[i]
        } else {
            TMCC_SYNC0[i] ^ 1
        };
    }
    for x in b[17..20].iter_mut() {
        *x = diff as u8;
    }
    b[20..122].copy_from_slice(info);
    b[122..].copy_from_slice(&tmcc_parity(info));
    b
}

/// Band carrier numbers of the TMCC carriers of the segment at position `pos`.
pub fn tmcc_carriers(mode: u8, pos: usize, diff: bool) -> Vec<usize> {
    let cps = carriers_per_segment(mode);
    let rows: &[[u16; 13]] = match (diff, mode) {
        (true, 1) => &t::DIFF_TMCC1,
        (true, 2) => &t::DIFF_TMCC2,
        (true, _) => &t::DIFF_TMCC3,
        (false, 1) => &t::SYNC_TMCC1,
        (false, 2) => &t::SYNC_TMCC2,
        (false, _) => &t::SYNC_TMCC3,
    };
    rows.iter().map(|r| pos * cps + r[pos] as usize).collect()
}

pub fn to_layer_info(l: &Layer) -> LayerInfo {
    if !l.used() {
        return LayerInfo::default();
    }
    LayerInfo {
        modulation: l.modulation,
        rate: l.rate,
        ti: l.ti,
        segments: l.segments,
    }
}

pub fn from_layer_info(li: &LayerInfo) -> Option<Layer> {
    if li.segments == 15 && li.modulation == 7 {
        return Some(Layer::default());
    }
    if li.modulation > 3 || li.rate > 4 || li.ti > 3 || li.segments < 1 || li.segments > 13 {
        return None;
    }
    Some(Layer::new(li.segments, li.modulation, li.rate, li.ti))
}

pub fn tmcc_from_params(p: &Params) -> Tmcc {
    Tmcc {
        sys_id: (p.tsb != 0) as u8,
        partial: p.partial,
        cur: [
            to_layer_info(&p.layer[0]),
            to_layer_info(&p.layer[1]),
            to_layer_info(&p.layer[2]),
        ],
        ..Tmcc::default()
    }
}

/// The layer parameters of a TMCC word put into `p` (mode, guard, width and tsb kept). A one-segment receiver takes
/// the partial-reception layer A out of a wider signal.
pub fn params_from_tmcc(t: &Tmcc, p: &Params) -> Option<Params> {
    let mut q = *p;
    for i in 0..3 {
        q.layer[i] = from_layer_info(&t.cur[i])?;
    }
    q.partial = t.partial;
    if q.tsb != 0 && q.total_segments() != q.tsb as usize {
        if q.tsb != 1 || !q.partial || q.layer[0].segments != 1 {
            return None;
        }
        q.layer[1] = Layer::default();
        q.layer[2] = Layer::default();
    }
    if !q.valid() {
        return None;
    }
    Some(q)
}

// ---- constellations

fn axis_level(m: u8, bits: u32) -> i32 {
    match m {
        QPSK | DQPSK => {
            if bits != 0 {
                -1
            } else {
                1
            }
        }
        QAM16 => [3, 1, -3, -1][(bits & 3) as usize],
        _ => [7, 5, 1, 3, -7, -5, -1, -3][(bits & 7) as usize],
    }
}

fn norm(m: u8) -> f32 {
    match m {
        QAM64 => 1.0 / 42f32.sqrt(),
        QAM16 => 1.0 / 10f32.sqrt(),
        _ => std::f32::consts::FRAC_1_SQRT_2,
    }
}

/// Point of a label (b0 the MSB); unit average power.
pub fn map_label(m: u8, label: u32) -> Complex32 {
    let n = bits_per_cell(m);
    let (mut ib, mut qb) = (0u32, 0u32);
    for i in 0..n {
        let bit = (label >> (n - 1 - i)) & 1;
        if i % 2 == 0 {
            ib = (ib << 1) | bit;
        } else {
            qb = (qb << 1) | bit;
        }
    }
    let s = norm(m);
    Complex32::new(axis_level(m, ib) as f32 * s, axis_level(m, qb) as f32 * s)
}

#[inline]
fn sq(v: f32) -> f32 {
    v * v
}

#[inline]
fn demap_axis(m: u8, x: f32, inv: f32, llr: &mut [f32], o: usize, stride: usize) {
    match m {
        QAM16 => {
            let n = 1.0 / 10f32.sqrt();
            let u = x / n;
            let dpos = sq(u - 1.0).min(sq(u - 3.0));
            let dneg = sq(u + 1.0).min(sq(u + 3.0));
            let a = u.abs();
            llr[o] = (dneg - dpos) * 0.1 * inv;
            llr[o + stride] = (sq(a - 1.0) - sq(a - 3.0)) * 0.1 * inv;
        }
        QAM64 => {
            let n = 1.0 / 42f32.sqrt();
            let u = x / n;
            let a = u.abs();
            let lvl = |v: f32| {
                let v = v * 0.5;
                let v = if !(v >= 0.0) { 0.0 } else { v.min(3.0) };
                2.0 * (v as i32) as f32 + 1.0
            };
            let dpos = sq(u - lvl(u));
            let dneg = sq(u + lvl(-u));
            let d0b = sq(a - 5.0).min(sq(a - 7.0));
            let d1b = sq(a - 1.0).min(sq(a - 3.0));
            let d0c = sq(a - 1.0).min(sq(a - 7.0));
            let d1c = sq(a - 3.0).min(sq(a - 5.0));
            let n2 = 1.0 / 42.0;
            llr[o] = (dneg - dpos) * n2 * inv;
            llr[o + stride] = (d1b - d0b) * n2 * inv;
            llr[o + 2 * stride] = (d1c - d0c) * n2 * inv;
        }
        _ => {
            llr[o] = 4.0 * std::f32::consts::FRAC_1_SQRT_2 * x * inv;
        }
    }
}

/// Max-log bit LLRs (> 0: bit 0) of cells with noise variances `n0`, `bits_per_cell` values per cell, b0 first.
pub fn demap_cells(m: u8, z: &[Complex32], n0: &[f32], llr: &mut [f32]) {
    let bpc = bits_per_cell(m);
    for (c, (zz, nn)) in z.iter().zip(n0.iter()).enumerate() {
        let inv = 1.0 / nn.max(1e-12);
        let o = c * bpc;
        if o + bpc > llr.len() {
            break;
        }
        let (re, im) = if zz.re.is_finite() && zz.im.is_finite() {
            (zz.re, zz.im)
        } else {
            (0.0, 0.0)
        };
        demap_axis(m, re, inv, llr, o, 2);
        demap_axis(m, im, inv, llr, o + 1, 2);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tmcc_code_and_correction() {
        let p = Params {
            partial: true,
            layer: [
                Layer::new(1, QPSK, R23, 2),
                Layer::new(12, QAM64, R34, 1),
                Layer::default(),
            ],
            ..Params::default()
        };
        let info = tmcc_pack(&tmcc_from_params(&p));
        let fb = tmcc_frame_bits(&info, true, false);
        let mut w = [0u8; 184];
        w.copy_from_slice(&fb[20..]);
        assert!(tmcc_valid(&w));
        let t = tmcc_unpack(&w[..102]);
        assert_eq!(
            params_from_tmcc(&t, &Params::default()).unwrap(),
            Params { ..p }
        );
        // four errors on the least reliable bits are corrected
        let mut rel = [1.0f32; 184];
        for &k in &[3usize, 50, 120, 170] {
            w[k] ^= 1;
            rel[k] = 0.1;
        }
        assert!(!tmcc_valid(&w));
        assert!(tmcc_correct(&mut w, &rel));
        assert_eq!(&w[..], &fb[20..]);
    }

    #[test]
    fn demap_signs() {
        for m in [QPSK, QAM16, QAM64] {
            let n = bits_per_cell(m);
            for lab in 0..(1u32 << n) {
                let z = map_label(m, lab);
                let mut l = vec![0f32; n];
                demap_cells(m, &[z], &[0.01], &mut l);
                for (i, v) in l.iter().enumerate() {
                    let bit = (lab >> (n - 1 - i)) & 1;
                    assert_eq!(*v < 0.0, bit == 1, "mod {m} label {lab} bit {i}");
                }
            }
        }
    }

    #[test]
    fn layouts() {
        let p = Params {
            partial: true,
            layer: [
                Layer::new(1, QPSK, R23, 2),
                Layer::new(12, QAM64, R34, 1),
                Layer::default(),
            ],
            ..Params::default()
        };
        assert!(p.valid());
        assert_eq!(
            packets_per_frame(3, &p.layer[1]),
            12 * 384 * 204 * 6 * 3 / 4 / 1632
        );
        assert_eq!(prbs_w(3, 0).len(), 432);
    }
}
