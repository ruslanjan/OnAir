// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-SH OFDM tables (ETSI EN 302 583 V1.2.1 clause 5.7), port of `core/src/dvbsh/dvbsh_ofdm.cpp`: the 1K mode next
//! to the DVB-T 2K / 4K / 8K ones, the symbol interleaver with the 1K permutation (table 5.16), the TPS with the
//! DVB-SH fields (5.7.4.3.2), the constellations and the soft demapper. The DVB-T carrier tables, pilot sequence,
//! constellations and demapper are copied from `modes/dvbt` (EN 300 744).

use crate::fec::{CU_BITS, NUM_PATTERNS, SH_FRAME_CU, TiConfig, codewords_per_sh_frame, ti_delays};
use onair_core::Complex32;
use std::sync::OnceLock;

pub const MODE_2K: u8 = 0;
pub const MODE_8K: u8 = 1;
pub const MODE_4K: u8 = 2;
pub const MODE_1K: u8 = 3;
pub const QPSK: u8 = 0;
pub const QAM16: u8 = 1;

pub fn fft_n(mode: u8) -> usize {
    match mode & 3 {
        MODE_8K => 8192,
        MODE_4K => 4096,
        MODE_1K => 1024,
        _ => 2048,
    }
}
/// 853, 1705, 3409, 6817.
pub fn carriers_k(mode: u8) -> usize {
    fft_n(mode) / 1024 * 852 + 1
}
pub fn data_carriers(mode: u8) -> usize {
    fft_n(mode) / 1024 * 756
}
/// guard 0..3 = 1/32, 1/16, 1/8, 1/4.
pub fn guard_samples(mode: u8, guard: u8) -> usize {
    fft_n(mode) >> (5 - guard.min(3) as usize)
}
pub fn mode_name(mode: u8) -> &'static str {
    ["2K", "8K", "4K", "1K"][(mode & 3) as usize]
}
pub fn guard_name(g: u8) -> &'static str {
    ["1/32", "1/16", "1/8", "1/4"][(g & 3) as usize]
}
fn bits_per_cell(modulation: u8) -> usize {
    2 * (modulation.min(2) as usize + 1)
}
fn alpha_of(hier: u8) -> i32 {
    match hier {
        2 => 2,
        3 => 4,
        _ => 1,
    }
}

/// The OFDM elementary rate: 8 MHz 64/7 MHz ... 5 MHz 40/7 MHz; the 1.7 MHz channel 12.8/7 MHz.
pub fn sample_rate(bw_mhz: f64) -> f64 {
    if bw_mhz < 3.0 {
        12.8e6 / 7.0
    } else {
        8e6 / 7.0 * bw_mhz
    }
}

/// SH-A transmission parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Params {
    pub mode: u8,
    pub guard: u8,
    pub modulation: u8,
    /// 0 non-hierarchical, 1/2/3 = alpha 1/2/4 (16-QAM only).
    pub hier: u8,
    /// Punct_Pat_ID of the HP (or only) stream.
    pub pat_hp: usize,
    pub pat_lp: usize,
    pub cell_id: u16,
    pub ti: TiConfig,
    pub bw_mhz: f64,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            mode: MODE_2K,
            guard: 2,
            modulation: QPSK,
            hier: 0,
            pat_hp: 4,
            pat_lp: 4,
            cell_id: 0,
            ti: TiConfig::default(),
            bw_mhz: 5.0,
        }
    }
}

impl Params {
    /// The fields that change the data path.
    pub fn same_layout(&self, o: &Params) -> bool {
        self.mode == o.mode
            && self.guard == o.guard
            && self.modulation == o.modulation
            && self.hier == o.hier
            && self.pat_hp == o.pat_hp
            && self.pat_lp == o.pat_lp
            && self.ti == o.ti
    }
}

/// Bits one stream carries per data cell (2: QPSK and each stream of hierarchical 16-QAM; 4: 16-QAM).
pub fn stream_bits_per_cell(p: &Params) -> usize {
    if p.modulation == QAM16 && p.hier == 0 {
        4
    } else {
        2
    }
}
pub fn stream_bits_per_symbol(p: &Params) -> usize {
    data_carriers(p.mode) * stream_bits_per_cell(p)
}
/// OFDM frames per SH frame (16 .. 1).
pub fn frames_per_sh_frame(p: &Params) -> usize {
    (SH_FRAME_CU * CU_BITS / (stream_bits_per_symbol(p) * 68)).max(1)
}
pub fn super_frames_per_sh_frame(p: &Params) -> usize {
    (frames_per_sh_frame(p) / 4).max(1)
}
/// Useful bit rate (MPEG-TS) of the HP (or LP) stream at the OFDM sample rate fs.
pub fn net_bitrate(p: &Params, fs: f64, lp: bool) -> f64 {
    let pat = if lp { p.pat_lp } else { p.pat_hp };
    let sym = (fft_n(p.mode) + guard_samples(p.mode, p.guard)) as f64 / fs;
    let sh = sym * (SH_FRAME_CU * CU_BITS) as f64 / stream_bits_per_symbol(p) as f64;
    codewords_per_sh_frame(pat) as f64 * 8.0 * 188.0 * 8.0 / sh
}

// ============================================================================ carrier tables
/// Table 5.27, 1K mode.
const CP1K: [u16; 25] = [
    0, 48, 54, 87, 141, 156, 192, 201, 255, 279, 282, 333, 432, 450, 483, 525, 531, 618, 636, 714,
    759, 765, 786, 813, 852,
];
/// Table 5.28, 1K mode.
const TPS1K: [u16; 7] = [34, 209, 346, 413, 569, 688, 790];

pub fn continual_pilots(mode: u8) -> &'static [u16] {
    match mode & 3 {
        MODE_8K => &CP8K,
        MODE_4K => &CP8K[..89],
        MODE_1K => &CP1K,
        _ => &CP2K,
    }
}
pub fn tps_carriers(mode: u8) -> &'static [u16] {
    match mode & 3 {
        MODE_8K => &TPS8K,
        MODE_4K => &TPS8K[..34],
        MODE_1K => &TPS1K,
        _ => &TPS2K,
    }
}
pub const ROLE_DATA: u8 = 0;
/// 0 data, 1 scattered, 2 continual, 3 TPS.
pub fn carrier_roles(mode: u8, sym: usize, roles: &mut Vec<u8>) {
    let k = carriers_k(mode);
    roles.clear();
    roles.resize(k, ROLE_DATA);
    let mut i = 3 * (sym % 4);
    while i < k {
        roles[i] = 1;
        i += 12;
    }
    for &c in continual_pilots(mode) {
        roles[c as usize] = 2;
    }
    for &c in tps_carriers(mode) {
        roles[c as usize] = 3;
    }
}

/// H(q), q = 0..dataCarriers-1 (tables 5.16 - 5.19).
pub fn symbol_permutation(mode: u8) -> &'static [u32] {
    static H: [OnceLock<Vec<u32>>; 4] = [
        OnceLock::new(),
        OnceLock::new(),
        OnceLock::new(),
        OnceLock::new(),
    ];
    let m = mode & 3;
    H[m as usize].get_or_init(|| {
        const P1K: [u32; 9] = [4, 3, 0, 6, 2, 8, 1, 5, 7];
        const P2K: [u32; 10] = [4, 3, 9, 6, 2, 8, 1, 5, 7, 0];
        const P4K: [u32; 11] = [6, 3, 0, 9, 4, 2, 1, 8, 5, 10, 7];
        const P8K: [u32; 12] = [7, 1, 4, 2, 9, 6, 8, 10, 0, 3, 11, 5];
        let mmax = fft_n(m);
        let nmax = data_carriers(m);
        let nr = mmax.trailing_zeros() as usize;
        let bp: &[u32] = match m {
            MODE_1K => &P1K,
            MODE_2K => &P2K,
            MODE_4K => &P4K,
            _ => &P8K,
        };
        let mut h = Vec::with_capacity(nmax);
        let mut reg: u32 = 1;
        let mask = (1u32 << (nr - 1)) - 1;
        for i in 0..mmax {
            let mut r = 0;
            if i >= 2 {
                if i > 2 {
                    let nb = match m {
                        MODE_1K => (reg ^ (reg >> 5)) & 1,
                        MODE_2K => (reg ^ (reg >> 3)) & 1,
                        MODE_4K => (reg ^ (reg >> 2)) & 1,
                        _ => (reg ^ (reg >> 1) ^ (reg >> 4) ^ (reg >> 6)) & 1,
                    };
                    reg = ((reg >> 1) | (nb << (nr - 2))) & mask;
                }
                r = reg;
            }
            let mut v = 0u32;
            for k in 0..nr - 1 {
                v |= ((r >> k) & 1) << bp[k];
            }
            let hq = (((i % 2) as u32) << (nr - 1)) + v;
            if (hq as usize) < nmax {
                h.push(hq);
            }
        }
        h
    })
}

// ============================================================================ TPS (5.7.4.3)
fn put(s: &mut [u8; 68], first: usize, last: usize, mut v: u32) {
    for i in (first..=last).rev() {
        s[i] = (v & 1) as u8;
        v >>= 1;
    }
}
fn get(s: &[u8; 68], a: usize, b: usize) -> u32 {
    (a..=b).fold(0, |v, i| (v << 1) | s[i] as u32)
}
fn bch(s: &mut [u8; 68]) {
    let mut reg: u32 = 0;
    let mut inp = [0u8; 113];
    inp[60..113].copy_from_slice(&s[1..54]);
    for &b in inp.iter() {
        let fb = (b as u32 ^ reg) & 1;
        reg >>= 1;
        reg |= fb << 13;
        reg ^= (fb << 12) ^ (fb << 11) ^ (fb << 9) ^ (fb << 8) ^ (fb << 7) ^ (fb << 5) ^ (fb << 4);
    }
    for i in 0..14 {
        s[54 + i] = ((reg >> i) & 1) as u8;
    }
}
/// The 32 interleaver bits B1..B32 (figure 5.36): B1 the MSB.
fn ti_word(c: &TiConfig) -> u32 {
    ((c.common_multiplier & 63) << 26)
        | ((c.late_taps & 63) << 20)
        | ((c.slices & 63) << 14)
        | ((c.slice_distance & 255) << 6)
        | (c.non_late_increment & 63)
}
/// B(first) .. B(first + n - 1).
fn bits_b(w: u32, first: u32, n: u32) -> u32 {
    (w >> (32 - (first - 1) - n)) & ((1u32 << n) - 1)
}

/// s0..s67 of frame `fi` (0..3) of a super-frame that is number `sf_in_sh` in its SH frame.
pub fn tps_bits(p: &Params, fi: usize, sf_in_sh: usize) -> [u8; 68] {
    let mut s = [0u8; 68];
    let fi = fi & 3;
    let w = ti_word(&p.ti);
    s[0] = prbs_w()[0];
    put(&mut s, 1, 16, if fi & 1 != 0 { 0xCA11 } else { 0x35EE });
    put(&mut s, 17, 22, 37);
    put(&mut s, 23, 24, fi as u32);
    put(&mut s, 25, 26, p.modulation as u32);
    put(&mut s, 27, 29, p.hier as u32);
    const B30: [u32; 4] = [0, 7, 0, 23];
    const B34: [u32; 4] = [1, 11, 17, 27];
    const B48: [u32; 4] = [2, 12, 18, 28];
    match fi {
        0 => put(&mut s, 30, 33, p.pat_hp as u32),
        2 => put(
            &mut s,
            30,
            33,
            if p.hier != 0 { p.pat_lp as u32 } else { 0 },
        ),
        _ => put(&mut s, 30, 33, bits_b(w, B30[fi], 4)),
    }
    put(&mut s, 34, 34, bits_b(w, B34[fi], 1));
    put(
        &mut s,
        35,
        35,
        if fi & 1 != 0 {
            (sf_in_sh & 1) as u32
        } else {
            ((sf_in_sh >> 1) & 1) as u32
        },
    );
    put(&mut s, 36, 37, p.guard as u32);
    put(&mut s, 38, 39, p.mode as u32);
    put(
        &mut s,
        40,
        47,
        if fi & 1 != 0 {
            (p.cell_id & 0xFF) as u32
        } else {
            (p.cell_id >> 8) as u32
        },
    );
    put(&mut s, 48, 52, bits_b(w, B48[fi], 5));
    put(&mut s, 53, 53, 1); // DVB-SH
    bch(&mut s);
    s
}

/// One decoded TPS frame.
#[derive(Clone, Copy, Debug, Default)]
pub struct TpsFrame {
    pub frame_idx: usize,
    pub mode: u8,
    pub guard: u8,
    pub modulation: u8,
    pub hier: u8,
    pub length: u32,
    pub sh: bool,
    pub s30_33: u32,
    pub s34: u32,
    pub s35: u32,
    pub s48_52: u32,
    pub cell_byte: u32,
}

/// Validates the sync word and the BCH code (up to `max_fix` errors corrected) and splits the fields.
pub fn tps_decode(bits: &[u8], max_fix: usize) -> Option<TpsFrame> {
    if bits.len() < 68 {
        return None;
    }
    let mut s = [0u8; 68];
    for i in 0..68 {
        s[i] = bits[i] & 1;
    }
    let valid = |s: &[u8; 68]| {
        let sync = get(s, 1, 16);
        if sync != 0x35EE && sync != 0xCA11 {
            return false;
        }
        let mut c = *s;
        bch(&mut c);
        c[54..] == s[54..]
    };
    let mut ok = valid(&s);
    let mut i = 1;
    while !ok && max_fix >= 1 && i < 68 {
        s[i] ^= 1;
        ok = valid(&s);
        let mut j = i + 1;
        while !ok && max_fix >= 2 && j < 68 {
            s[j] ^= 1;
            ok = valid(&s);
            if !ok {
                s[j] ^= 1;
            }
            j += 1;
        }
        if !ok {
            s[i] ^= 1;
        }
        i += 1;
    }
    if !ok {
        return None;
    }
    let f = TpsFrame {
        frame_idx: get(&s, 23, 24) as usize,
        length: get(&s, 17, 22),
        modulation: get(&s, 25, 26) as u8,
        hier: get(&s, 27, 29) as u8,
        s30_33: get(&s, 30, 33),
        s34: get(&s, 34, 34),
        s35: get(&s, 35, 35),
        guard: get(&s, 36, 37) as u8,
        mode: get(&s, 38, 39) as u8,
        cell_byte: get(&s, 40, 47),
        s48_52: get(&s, 48, 52),
        sh: get(&s, 53, 53) != 0,
    };
    if ((f.frame_idx & 1) != 0) != (get(&s, 1, 16) == 0xCA11) {
        return None;
    }
    Some(f)
}

/// Assembles a super-frame's four TPS frames (indexed by frame number) into the parameters and the super-frame number.
pub fn tps_combine(f: &[TpsFrame; 4]) -> Option<(Params, usize)> {
    for (i, t) in f.iter().enumerate() {
        if t.frame_idx != i || !t.sh {
            return None;
        }
        if t.mode != f[0].mode
            || t.guard != f[0].guard
            || t.modulation != f[0].modulation
            || t.hier != f[0].hier
        {
            return None;
        }
    }
    if f[0].modulation > 1 || f[0].hier > 3 || (f[0].hier != 0 && f[0].modulation != QAM16) {
        return None;
    }
    let mut p = Params {
        mode: f[0].mode,
        guard: f[0].guard,
        modulation: f[0].modulation,
        hier: f[0].hier,
        pat_hp: f[0].s30_33 as usize,
        ..Default::default()
    };
    p.pat_lp = if p.hier != 0 {
        f[2].s30_33 as usize
    } else {
        p.pat_hp
    };
    if p.pat_hp >= NUM_PATTERNS || p.pat_lp >= NUM_PATTERNS {
        return None;
    }
    let mut w: u32 = 0;
    let mut add = |v: u32, n: u32| w = (w << n) | v;
    add(f[0].s34, 1);
    add(f[0].s48_52, 5);
    add(f[1].s30_33, 4);
    add(f[1].s34, 1);
    add(f[1].s48_52, 5);
    add(f[2].s34, 1);
    add(f[2].s48_52, 5);
    add(f[3].s30_33, 4);
    add(f[3].s34, 1);
    add(f[3].s48_52, 5);
    p.ti = TiConfig {
        common_multiplier: bits_b(w, 1, 6),
        late_taps: bits_b(w, 7, 6),
        slices: bits_b(w, 13, 6),
        slice_distance: bits_b(w, 19, 8),
        non_late_increment: bits_b(w, 27, 6),
    };
    p.cell_id = ((f[0].cell_byte << 8) | f[1].cell_byte) as u16;
    let sf = (f[0].s35 * 2 + f[1].s35) as usize;
    ti_delays(&p.ti, SH_FRAME_CU)?;
    Some((p, sf))
}

// ============================================================================ copied from modes/dvbt (EN 300 744)
const CP2K: [u16; 45] = [
    0, 48, 54, 87, 141, 156, 192, 201, 255, 279, 282, 333, 432, 450, 483, 525, 531, 618, 636, 714,
    759, 765, 780, 804, 873, 888, 918, 939, 942, 969, 984, 1050, 1101, 1107, 1110, 1137, 1140,
    1146, 1206, 1269, 1323, 1377, 1491, 1683, 1704,
];
const CP8K: [u16; 177] = [
    0, 48, 54, 87, 141, 156, 192, 201, 255, 279, 282, 333, 432, 450, 483, 525, 531, 618, 636, 714,
    759, 765, 780, 804, 873, 888, 918, 939, 942, 969, 984, 1050, 1101, 1107, 1110, 1137, 1140,
    1146, 1206, 1269, 1323, 1377, 1491, 1683, 1704, 1752, 1758, 1791, 1845, 1860, 1896, 1905, 1959,
    1983, 1986, 2037, 2136, 2154, 2187, 2229, 2235, 2322, 2340, 2418, 2463, 2469, 2484, 2508, 2577,
    2592, 2622, 2643, 2646, 2673, 2688, 2754, 2805, 2811, 2814, 2841, 2844, 2850, 2910, 2973, 3027,
    3081, 3195, 3387, 3408, 3456, 3462, 3495, 3549, 3564, 3600, 3609, 3663, 3687, 3690, 3741, 3840,
    3858, 3891, 3933, 3939, 4026, 4044, 4122, 4167, 4173, 4188, 4212, 4281, 4296, 4326, 4347, 4350,
    4377, 4392, 4458, 4509, 4515, 4518, 4545, 4548, 4554, 4614, 4677, 4731, 4785, 4899, 5091, 5112,
    5160, 5166, 5199, 5253, 5268, 5304, 5313, 5367, 5391, 5394, 5445, 5544, 5562, 5595, 5637, 5643,
    5730, 5748, 5826, 5871, 5877, 5892, 5916, 5985, 6000, 6030, 6051, 6054, 6081, 6096, 6162, 6213,
    6219, 6222, 6249, 6252, 6258, 6318, 6381, 6435, 6489, 6603, 6795, 6816,
];
const TPS2K: [u16; 17] = [
    34, 50, 209, 346, 413, 569, 595, 688, 790, 901, 1073, 1219, 1262, 1286, 1469, 1594, 1687,
];
const TPS8K: [u16; 68] = [
    34, 50, 209, 346, 413, 569, 595, 688, 790, 901, 1073, 1219, 1262, 1286, 1469, 1594, 1687, 1738,
    1754, 1913, 2050, 2117, 2273, 2299, 2392, 2494, 2605, 2777, 2923, 2966, 2990, 3173, 3298, 3391,
    3442, 3458, 3617, 3754, 3821, 3977, 4003, 4096, 4198, 4309, 4481, 4627, 4670, 4694, 4877, 5002,
    5095, 5146, 5162, 5321, 5458, 5525, 5681, 5707, 5800, 5902, 6013, 6185, 6331, 6374, 6398, 6581,
    6706, 6799,
];

/// The pilot reference sequence w_k, k = 0..6816.
pub fn prbs_w() -> &'static [u8] {
    static W: OnceLock<Vec<u8>> = OnceLock::new();
    W.get_or_init(|| {
        let mut reg: u32 = 0x7FF;
        (0..6817)
            .map(|_| {
                let v = (reg & 1) as u8;
                let nb = ((reg >> 2) ^ reg) & 1;
                reg = (reg >> 1) | (nb << 10);
                v
            })
            .collect()
    })
}
/// Pilot value of carrier k (real): 4/3 * 2 * (1/2 - w_k).
pub fn pilot_value(k: usize) -> f32 {
    if prbs_w()[k] != 0 {
        -4.0 / 3.0
    } else {
        4.0 / 3.0
    }
}

/// Label -> point for `modulation` and `hier` (unit mean power for alpha 1).
pub fn constellation(modulation: u8, hier: u8) -> Vec<Complex32> {
    let m = bits_per_cell(modulation);
    let size = 1usize << m;
    let alpha = alpha_of(hier);
    let norm: f32 = match (m, alpha) {
        (2, _) => 1.0 / 2f32.sqrt(),
        (4, 1) => 1.0 / 10f32.sqrt(),
        (4, 2) => 1.0 / 20f32.sqrt(),
        (4, _) => 1.0 / 52f32.sqrt(),
        (_, 1) => 1.0 / 42f32.sqrt(),
        (_, 2) => 1.0 / 60f32.sqrt(),
        _ => 1.0 / 108f32.sqrt(),
    };
    let bpa = m / 2;
    let spa = ((size as f64).sqrt().round() as i32) / 2 - 1;
    let mut pts = vec![Complex32::new(0.0, 0.0); size];
    let low = (1usize << (bpa - 1)) - 1;
    for i in 0..size {
        let q = (i >> (2 * (bpa - 1))) & 3;
        let sign0 = if q >> 1 != 0 { -1 } else { 1 };
        let sign1 = if q & 1 != 0 { -1 } else { 1 };
        let mut x = (i >> (bpa - 1)) & low;
        let mut y = i & low;
        let xval = alpha + (spa - x as i32) * 2;
        let yval = alpha + (spa - y as i32) * 2;
        let val = (((x >> 1) ^ x) << (bpa - 1)) | ((y >> 1) ^ y);
        x = 0;
        y = 0;
        for j in 0..bpa - 1 {
            x += ((val >> (1 + 2 * j)) & 1) << j;
            y += ((val >> (2 * j)) & 1) << j;
        }
        let v = (q << (2 * (bpa - 1))) + (x << (bpa - 1)) + y;
        pts[v] = Complex32::new((sign0 * xval) as f32 * norm, (sign1 * yval) as f32 * norm);
    }
    pts
}

/// Per-axis LLR tables of a constellation: for label bit j, the axis it moves and f(y) = min(bit 1) - min(bit 0) of
/// the squared distance on that axis, sampled on a grid (linear interpolation in between: the function is piecewise
/// linear with its corners half-way between levels).
pub struct Demapper {
    pub nbits: usize,
    axis: [u8; 6],
    lut: Vec<Vec<f32>>,
    r: f32,
    scale: f32,
}

const GRID: usize = 2048;

impl Demapper {
    pub fn new(pts: &[Complex32]) -> Demapper {
        let size = pts.len().max(2);
        let m = size.trailing_zeros() as usize;
        let mx = pts
            .iter()
            .map(|p| p.re.abs().max(p.im.abs()))
            .fold(0.0f32, f32::max);
        let r = mx + 1.2;
        let scale = GRID as f32 / (2.0 * r);
        let mut axis = [0u8; 6];
        let mut lut = Vec::new();
        for j in 0..m {
            let sh = m - 1 - j;
            let moves_re = (0..size).any(|i| (pts[i].re - pts[i ^ (1 << sh)].re).abs() > 1e-6);
            axis[j] = if moves_re { 0 } else { 1 };
            let t: Vec<f32> = (0..=GRID + 1)
                .map(|g| {
                    let y = -r + g as f32 / scale;
                    let (mut m0, mut m1) = (f32::MAX, f32::MAX);
                    for (i, p) in pts.iter().enumerate() {
                        let c = if moves_re { p.re } else { p.im };
                        let e = (y - c) * (y - c);
                        if (i >> sh) & 1 == 1 {
                            m1 = m1.min(e);
                        } else {
                            m0 = m0.min(e);
                        }
                    }
                    m1 - m0
                })
                .collect();
            lut.push(t);
        }
        Demapper {
            nbits: m,
            axis,
            lut,
            r,
            scale,
        }
    }

    /// LLRs (> 0: bit 0) of `count` cells, `llr[c * m + j]`, j = 0 the MSB; `n0` the noise variance per cell.
    pub fn demap(&self, cells: &[Complex32], n0: &[f32], llr: &mut [f32]) {
        let m = self.nbits;
        let hi = GRID as f32 - 0.001;
        for (c, (y, &nz)) in cells.iter().zip(n0.iter()).enumerate() {
            let w = 1.0 / (2.0 * nz).max(1e-9);
            let yy = [y.re, y.im];
            for j in 0..m {
                let v = yy[self.axis[j] as usize];
                let mut t = (v + self.r) * self.scale;
                t = if t.is_finite() { t.clamp(0.0, hi) } else { 0.0 };
                let i = t as usize;
                let fr = t - i as f32;
                let l = &self.lut[j];
                llr[c * m + j] = w * (l[i] + fr * (l[i + 1] - l[i]));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tps_roundtrip_and_permutation() {
        for m in 0..4u8 {
            let h = symbol_permutation(m);
            assert_eq!(h.len(), data_carriers(m));
            let mut s: Vec<u32> = h.to_vec();
            s.sort();
            assert!(s.iter().enumerate().all(|(i, &v)| v as usize == i));
        }
        let p = Params {
            mode: MODE_1K,
            modulation: QAM16,
            hier: 2,
            pat_hp: 8,
            pat_lp: 3,
            cell_id: 0x1234,
            ti: TiConfig {
                common_multiplier: 5,
                late_taps: 24,
                slices: 3,
                slice_distance: 7,
                non_late_increment: 9,
            },
            ..Default::default()
        };
        let mut f = [TpsFrame::default(); 4];
        for (i, t) in f.iter_mut().enumerate() {
            let mut b = tps_bits(&p, i, 2);
            b[20] ^= 1;
            *t = tps_decode(&b, 2).unwrap();
        }
        let (q, sf) = tps_combine(&f).unwrap();
        assert_eq!(sf, 2);
        assert!(q.same_layout(&p));
        assert_eq!(q.cell_id, 0x1234);
    }
}
