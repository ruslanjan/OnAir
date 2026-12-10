// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi HaLow (IEEE 802.11ah, S1G) physical layer: the OFDM layouts of the 1, 2, 4, 8 and 16 MHz channels, the training fields, the
//! MCS table, CRC-4, scrambler, BCC (rate 1/2 with 2/3, 3/4, 5/6 puncturing) and its Viterbi decoder, the interleaver, BPSK to 256-QAM
//! and the SIG fields of the S1G_1M, S1G_SHORT and S1G_LONG preambles. IEEE 802.11-2020 clause 23 (the 802.11ac VHT PHY clocked down
//! by 10: 31.25 kHz tones, 40 us symbols). Port of core/src/halow/halow_phy.cpp, halow_code.cpp and halow_sig.cpp.
//!
//! One tone grid for every width: tone k is FFT bin k whatever the sample rate, so 1 / 2 / 4 MHz are handled on a 128-point grid at
//! 4 Msps, 8 MHz on 256 points at 8 Msps, 16 MHz on 512 points at 16 Msps (two 8 MHz halves around +-128 tones).
//!
//! As in the C++ (see its README): written from public descriptions without the standard at hand; the 4 / 8 / 16 MHz LTF sequences,
//! the SIG bit positions of the short / long preambles, the pilot values and the 2-encoder parsing are unverified against real radios.

use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::{Arc, OnceLock};

mod coding;
mod layout;

pub use coding::*;
pub use layout::*;

pub const W1: usize = 0;
pub const W2: usize = 1;
pub const W4: usize = 2;
pub const W8: usize = 3;
pub const W16: usize = 4;
pub const NUM_WIDTHS: usize = 5;

pub const PRE_SHORT: u8 = 0;
pub const PRE_LONG: u8 = 1;
pub const PRE_1M: u8 = 2;

pub fn width_mhz(w: usize) -> u32 {
    1 << w
}
/// FFT size of the grid the width is handled on.
pub fn nfft(w: usize) -> usize {
    if w <= W4 {
        128
    } else if w == W8 {
        256
    } else {
        512
    }
}
pub fn grid_rate(w: usize) -> f64 {
    nfft(w) as f64 * 31_250.0
}
/// Smallest radio rate that holds the channel.
pub fn min_rate_hz(w: usize) -> f64 {
    [2e6, 2e6, 4e6, 8e6, 16e6][w.min(4)]
}
pub fn preamble_name(p: u8) -> &'static str {
    match p {
        PRE_SHORT => "short",
        PRE_LONG => "long",
        _ => "1M",
    }
}
pub fn bin(k: i32, n: usize) -> usize {
    (k + n as i32).rem_euclid(n as i32) as usize
}

/// Tones of a channel width (tone index k; 0 = a tone that does not exist in this copy).
#[derive(Clone, Debug, Default)]
pub struct Layout {
    pub data_k: Vec<i32>,
    pub pilot_k: Vec<i32>,
}

#[derive(Clone, Debug, Default)]
pub struct WidthInfo {
    pub w: usize,
    pub n: usize,
    pub used_hi: i32,
    pub n_used: usize,
    pub nsd: usize,
    pub ncol: usize,
    pub nrow: usize,
    pub sig_ncbps: usize,
    pub sig_ncol: usize,
    pub sig_nrow: usize,
    pub data: Layout,
    pub sig: Vec<Layout>,
    pub sig_syms: usize,
    pub sig_info_bits: usize,
    pub stf_samples: usize,
    pub ltf_syms: usize,
}

const LTF_NEG: [i32; 26] = [
    1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1,
];
const LTF_POS: [i32; 26] = [
    1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1,
];

fn ltf2(k: i32) -> i32 {
    if k == 0 || !(-28..=28).contains(&k) {
        return 0;
    }
    if k == -28 || k == -27 {
        return 1;
    }
    if k == 27 || k == 28 {
        return -1;
    }
    if k < 0 {
        LTF_NEG[(k + 26) as usize]
    } else {
        LTF_POS[(k - 1) as usize]
    }
}

// ---------------------------------------------------------------- MCS

#[derive(Clone, Copy, Debug)]
pub struct Mcs {
    pub nbpscs: usize,
    pub num: u32,
    pub den: u32,
    pub rep: bool,
    pub name: &'static str,
}

pub fn mcs_info(mcs: u32) -> Mcs {
    const T: [Mcs; 11] = [
        Mcs {
            nbpscs: 1,
            num: 1,
            den: 2,
            rep: false,
            name: "BPSK 1/2",
        },
        Mcs {
            nbpscs: 2,
            num: 1,
            den: 2,
            rep: false,
            name: "QPSK 1/2",
        },
        Mcs {
            nbpscs: 2,
            num: 3,
            den: 4,
            rep: false,
            name: "QPSK 3/4",
        },
        Mcs {
            nbpscs: 4,
            num: 1,
            den: 2,
            rep: false,
            name: "16-QAM 1/2",
        },
        Mcs {
            nbpscs: 4,
            num: 3,
            den: 4,
            rep: false,
            name: "16-QAM 3/4",
        },
        Mcs {
            nbpscs: 6,
            num: 2,
            den: 3,
            rep: false,
            name: "64-QAM 2/3",
        },
        Mcs {
            nbpscs: 6,
            num: 3,
            den: 4,
            rep: false,
            name: "64-QAM 3/4",
        },
        Mcs {
            nbpscs: 6,
            num: 5,
            den: 6,
            rep: false,
            name: "64-QAM 5/6",
        },
        Mcs {
            nbpscs: 8,
            num: 3,
            den: 4,
            rep: false,
            name: "256-QAM 3/4",
        },
        Mcs {
            nbpscs: 8,
            num: 5,
            den: 6,
            rep: false,
            name: "256-QAM 5/6",
        },
        Mcs {
            nbpscs: 1,
            num: 1,
            den: 2,
            rep: true,
            name: "BPSK 1/2 x2",
        },
    ];
    T[mcs.min(10) as usize]
}

/// The combinations the standard allows (whole data bits per symbol, the 11ac exceptions).
pub fn mcs_valid(w: usize, mcs: u32, nss: usize) -> bool {
    if mcs > 10 || !(1..=4).contains(&nss) || w >= NUM_WIDTHS {
        return false;
    }
    if mcs == 10 {
        return w == W1;
    }
    let m = mcs_info(mcs);
    let n = info(w).nsd * m.nbpscs * nss;
    if !(n * m.num as usize).is_multiple_of(m.den as usize) {
        return false;
    }
    !((w == W8 && mcs == 6 && nss == 3) || (w == W16 && mcs == 9 && nss == 3))
}

pub fn data_bits_per_sym(w: usize, mcs: u32, nss: usize) -> usize {
    if !mcs_valid(w, mcs, nss) {
        return 0;
    }
    let m = mcs_info(mcs);
    let mut n = info(w).nsd * m.nbpscs * nss;
    if m.rep {
        n /= 2;
    }
    n * m.num as usize / m.den as usize
}

/// BCC encoders: one per 2400 data bits per symbol (unverified for S1G).
pub fn encoders(w: usize, mcs: u32, nss: usize) -> usize {
    let nd = data_bits_per_sym(w, mcs, nss);
    if nd == 0 { 1 } else { nd.div_ceil(2400) }
}

pub fn data_symbols(w: usize, mcs: u32, len: usize, nss: usize, stbc: bool) -> usize {
    let nd = data_bits_per_sym(w, mcs, nss);
    if nd == 0 {
        return 0;
    }
    let bits = 8 + 8 * len + 6 * encoders(w, mcs, nss);
    let mut n = bits.div_ceil(nd);
    if stbc && n & 1 == 1 {
        n += 1;
    }
    n
}

pub fn data_rate_mbps(w: usize, mcs: u32, nss: usize, sgi: bool) -> f64 {
    let nd = data_bits_per_sym(w, mcs, nss);
    nd as f64 / if sgi { 36.0 } else { 40.0 }
}

pub fn sym_len(w: usize, sgi: bool) -> usize {
    let n = nfft(w);
    if sgi { n + n / 8 } else { n + n / 4 }
}

// ---------------------------------------------------------------- SIG

#[derive(Clone, Debug, PartialEq)]
pub struct Sig {
    pub w: usize,
    pub pre: u8,
    pub mcs: u32,
    pub len: usize,
    pub agg: bool,
    pub nsts: usize,
    pub sgi: bool,
    pub id: u32,
    pub ul: bool,
    pub stbc: bool,
    pub ldpc: bool,
    pub ldpc_extra: bool,
    pub smoothing: bool,
    pub travel_pilots: bool,
    pub ndp: bool,
    pub beamformed: bool,
    pub resp: u32,
}

impl Default for Sig {
    fn default() -> Self {
        Sig {
            w: 0,
            pre: PRE_SHORT,
            mcs: 0,
            len: 0,
            agg: false,
            nsts: 0,
            sgi: false,
            id: 0,
            ul: false,
            stbc: false,
            ldpc: false,
            ldpc_extra: false,
            smoothing: true,
            travel_pilots: false,
            ndp: false,
            beamformed: false,
            resp: 0,
        }
    }
}

impl Sig {
    pub fn nss(&self) -> usize {
        if self.stbc {
            self.nsts.div_ceil(2)
        } else {
            self.nsts + 1
        }
    }
}

fn put_bits(v: &mut [u8], at: usize, x: u32, n: usize) {
    for i in 0..n {
        v[at + i] = (x >> i & 1) as u8;
    }
}
fn get_bits(v: &[u8], at: usize, n: usize) -> u32 {
    (0..n).fold(0, |a, i| a | u32::from(v[at + i] & 1) << i)
}

/// Long training fields for Nsts space-time streams: 1, 2, 4, 4.
pub fn ltf_count(nsts: usize) -> usize {
    match nsts {
        0 => 1,
        1 => 2,
        _ => 4,
    }
}

/// Full-GI symbols between the SIG field and the data.
pub fn extra_syms(pre: u8, nsts: usize) -> usize {
    if pre == PRE_LONG {
        2 + ltf_count(nsts)
    } else {
        ltf_count(nsts) - 1
    }
}

/// SIG bits with CRC-4 and tail.
pub fn sig_bits(s: &Sig) -> Vec<u8> {
    let wi = info(s.w);
    let mut b = vec![0u8; wi.sig_info_bits];
    let f = |x: bool| u32::from(x);
    if s.w == W1 {
        put_bits(&mut b, 0, s.nsts as u32, 2);
        put_bits(&mut b, 2, f(s.sgi), 1);
        put_bits(&mut b, 3, f(s.ldpc), 1);
        put_bits(&mut b, 4, f(s.ldpc_extra), 1);
        put_bits(&mut b, 5, f(s.stbc), 1);
        put_bits(&mut b, 6, 1, 1);
        put_bits(&mut b, 7, s.mcs, 4);
        put_bits(&mut b, 11, f(s.agg), 1);
        put_bits(&mut b, 12, s.len as u32, 9);
        put_bits(&mut b, 21, s.resp, 2);
        put_bits(&mut b, 23, f(s.smoothing), 1);
        put_bits(&mut b, 24, f(s.travel_pilots), 1);
        put_bits(&mut b, 25, f(s.ndp), 1);
    } else {
        put_bits(&mut b, 0, f(s.pre != PRE_LONG), 1);
        put_bits(&mut b, 1, f(s.stbc), 1);
        put_bits(&mut b, 2, f(s.ul), 1);
        put_bits(&mut b, 3, (s.w - 1) as u32, 2);
        put_bits(&mut b, 5, s.nsts as u32, 2);
        put_bits(&mut b, 7, s.id, 9);
        put_bits(&mut b, 16, f(s.sgi), 1);
        put_bits(&mut b, 17, f(s.ldpc), 1);
        put_bits(&mut b, 18, f(s.ldpc_extra), 1);
        put_bits(&mut b, 19, s.mcs, 4);
        put_bits(&mut b, 23, f(s.smoothing), 1);
        put_bits(&mut b, 24, f(s.agg), 1);
        put_bits(&mut b, 25, s.len as u32, 9);
        put_bits(&mut b, 34, s.resp, 2);
        put_bits(&mut b, 36, f(s.travel_pilots), 1);
        put_bits(&mut b, 37, f(s.ndp), 1);
        put_bits(&mut b, 38, f(s.beamformed), 1);
        put_bits(&mut b, 39, 7, 3);
    }
    let info_len = if s.w == W1 { 26 } else { 42 };
    let c = crc4(&b[..info_len]);
    for i in 0..4 {
        b[info_len + i] = c >> (3 - i) & 1;
    }
    b
}

/// Reads a decoded SIG field; None when the CRC, tail, bandwidth field or MCS / stream check fails.
pub fn parse_sig(bits: &[u8], w: usize, pre: u8) -> Option<Sig> {
    let wi = info(w);
    if bits.len() < wi.sig_info_bits {
        return None;
    }
    let info_len = if w == W1 { 26 } else { 42 };
    let c = crc4(&bits[..info_len]);
    let r = (0..4).fold(0u8, |a, i| a << 1 | (bits[info_len + i] & 1));
    if r != c
        || bits[info_len + 4..wi.sig_info_bits]
            .iter()
            .any(|b| b & 1 != 0)
    {
        return None;
    }
    let mut s = Sig {
        w,
        ..Sig::default()
    };
    let g = |a, n| get_bits(bits, a, n);
    if w == W1 {
        s.pre = PRE_1M;
        s.nsts = g(0, 2) as usize;
        s.sgi = g(2, 1) != 0;
        s.ldpc = g(3, 1) != 0;
        s.ldpc_extra = g(4, 1) != 0;
        s.stbc = g(5, 1) != 0;
        s.mcs = g(7, 4);
        s.agg = g(11, 1) != 0;
        s.len = g(12, 9) as usize;
        s.resp = g(21, 2);
        s.smoothing = g(23, 1) != 0;
        s.travel_pilots = g(24, 1) != 0;
        s.ndp = g(25, 1) != 0;
        if g(6, 1) == 0 {
            return None;
        }
    } else {
        s.pre = if pre == PRE_LONG { PRE_LONG } else { PRE_SHORT };
        s.stbc = g(1, 1) != 0;
        s.ul = g(2, 1) != 0;
        if g(3, 2) as usize != w - 1 {
            return None;
        }
        s.nsts = g(5, 2) as usize;
        s.id = g(7, 9);
        s.sgi = g(16, 1) != 0;
        s.ldpc = g(17, 1) != 0;
        s.ldpc_extra = g(18, 1) != 0;
        s.mcs = g(19, 4);
        s.smoothing = g(23, 1) != 0;
        s.agg = g(24, 1) != 0;
        s.len = g(25, 9) as usize;
        s.resp = g(34, 2);
        s.travel_pilots = g(36, 1) != 0;
        s.ndp = g(37, 1) != 0;
        s.beamformed = g(38, 1) != 0;
        if g(39, 3) != 7 || (s.pre == PRE_LONG && g(0, 1) != 0) {
            return None;
        }
    }
    if s.stbc && s.nsts & 1 == 0 {
        return None;
    }
    if s.mcs > 10 || (!s.ndp && !mcs_valid(w, s.mcs, s.nss())) {
        return None;
    }
    Some(s)
}

#[cfg(test)]
mod tests;
