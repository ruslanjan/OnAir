// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC 3.0 subframe symbols (A/322 7.2.4, 7.2.6, 7.3 and 8.1): data symbols with scattered pilots, subframe boundary
//! symbols, continual and edge pilots, null cells, frequency interleaving; the modulator and the demodulator with the
//! channel estimate (interpolated, then from the pilot combs of the symbol and its neighbours with the noise taps
//! dropped) and the channel state of each cell. After `core/src/atsc3/atsc3_subframe.cpp` and `atsc3_cellmux.cpp`.

use crate::ofdm::*;
use crate::util::{C32, bb_scramble_sequence, c32};

const FADE_ERASE: f32 = 0.1;
const DX: [usize; 16] = [3, 3, 4, 4, 6, 6, 8, 8, 12, 12, 16, 16, 24, 24, 32, 32];
const DY: [usize; 16] = [2, 4, 2, 4, 2, 4, 2, 4, 2, 4, 2, 4, 2, 4, 2, 4];
const BOOST_DB: [[f64; 5]; 16] = [
    [0.0, 0.0, 1.4, 2.2, 2.9],
    [0.0, 1.4, 2.9, 3.8, 4.4],
    [0.0, 0.6, 2.1, 3.0, 3.6],
    [0.0, 2.1, 3.6, 4.4, 5.1],
    [0.0, 1.6, 3.1, 4.0, 4.6],
    [0.0, 3.0, 4.5, 5.4, 6.0],
    [0.0, 2.2, 3.8, 4.6, 5.3],
    [0.0, 3.6, 5.1, 6.0, 6.6],
    [0.0, 3.2, 4.7, 5.6, 6.2],
    [0.0, 4.5, 6.0, 6.9, 7.5],
    [0.0, 3.8, 5.3, 6.2, 6.8],
    [0.0, 5.2, 6.7, 7.6, 8.2],
    [0.0, 4.7, 6.2, 7.1, 7.7],
    [0.0, 6.1, 7.6, 8.5, 9.1],
    [0.0, 5.4, 6.9, 7.7, 8.4],
    [0.0, 6.7, 8.2, 9.1, 9.7],
];

/// Parameters of one subframe.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SubframeParams {
    pub fft_size: usize,
    pub cred: usize,
    pub guard: usize,
    /// L1D_scattered_pilot_pattern 0 (SP3_2) .. 15 (SP32_4).
    pub sp_pattern: usize,
    pub sp_boost: usize,
    pub freq_interleaver: bool,
    pub sbs_first: bool,
    pub sbs_last: bool,
    pub num_symbols: usize,
    pub sbs_null_cells: usize,
    /// Symbols before the subframe that count for the interleaver (the Preamble in the first subframe).
    pub fi_offset: usize,
}

impl Default for SubframeParams {
    fn default() -> Self {
        SubframeParams {
            fft_size: 8192,
            cred: 0,
            guard: 192,
            sp_pattern: 0,
            sp_boost: 0,
            freq_interleaver: true,
            sbs_first: false,
            sbs_last: false,
            num_symbols: 8,
            sbs_null_cells: 0,
            fi_offset: 0,
        }
    }
}

pub fn sp_dx(p: usize) -> usize {
    DX[p & 15]
}
pub fn sp_dy(p: usize) -> usize {
    DY[p & 15]
}
pub fn sp_amplitude(s: &SubframeParams) -> f64 {
    10f64.powf(BOOST_DB[s.sp_pattern & 15][s.sp_boost.min(4)] / 20.0)
}
/// Table 9.11: L1D_guard_interval -> samples (0 reserved).
pub fn guard_from_code(c: u32) -> usize {
    const G: [usize; 16] = [
        0, 192, 384, 512, 768, 1024, 1536, 2048, 2432, 3072, 3648, 4096, 4864, 0, 0, 0,
    ];
    G[(c & 15) as usize]
}
pub fn fft_from_code(c: u32) -> usize {
    match c {
        0 => 8192,
        1 => 16384,
        2 => 32768,
        _ => 0,
    }
}

pub fn is_boundary(s: &SubframeParams, l: usize) -> bool {
    (l == 0 && s.sbs_first) || (l + 1 == s.num_symbols && s.sbs_last)
}

fn additional_cps(s: &SubframeParams) -> Vec<usize> {
    // Table D.1.4 (entries in parentheses: not for odd Cred_coeff) and D.1.5
    let odd = s.cred & 1 == 1;
    let v: Vec<(usize, bool)> = match (s.sp_pattern, s.fft_size) {
        (0, 8192) => vec![(1731, false)],
        (0, 16384) => vec![(3471, false)],
        (0, _) => vec![(6939, false)],
        (1, 8192) => vec![(1731, false), (2886, false), (5733, false)],
        (1, 16384) => vec![(3471, false), (5778, false), (11469, false)],
        (2, 8192) => vec![(1732, false)],
        (2, 16384) => vec![(3460, false)],
        (3, 8192) => vec![(1732, false), (2888, false), (5724, false)],
        (3, 16384) => vec![(3460, false), (5768, false), (11452, false)],
        (4, 8192) => vec![(1734, false)],
        (4, 16384) => vec![(3462, false)],
        (4, _) => vec![(6942, false)],
        (5, 8192) => vec![(1734, false), (2892, false), (5730, false)],
        (5, 16384) => vec![(3462, false), (5772, false), (11466, false)],
        (6, 8192) => vec![(1736, false)],
        (6, 16384) => vec![(3464, false)],
        (6, _) => vec![(6920, false)],
        (7, 8192) => vec![(1736, false), (2896, false), (5720, false)],
        (7, 16384) => vec![(3464, false), (5776, false), (11448, false)],
        (8, 8192) => vec![(1740, false)],
        (8, 16384) => vec![(3468, false)],
        (8, _) => vec![(6924, false)],
        (9, 8192) => vec![(1740, false), (2904, false), (5748, false)],
        (9, 16384) => vec![(3468, false), (5784, false), (11460, false)],
        (10, 8192) => vec![(1744, false)],
        (10, 16384) => vec![(3472, false)],
        (10, _) => vec![(6928, false)],
        (11, 8192) => vec![(1744, false), (2912, true), (5744, true)],
        (11, 16384) => vec![(3472, false), (5792, false), (11440, false)],
        (12, 16384) => vec![(3480, false)],
        (12, 32768) => vec![(6936, false)],
        (13, 16384) => vec![(3480, false), (5808, false), (11496, false)],
        (14, 8192) => vec![(1696, true)],
        (14, 16384) => vec![(3488, false)],
        (14, _) => vec![(6944, false)],
        (15, 16384) => vec![(3488, false), (5824, true), (11488, true)],
        _ => vec![],
    };
    let mut out: Vec<usize> = v
        .into_iter()
        .filter(|e| !(e.1 && odd))
        .map(|e| e.0)
        .collect();
    if s.fft_size == 8192 && s.sp_pattern == 15 {
        out = match s.cred {
            0 | 3 | 4 => vec![1696, 2880, 5728],
            1 => vec![],
            _ => vec![1696, 2880],
        };
    }
    out
}

/// 0 data, 1 scattered or boundary pilot, 2 common continual pilot, 3 additional continual pilot, 4 edge pilot.
pub fn carrier_kinds(s: &SubframeParams, l: usize) -> Vec<u8> {
    let noc = num_carriers(s.fft_size, s.cred);
    let mut kind = vec![0u8; noc];
    let (dx, dy) = (sp_dx(s.sp_pattern), sp_dy(s.sp_pattern));
    if is_boundary(s, l) {
        for k in (0..noc).step_by(dx) {
            kind[k] = 1;
        }
    } else {
        let (ph, per) = (dx * (l % dy), dx * dy);
        for k in (ph..noc).step_by(per) {
            kind[k] = 1;
        }
    }
    for k in continual_pilots(s.fft_size, s.cred) {
        kind[k] = 2;
    }
    if !is_boundary(s, l) {
        for k in additional_cps(s) {
            if k < noc && kind[k] == 0 {
                kind[k] = 3;
            }
        }
    }
    kind[0] = 4;
    kind[noc - 1] = 4;
    kind
}

/// Carriers that carry cells (null cells of boundary symbols included).
pub fn data_cells(s: &SubframeParams, l: usize) -> usize {
    carrier_kinds(s, l).iter().filter(|&&k| k == 0).count()
}

/// Cells for PLP data (null cells left out).
pub fn active_cells(s: &SubframeParams, l: usize) -> usize {
    let n = data_cells(s, l);
    if is_boundary(s, l) {
        n.saturating_sub(s.sbs_null_cells)
    } else {
        n
    }
}

pub fn total_cells(s: &SubframeParams, prefix: usize) -> usize {
    prefix
        + (0..s.num_symbols)
            .map(|l| active_cells(s, l))
            .sum::<usize>()
}

fn pilot_value(kd: u8, r: u8, asp: f64, acp: f64) -> f32 {
    let a = if kd == 2 { acp } else { asp };
    (2.0 * a * (0.5 - r as f64)) as f32
}

/// One symbol: `cells` are the cells of all data carriers (null cells as zeros).
pub fn modulate_symbol(s: &SubframeParams, l: usize, cells: &[C32]) -> Vec<C32> {
    let kind = carrier_kinds(s, l);
    let r = reference_sequence();
    let (asp, acp) = (sp_amplitude(s), continual_pilot_amplitude());
    let nd = kind.iter().filter(|&&k| k == 0).count();
    let inter = interleave(s.fft_size, l + s.fi_offset, cells, nd, s.freq_interleaver);
    let mut c = vec![c32(0.0, 0.0); kind.len()];
    let mut q = 0;
    for (k, &kd) in kind.iter().enumerate() {
        if kd == 0 {
            c[k] = inter[q];
            q += 1;
        } else {
            c[k] = c32(pilot_value(kd, r[k], asp, acp), 0.0);
        }
    }
    let power: f64 = c.iter().map(|v| v.norm_sqr() as f64).sum();
    let sc = (1.0 / power.sqrt()) as f32;
    for v in c.iter_mut() {
        *v *= sc;
    }
    carriers_to_time(&c, s.fft_size, s.guard)
}

/// The cells of a subframe (after the Preamble's share) to samples.
pub fn modulate_subframe(s: &SubframeParams, active: &[C32]) -> Vec<C32> {
    let mut out = Vec::new();
    let mut pos = 0;
    for l in 0..s.num_symbols {
        let nd = data_cells(s, l);
        let nulls = if is_boundary(s, l) {
            s.sbs_null_cells
        } else {
            0
        };
        let mut cells = vec![c32(0.0, 0.0); nd];
        let mut i = nulls / 2;
        while i < nd.saturating_sub(nulls - nulls / 2) && pos < active.len() {
            cells[i] = active[pos];
            pos += 1;
            i += 1;
        }
        out.extend(modulate_symbol(s, l, &cells));
    }
    out
}

/// A received symbol: its carriers, the channel estimate and the noise.
pub struct SymbolRx {
    pub y: Vec<C32>,
    pub hch: Vec<C32>,
    pub nv: f32,
}

pub fn receive_symbol(s: &SubframeParams, l: usize, x: &[C32]) -> Option<SymbolRx> {
    let noc = num_carriers(s.fft_size, s.cred);
    let kind = carrier_kinds(s, l);
    let r = reference_sequence();
    let (asp, acp) = (sp_amplitude(s), continual_pilot_amplitude());
    let n = s.fft_size;
    let y = time_to_carriers(x, n, s.guard, noc)?;
    let mid = (noc - 1) / 2;
    let near_mid = |k: usize| k.abs_diff(mid) <= 1 && noc > 64;
    let mut pk = Vec::new();
    let mut ph = Vec::new();
    for k in 0..noc {
        if kind[k] == 0 || near_mid(k) {
            continue;
        }
        pk.push(k);
        ph.push(y[k] / pilot_value(kind[k], r[k], asp, acp));
    }
    if pk.len() < 2 {
        return None;
    }
    let mut hch = interpolate(noc, &pk, &ph);
    let dx = sp_dx(s.sp_pattern);
    let (mut nv, mut nn) = (0.0f64, 0usize);
    for i in 0..pk.len() - 1 {
        if pk[i + 1] - pk[i] <= 2 * dx {
            nv += (ph[i + 1] - ph[i]).norm_sqr() as f64 / 2.0;
            nn += 1;
        }
    }
    let hm: f64 = hch.iter().map(|c| c.norm_sqr() as f64).sum::<f64>() / noc as f64;
    let nvs = if nn > 0 && hm > 0.0 {
        (nv / nn as f64 * asp * asp / hm) as f32
    } else {
        0.0
    };
    if nvs > 3e-3 {
        let dy = sp_dy(s.sp_pattern);
        let bnd = is_boundary(s, l);
        let (d, k0) = if bnd {
            (dx, 0)
        } else {
            (dx * dy, dx * (l % dy))
        };
        let mut est = vec![c32(0.0, 0.0); noc];
        let mut okp = vec![false; noc];
        for k in (k0..noc).step_by(d) {
            if (kind[k] != 1 && kind[k] != 2) || near_mid(k) {
                continue;
            }
            est[k] = y[k] / pilot_value(kind[k], r[k], asp, acp);
            okp[k] = true;
        }
        if let Some(h) = cir_denoise_channel(n, noc, d, k0, &est, &okp) {
            hch = h;
        }
    }
    Some(SymbolRx { y, hch, nv: nvs })
}

/// Symbol l's channel from the scattered pilots of its neighbours as well (a comb of spacing dx).
fn time_comb_channel(
    s: &SubframeParams,
    rx: &[SymbolRx],
    kinds: &[Vec<u8>],
    l: usize,
) -> Option<Vec<C32>> {
    let noc = num_carriers(s.fft_size, s.cred);
    let (dx, dy) = (sp_dx(s.sp_pattern), sp_dy(s.sp_pattern));
    let ll = rx.len();
    if dy < 2 || is_boundary(s, l) || ll < 2 {
        return None;
    }
    let r = reference_sequence();
    let (asp, acp) = (sp_amplitude(s), continual_pilot_amplitude());
    let mid = (noc - 1) / 2;
    let mut rot = vec![c32(1.0, 0.0); ll];
    let lo = l.saturating_sub(dy);
    let hi = (l + dy).min(ll - 1);
    for j in lo..=hi {
        if j == l {
            continue;
        }
        let mut c = (0.0f64, 0.0f64);
        for k in 0..noc {
            let v = rx[l].hch[k] * rx[j].hch[k].conj();
            c.0 += v.re as f64;
            c.1 += v.im as f64;
        }
        let m = (c.0 * c.0 + c.1 * c.1).sqrt();
        if m > 0.0 {
            rot[j] = c32((c.0 / m) as f32, (c.1 / m) as f32);
        }
    }
    let pilot = |j: usize, k: usize| -> Option<C32> {
        let kd = kinds[j][k];
        if (kd != 1 && kd != 2 && kd != 4) || (k.abs_diff(mid) <= 1 && noc > 64) {
            return None;
        }
        Some(rx[j].y[k] / pilot_value(kd, r[k], asp, acp) * rot[j])
    };
    let mut est = vec![c32(0.0, 0.0); noc];
    let mut ok = vec![false; noc];
    for k in (0..noc).step_by(dx) {
        if let Some(v) = pilot(l, k) {
            est[k] = v;
            ok[k] = true;
            continue;
        }
        let before = (lo..l).rev().find_map(|j| pilot(j, k).map(|v| (j, v)));
        let after = (l + 1..=hi).find_map(|j| pilot(j, k).map(|v| (j, v)));
        match (before, after) {
            (Some((j1, v1)), Some((j2, v2))) => {
                let t = (l - j1) as f32 / (j2 - j1) as f32;
                est[k] = v1 * (1.0 - t) + v2 * t;
                ok[k] = true;
            }
            (Some((_, v)), None) | (None, Some((_, v))) => {
                est[k] = v;
                ok[k] = true;
            }
            _ => {}
        }
    }
    cir_denoise_channel(s.fft_size, noc, dx, 0, &est, &ok)
}

/// The equalised cells of symbol l (in their original order) and their weights.
fn symbol_cells(s: &SubframeParams, l: usize, rx: &SymbolRx, kind: &[u8]) -> (Vec<C32>, Vec<f32>) {
    let noc = kind.len();
    let hm: f64 = rx.hch.iter().map(|c| c.norm_sqr() as f64).sum();
    let lim = (FADE_ERASE as f64 * hm / noc as f64) as f32;
    let inv = if hm > 0.0 {
        (noc as f64 / hm) as f32
    } else {
        0.0
    };
    let mut a = Vec::new();
    let mut aw = Vec::new();
    for k in 0..noc {
        if kind[k] != 0 {
            continue;
        }
        let p = rx.hch[k].norm_sqr();
        if p < lim || p <= 0.0 {
            a.push(c32(0.0, 0.0));
            aw.push(0.0);
        } else {
            a.push(rx.y[k] / rx.hch[k]);
            aw.push((p * inv).min(8.0));
        }
    }
    deinterleave(s.fft_size, l + s.fi_offset, &a, &aw, s.freq_interleaver)
}

/// The demodulated subframe: active cells with their noise and weight, and the noise for the SNR shown.
pub struct SubframeRx {
    pub cells: Vec<C32>,
    pub noise: Vec<f32>,
    pub weights: Vec<f32>,
    pub snr_noise: f32,
}

pub fn demodulate_subframe(s: &SubframeParams, x: &[C32]) -> Option<SubframeRx> {
    let sym = s.fft_size + s.guard;
    if x.len() < sym * s.num_symbols || s.num_symbols == 0 {
        return None;
    }
    let kinds: Vec<Vec<u8>> = (0..s.num_symbols).map(|l| carrier_kinds(s, l)).collect();
    let mut rx = Vec::with_capacity(s.num_symbols);
    for l in 0..s.num_symbols {
        rx.push(receive_symbol(s, l, &x[sym * l..sym * (l + 1)])?);
    }
    let snr_noise = rx.iter().map(|r| r.nv).sum::<f32>() / s.num_symbols as f32;
    let newh: Vec<Option<Vec<C32>>> = (0..s.num_symbols)
        .map(|l| {
            if rx[l].nv > 3e-3 {
                time_comb_channel(s, &rx, &kinds, l)
            } else {
                None
            }
        })
        .collect();
    for (l, h) in newh.into_iter().enumerate() {
        if let Some(h) = h {
            rx[l].hch = h;
        }
    }
    let mut out = SubframeRx {
        cells: Vec::new(),
        noise: Vec::new(),
        weights: Vec::new(),
        snr_noise,
    };
    for l in 0..s.num_symbols {
        let (cells, w) = symbol_cells(s, l, &rx[l], &kinds[l]);
        let nd = cells.len();
        let nulls = if is_boundary(s, l) {
            s.sbs_null_cells
        } else {
            0
        };
        let end = nd.saturating_sub(nulls - nulls / 2);
        for i in nulls / 2..end {
            out.cells.push(cells[i]);
            out.noise.push(rx[l].nv);
            out.weights.push(w[i]);
        }
    }
    Some(out)
}

// ---- PLP cells in the subframe (A/322 7.2.7)

/// Where a PLP's cells are.
#[derive(Clone, Copy, Debug, Default)]
pub struct PlpAlloc {
    pub start: usize,
    pub size: usize,
    pub dispersed: bool,
    pub num_subslices: usize,
    pub subslice_interval: usize,
}

pub fn plp_cell_index(a: &PlpAlloc, k: usize) -> usize {
    if !a.dispersed || a.num_subslices == 0 {
        return a.start + k;
    }
    let sub = a.size.div_ceil(a.num_subslices).max(1);
    a.start + (k / sub) * a.subslice_interval + k % sub
}

/// All cells of a subframe (the Preamble's share first) with the PLPs in place and dummy cells elsewhere.
pub fn multiplex(s: &SubframeParams, prefix: usize, plps: &[(PlpAlloc, Vec<C32>)]) -> Vec<C32> {
    let total = total_cells(s, prefix);
    let seq = bb_scramble_sequence(total);
    let mut all: Vec<C32> = seq
        .iter()
        .map(|&b| c32(1.0 - 2.0 * b as f32, 0.0))
        .collect();
    for (a, cells) in plps {
        for (k, &c) in cells.iter().enumerate().take(a.size) {
            let i = plp_cell_index(a, k);
            if i < total {
                all[i] = c;
            }
        }
    }
    all
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn symbols_round_trip() {
        for (sp, sbs) in [(4usize, true), (1, false), (11, true)] {
            let s = SubframeParams {
                sp_pattern: sp,
                sbs_first: sbs,
                sbs_last: sbs,
                num_symbols: 6,
                sbs_null_cells: 16,
                guard: 1024,
                fi_offset: 1,
                ..Default::default()
            };
            let n = total_cells(&s, 0);
            let cells: Vec<C32> = (0..n)
                .map(|i| {
                    c32(
                        if i % 3 == 0 { 0.7 } else { -0.7 },
                        if i % 5 < 2 { 0.7 } else { -0.7 },
                    )
                })
                .collect();
            let x = modulate_subframe(&s, &cells);
            let r = demodulate_subframe(&s, &x).expect("demod");
            assert_eq!(r.cells.len(), n);
            let err: f32 = r
                .cells
                .iter()
                .zip(&cells)
                .map(|(a, b)| (a - b).norm_sqr())
                .sum::<f32>()
                / n as f32;
            assert!(err < 1e-6, "sp {sp}: {err}");
        }
    }
}
