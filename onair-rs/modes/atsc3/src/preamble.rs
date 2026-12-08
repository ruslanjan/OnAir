// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC 3.0 Preamble (A/322 7.2.5): L1-Basic in the first symbol, L1-Detail interleaved over all Preamble symbols, the
//! leftover cells after it belong to the first subframe. After `core/src/atsc3/atsc3_preamble.cpp`.

use crate::bootstrap::Bootstrap;
use crate::l1::*;
use crate::ofdm::*;
use crate::util::{C32, Noise, c32};

fn creduced(symbol: usize, l1: &L1Basic) -> usize {
    if symbol == 0 {
        4
    } else {
        l1.preamble_reduced_carriers as usize
    }
}

/// The Preamble's samples. Sets l1_detail_size_bytes and l1_detail_total_cells in `l1`. `payload` fills the cells
/// after L1-Detail in the last symbol (the rest is filler); returns the samples and the number of those cells.
pub fn build_preamble(
    bs: &Bootstrap,
    l1: &mut L1Basic,
    detail: &L1Detail,
    payload: &[C32],
) -> Option<(Vec<C32>, usize)> {
    let pp = preamble_params(bs.preamble_structure)?;
    let mode = l1.l1_detail_fec_type as usize + 1;
    let size = l1_detail_size_bytes(l1, detail);
    l1.l1_detail_size_bytes = size as u32;
    let bits = pack_l1_detail(l1, detail, size);
    let dc = encode_l1_detail(&bits, mode)?;
    l1.l1_detail_total_cells = dc.len() as u32;
    let basic = encode_l1_basic(l1, pp.l1_basic_mode)?;
    let np = l1.preamble_num_symbols as usize + 1;
    // L1-Detail block interleaver across the symbols: y[i Lr + j] = x[j np + i]
    let lr = dc.len() / np;
    let mut inter = dc.clone();
    for i in 0..np {
        for j in 0..lr {
            inter[i * lr + j] = dc[j * np + i];
        }
    }
    let mut rng = Noise::new(1);
    let mut out = Vec::new();
    let mut pos = 0;
    let mut leftover = 0;
    let s2 = std::f32::consts::FRAC_1_SQRT_2;
    for s in 0..np {
        let nd = preamble_data_carriers(&pp, creduced(s, l1));
        let mut cells = Vec::with_capacity(nd);
        if s == 0 {
            cells.extend_from_slice(&basic);
        }
        while cells.len() < nd && pos < inter.len() {
            cells.push(inter[pos]);
            pos += 1;
        }
        if cells.len() > nd {
            return None;
        }
        if s + 1 == np {
            leftover = nd - cells.len();
        }
        let mut pi = 0;
        while cells.len() < nd {
            if s + 1 == np && pi < payload.len() {
                cells.push(payload[pi]);
                pi += 1;
            } else {
                let a = rng.next_u64();
                cells.push(c32(
                    if a & 1 != 0 { -s2 } else { s2 },
                    if a & 2 != 0 { -s2 } else { s2 },
                ));
            }
        }
        out.extend(modulate_preamble_symbol(&pp, creduced(s, l1), s, &cells));
    }
    if pos < inter.len() {
        return None;
    }
    Some((out, leftover))
}

/// Cells after L1-Detail in the last Preamble symbol (None when the signalling does not fit).
pub fn preamble_leftover_cells(bs: &Bootstrap, l1: &L1Basic) -> Option<usize> {
    let pp = preamble_params(bs.preamble_structure)?;
    let total: usize = (0..=l1.preamble_num_symbols as usize)
        .map(|s| preamble_data_carriers(&pp, creduced(s, l1)))
        .sum();
    total.checked_sub(l1_basic_cells(pp.l1_basic_mode) + l1.l1_detail_total_cells as usize)
}

/// What the Preamble said.
#[derive(Clone, Debug, Default)]
pub struct PreambleResult {
    pub basic: Option<L1Basic>,
    pub detail: Option<L1Detail>,
    pub noise: f32,
    pub num_symbols: usize,
    /// Length of the Preamble in samples.
    pub samples: usize,
    /// The cells after L1-Detail (first cells of the first subframe).
    pub leftover: Vec<C32>,
    pub leftover_noise: f32,
}

/// `x` starts at the first Preamble symbol (frame rate, after the bootstrap).
pub fn decode_preamble(x: &[C32], bs: &Bootstrap) -> PreambleResult {
    let mut r = PreambleResult::default();
    let Some(pp) = preamble_params(bs.preamble_structure) else {
        return r;
    };
    let sym_len = pp.fft_size + pp.guard;
    if x.len() < sym_len {
        return r;
    }
    let Some(s0) = demodulate_preamble_symbol(&pp, 4, 0, &x[..sym_len]) else {
        return r;
    };
    r.noise = s0.noise;
    let nb = l1_basic_cells(pp.l1_basic_mode);
    if s0.cells.len() < nb {
        return r;
    }
    let noise = s0.noise.max(0.02);
    let Some(l1) = decode_l1_basic(&s0.cells[..nb], noise, pp.l1_basic_mode, &s0.weights[..nb])
    else {
        return r;
    };
    let np = l1.preamble_num_symbols as usize + 1;
    r.num_symbols = np;
    r.samples = sym_len * np;
    r.basic = Some(l1.clone());
    if x.len() < r.samples {
        return r;
    }
    let mut free: Vec<C32> = s0.cells[nb..].to_vec();
    let mut free_w: Vec<f32> = s0.weights[nb..].to_vec();
    for s in 1..np {
        let Some(sy) = demodulate_preamble_symbol(
            &pp,
            creduced(s, &l1),
            s,
            &x[s * sym_len..(s + 1) * sym_len],
        ) else {
            return r;
        };
        free.extend(sy.cells);
        free_w.extend(sy.weights);
    }
    let total = l1.l1_detail_total_cells as usize;
    if total == 0 || total > free.len() {
        return r;
    }
    let lr = total / np;
    let mut d = free[..total].to_vec();
    let mut dw = free_w[..total].to_vec();
    for i in 0..np {
        for j in 0..lr {
            d[j * np + i] = free[i * lr + j];
            dw[j * np + i] = free_w[i * lr + j];
        }
    }
    r.leftover = free[total..].to_vec();
    r.leftover_noise = noise;
    let mode = l1.l1_detail_fec_type as usize + 1;
    let need = l1_detail_cells(l1.l1_detail_size_bytes as usize, mode);
    if need == 0 || need > total {
        return r;
    }
    let Some(bits) = decode_l1_detail(
        &d[..need],
        noise,
        mode,
        l1.l1_detail_size_bytes as usize,
        &dw[..need],
    ) else {
        return r;
    };
    r.detail = unpack_l1_detail(&l1, &bits);
    r
}
