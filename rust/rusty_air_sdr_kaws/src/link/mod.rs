// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Block level link: LDPC coding, the whole-block bit interleaver, chirp symbol mapping (Gray), modulation of a data section and the soft demodulator
//! for the chirp profiles P0-P4. The OFDM profiles are in `ofdm`; the burst assembly with the lattice units is in `burst`,
//! the iterative decoder in `iter` and the multipath receiver in `multipath`.
use crate::chirp::{bin_llrs, gray, Modem, Weave};
use crate::cplx::C;
use crate::ldpc;
use crate::mathf;
use crate::profile::{Kind, Profile};
use crate::rng::Rng;
use alloc::vec;
use alloc::vec::Vec;

mod burst;
mod iter;
mod multipath;

pub use burst::{advance, build_burst, derotate, detect_threshold, front_units, layout, rx_burst, Layout, RxResult};
pub use iter::{chirp_loglik, decode_block_post, decode_chirp_iter, decode_ofdm_iter, INNER_ITER, OFDM_ROUNDS, OUTER_ITER};
pub use multipath::{chirp_energies, combine_ll, decode_chirp_em, ChirpRx, MODE};

/// The bit interleaver permutation of a block of n bits: Fisher-Yates driven by the xorshift64 generator seeded with 0x4B415753_0000 + n.
pub fn permutation(n: usize) -> Vec<u32> {
    let mut p: Vec<u32> = (0..n as u32).collect();
    let mut r = Rng::new(0x4B41_5753_0000 + n as u64);
    for i in (1..n).rev() {
        let j = r.below(i as u32 + 1) as usize;
        p.swap(i, j);
    }
    p
}

/// Encode k information bits (one per byte) with the profile's LDPC code and interleave: returns the n transmitted bits.
pub fn encode_block(p: &Profile, info: &[u8]) -> Option<Vec<u8>> {
    let code = ldpc::profile_code(p.id)?;
    if info.len() != p.k {
        rusty_air_sdr_common::diag_debug!(
            227956,
            "A KAWS block was given {} information bits but the profile needs {}, so it was not encoded.",
            info.len(),
            p.k
        );
        return None;
    }
    let mut cw = vec![0u8; p.n];
    if !code.encode(info, &mut cw) {
        return None;
    }
    let perm = permutation(p.n);
    Some((0..p.n).map(|i| cw[perm[i] as usize]).collect())
}

/// Deinterleave LLRs (received order -> codeword order) and decode. Returns (info bits, iterations or -1).
pub fn decode_block(p: &Profile, llr: &[f32]) -> Option<(Vec<u8>, i32)> {
    let code = ldpc::profile_code(p.id)?;
    if llr.len() != p.n {
        return None;
    }
    let perm = permutation(p.n);
    let mut cw = vec![0f32; p.n];
    for i in 0..p.n {
        cw[perm[i] as usize] = llr[i];
    }
    let mut info = vec![0u8; p.k];
    let it = code.decode(&cw, 60, &mut info);
    Some((info, it))
}

/// Chirp symbol values of a coded block: sf bits per symbol (first bit = most significant), Gray mapped; the last symbol is padded with zero bits.
pub fn chirp_values(p: &Profile, coded: &[u8]) -> Vec<usize> {
    let sf = match p.kind {
        Kind::Chirp { sf, .. } => sf,
        _ => return Vec::new(),
    };
    let nsym = p.n.div_ceil(sf);
    (0..nsym)
        .map(|s| {
            let mut b = 0u32;
            for j in 0..sf {
                let bit = if s * sf + j < coded.len() { coded[s * sf + j] & 1 } else { 0 };
                b = (b << 1) | bit as u32;
            }
            gray(b) as usize
        })
        .collect()
}

/// Modulate symbol values (rep times, the weave continuing across the repetitions) into one contiguous data section.
pub fn modulate_chirp(p: &Profile, vals: &[usize]) -> Vec<C> {
    let (sf, guard) = match p.kind {
        Kind::Chirp { sf, guard } => (sf, guard),
        _ => return Vec::new(),
    };
    let md = Modem::new(sf, guard);
    let mut w = Weave::new();
    let mut out = Vec::with_capacity(vals.len() * p.reps * (md.m + guard));
    for _ in 0..p.reps {
        for &v in vals {
            md.symbol(v, w.next_dir(), &mut out);
        }
    }
    out
}

/// A run of data symbols that is contiguous in the received stream: first sample of its first symbol (guard included) and the symbol count.
#[derive(Clone, Copy, Debug)]
pub struct Segment {
    pub start: usize,
    pub nsym: usize,
}

/// Soft demodulator for P0-P4. `rx` is aligned (frequency already removed); the segments list where the transmitted symbols (reps x nsym, in order) are.
/// `design_snr_db` shapes the log-likelihood (Rician); returns n LLRs in transmitted (interleaved) order. The noise level is taken from the median bin energy
/// of every symbol (averaged over the block), so nothing else is needed.
pub fn demod_chirp(p: &Profile, rx: &[C], segs: &[Segment], design_snr_db: f64) -> Vec<f32> {
    let (sf, guard) = match p.kind {
        Kind::Chirp { sf, guard } => (sf, guard),
        _ => return Vec::new(),
    };
    let md = Modem::new(sf, guard);
    let m = md.m;
    let nsym = p.block_symbols();
    let total = nsym * p.reps;
    // bin energies of every symbol
    let mut energies: Vec<Vec<f32>> = Vec::with_capacity(total);
    let mut w = Weave::new();
    let mut bins = Vec::new();
    let mut zero = vec![C::ZERO; m];
    let mut med_sum = 0f64;
    let mut med_n = 0usize;
    for seg in segs {
        for s in 0..seg.nsym {
            let a = seg.start + s * (m + guard) + guard;
            let dir = w.next_dir();
            let chunk: &[C] = if a + m <= rx.len() {
                &rx[a..a + m]
            } else {
                zero.iter_mut().for_each(|c| *c = C::ZERO);
                let avail = rx.len().saturating_sub(a);
                zero[..avail.min(m)].copy_from_slice(&rx[a.min(rx.len())..a.min(rx.len()) + avail.min(m)]);
                &zero
            };
            md.dechirp(chunk, dir, &mut bins);
            let e: Vec<f32> = bins.iter().map(|b| b.norm_sqr()).collect();
            let mut sorted = e.clone();
            sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(core::cmp::Ordering::Equal));
            med_sum += sorted[m / 2] as f64 / core::f64::consts::LN_2;
            med_n += 1;
            energies.push(e);
        }
    }
    let noise_bin = (med_sum / med_n.max(1) as f64).max(1e-30);
    let gamma = m as f64 * mathf::pow10(design_snr_db / 10.0);
    let k = 2.0 * mathf::sqrt(gamma);
    let mut llr = vec![0f32; nsym * sf];
    let mut wv = vec![0f64; m];
    let mut tmp = vec![0f32; sf];
    for s in 0..nsym {
        wv.iter_mut().for_each(|v| *v = 0.0);
        for r in 0..p.reps {
            let idx = r * nsym + s;
            if idx >= energies.len() {
                continue;
            }
            for b in 0..m {
                let z = mathf::sqrt(energies[idx][b] as f64 / noise_bin);
                wv[b] += mathf::ln_i0(k * z);
            }
        }
        bin_llrs(&wv, sf, &mut tmp);
        llr[s * sf..(s + 1) * sf].copy_from_slice(&tmp);
    }
    llr.truncate(p.n);
    llr
}

/// Contiguous layout of a data-only section (no midambles): one segment.
pub fn plain_segments(p: &Profile) -> Vec<Segment> {
    vec![Segment { start: 0, nsym: p.block_symbols() * p.reps }]
}
