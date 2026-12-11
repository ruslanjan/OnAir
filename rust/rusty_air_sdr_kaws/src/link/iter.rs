// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Iterative demapping and decoding (bit-interleaved coded modulation with iterative decoding): the decoder's extrinsic information is fed back as a priori
//! information of the symbol bits. Orthogonal signalling loses a lot when the symbol is reduced to independent bit LLRs; the feedback recovers most of it.

use super::{permutation, Segment};
use crate::chirp::{Modem, Weave};
use crate::cplx::C;
use crate::ldpc;
use crate::mathf;
use crate::profile::{Kind, Profile};
use alloc::vec;
use alloc::vec::Vec;

/// Per-symbol log-likelihoods ln I0(2 sqrt(gamma) z) of every bin (summed over the repetitions): nsym vectors of M values.
pub fn chirp_loglik(p: &Profile, rx: &[C], segs: &[Segment], design_snr_db: f64, pdp: &[f32]) -> Vec<Vec<f32>> {
    let (sf, guard) = match p.kind {
        Kind::Chirp { sf, guard } => (sf, guard),
        _ => return Vec::new(),
    };
    let md = Modem::new(sf, guard);
    let m = md.m;
    let nsym = p.block_symbols();
    let mut dirs: Vec<i32> = Vec::new();
    let mut energies: Vec<Vec<f32>> = Vec::with_capacity(nsym * p.reps);
    let mut w = Weave::new();
    let mut bins = Vec::new();
    let mut zero = vec![C::ZERO; m];
    let mut med_sum = 0f64;
    let mut med_n = 0usize;
    for seg in segs {
        for s in 0..seg.nsym {
            let a = seg.start + s * (m + guard) + guard;
            let dir = w.next_dir();
            dirs.push(dir);
            let chunk: &[C] = if a + m <= rx.len() {
                &rx[a..a + m]
            } else {
                zero.iter_mut().for_each(|c| *c = C::ZERO);
                let lo = a.min(rx.len());
                let avail = rx.len() - lo;
                zero[..avail.min(m)].copy_from_slice(&rx[lo..lo + avail.min(m)]);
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
    let mut out = vec![vec![0f32; m]; nsym];
    for s in 0..nsym {
        for r in 0..p.reps {
            let idx = r * nsym + s;
            if idx >= energies.len() {
                continue;
            }
            let dir = dirs[idx];
            let wsum: f32 = if pdp.is_empty() { 1.0 } else { pdp.iter().sum() };
            for b in 0..m {
                let mut e = 0f64;
                if pdp.is_empty() {
                    e = energies[idx][b] as f64;
                } else {
                    for (i, w) in pdp.iter().enumerate() {
                        if *w == 0.0 {
                            continue;
                        }
                        let d = i as i64 - crate::lattice::PDP_EL as i64;
                        let src = (b as i64 - dir as i64 * d).rem_euclid(m as i64) as usize;
                        e += (*w * energies[idx][src]) as f64;
                    }
                    e /= wsum as f64;
                }
                let z = mathf::sqrt(e / noise_bin);
                out[s][b] += mathf::ln_i0(k * z) as f32;
            }
        }
    }
    out
}

/// Iterative demapper and LDPC decoder. `outer` rounds of (demap with priors, decode `inner` iterations). Returns (info bits, iterations or -1).
pub fn decode_chirp_iter(p: &Profile, ll: &[Vec<f32>], outer: usize, inner: i32) -> Option<(Vec<u8>, i32)> {
    let sf = match p.kind {
        Kind::Chirp { sf, .. } => sf,
        _ => return None,
    };
    let code = ldpc::profile_code(p.id)?;
    let nsym = p.block_symbols();
    let m = 1usize << sf;
    let gi: Vec<u32> = (0..m as u32).map(crate::chirp::gray_inv).collect();
    let perm = permutation(p.n);
    let tot = nsym * sf;
    let mut la = vec![0f32; tot]; // a priori, transmitted order (padded positions are known zeros)
    for i in p.n..tot {
        la[i] = 25.0;
    }
    let mut ext = vec![0f32; tot];
    let mut scratch = Vec::new();
    let mut info = vec![0u8; p.k];
    let mut cw_in = vec![0f32; p.n];
    let mut post = vec![0f32; p.n];
    let mut last_it = -1;
    for round in 0..outer.max(1) {
        for s in 0..nsym {
            let mut o = [0f32; 16];
            crate::chirp::bin_llrs_prior(&ll[s], sf, &gi, &la[s * sf..(s + 1) * sf], &mut o[..sf], &mut scratch);
            ext[s * sf..(s + 1) * sf].copy_from_slice(&o[..sf]);
        }
        for i in 0..p.n {
            cw_in[perm[i] as usize] = ext[i].clamp(-30.0, 30.0);
        }
        let it = code.decode_post(&cw_in, inner, &mut info, Some(&mut post));
        last_it = it;
        if it >= 0 {
            return Some((info, it));
        }
        if round + 1 == outer.max(1) {
            break;
        }
        // extrinsic of the decoder -> a priori of the demapper
        for i in 0..p.n {
            let e = post[perm[i] as usize] - cw_in[perm[i] as usize];
            la[i] = e.clamp(-25.0, 25.0);
        }
    }
    Some((info, last_it))
}

/// Outer (demap/decode) rounds and inner LDPC iterations per round of the chirp receiver.
pub const OUTER_ITER: usize = 6;
pub const INNER_ITER: i32 = 12;

/// Decode with the posterior LLRs returned in transmitted order.
pub fn decode_block_post(p: &Profile, llr: &[f32], inner: i32) -> Option<(Vec<u8>, i32, Vec<f32>)> {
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
    let mut post = vec![0f32; p.n];
    let it = code.decode_post(&cw, inner, &mut info, Some(&mut post));
    let tx: Vec<f32> = (0..p.n).map(|i| post[perm[i] as usize]).collect();
    Some((info, it, tx))
}

/// OFDM receiver for one block with decision-directed channel estimation rounds. `rx` starts at the block's first sample.
pub fn decode_ofdm_iter(p: &Profile, rx: &[C], noise_power: f32, rounds: usize) -> Option<(Vec<u8>, i32)> {
    let eq = crate::ofdm::Eq::new(p, rx, noise_power);
    let mut h = eq.pilot_h();
    let mut last = None;
    for r in 0..rounds.max(1) {
        let mut llr = eq.llrs(&h);
        llr.truncate(p.n);
        let (info, it, post) = decode_block_post(p, &llr, 30)?;
        if it >= 0 {
            return Some((info, it));
        }
        last = Some((info, it));
        if r + 1 < rounds {
            let mut pp = post;
            // pad to the number of data bits per block (n may be shorter than the carriers carry)
            pp.resize(eq.nsym * crate::ofdm::NDATA * eq.bps, 0.0);
            h = eq.refine(&pp, &h);
        }
    }
    last
}

pub const OFDM_ROUNDS: usize = 8;
