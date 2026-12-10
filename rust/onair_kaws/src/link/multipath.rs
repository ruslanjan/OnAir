// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Multipath: a path delayed by e chips puts its energy e bins away from the symbol's bin (rising: m - e, falling: m + e). The receiver therefore sums the
//! bin energies over the path lags with weights c_e = rho_e / (1 + rho_e) (rho_e = mean path SNR per bin, the Rayleigh-fading square-law weights). The lags are
//! first taken from the lattice correlation (a snapshot of a few seconds) and then re-estimated from the decoder's symbol posteriors (EM) in every round.

use super::{permutation, Segment};
use crate::chirp::{Modem, Weave};
use crate::cplx::C;
use crate::ldpc;
use crate::mathf;
use crate::profile::{Kind, Profile};
use alloc::vec;
use alloc::vec::Vec;

/// Bin energies of all transmitted symbols (repetitions included, in transmission order), normalised so that noise-only bins have mean 1.
pub struct ChirpRx {
    pub sf: usize,
    pub m: usize,
    pub nsym: usize,
    pub reps: usize,
    pub e: Vec<Vec<f32>>,
    pub dirs: Vec<i32>,
}

pub fn chirp_energies(p: &Profile, rx: &[C], segs: &[Segment]) -> Option<ChirpRx> {
    let (sf, guard) = match p.kind {
        Kind::Chirp { sf, guard } => (sf, guard),
        _ => return None,
    };
    let md = Modem::new(sf, guard);
    let m = md.m;
    let mut e: Vec<Vec<f32>> = Vec::new();
    let mut dirs = Vec::new();
    let mut w = Weave::new();
    let mut bins = Vec::new();
    let mut zero = vec![C::ZERO; m];
    let mut med_sum = 0f64;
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
            let v: Vec<f32> = bins.iter().map(|b| b.norm_sqr()).collect();
            let mut sorted = v.clone();
            sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(core::cmp::Ordering::Equal));
            med_sum += sorted[m / 2] as f64 / core::f64::consts::LN_2;
            e.push(v);
        }
    }
    let noise_bin = (med_sum / e.len().max(1) as f64).max(1e-30) as f32;
    for v in e.iter_mut() {
        for x in v.iter_mut() {
            *x /= noise_bin;
        }
    }
    let nsym = p.block_symbols();
    if e.len() != nsym * p.reps {
        return None;
    }
    Some(ChirpRx { sf, m, nsym, reps: p.reps, e, dirs })
}

fn tap_lag(i: usize) -> i64 {
    i as i64 - crate::lattice::PDP_EL as i64
}

/// Log-likelihoods of every bin of every block symbol with the lag weights `c` (index e + PDP_EL; empty = a single path at lag 0).
pub fn combine_ll(c: &ChirpRx, taps: &[f32], design_snr_db: f64) -> Vec<Vec<f32>> {
    let m = c.m;
    let gamma = m as f64 * mathf::pow10(design_snr_db / 10.0);
    let k = 2.0 * mathf::sqrt(gamma);
    let lim = (m as i64 / 8).max(2); // a lag window wider than an eighth of the alphabet would blur neighbouring symbol values
    let active: Vec<(i64, f32)> = if taps.is_empty() {
        vec![(0, 1.0)]
    } else {
        taps.iter().enumerate().filter(|(i, w)| **w > 0.0 && tap_lag(*i).abs() <= lim).map(|(i, w)| (tap_lag(i), *w)).collect()
    };
    let wsum: f32 = active.iter().map(|x| x.1).sum::<f32>().max(1e-6);
    let linear = active.len() > 1 && MODE.load(core::sync::atomic::Ordering::Relaxed) & 1 != 0; // several paths: the square-law (Rayleigh) metric sum c_e E; one path: the Rician metric ln I0(2 sqrt(gamma) |y|)
    let mut out = vec![vec![0f32; m]; c.nsym];
    for s in 0..c.nsym {
        for r in 0..c.reps {
            let idx = r * c.nsym + s;
            let dir = c.dirs[idx] as i64;
            let ev = &c.e[idx];
            for b in 0..m {
                let mut acc = 0f32;
                for &(lag, w) in &active {
                    let src = (b as i64 - dir * lag).rem_euclid(m as i64) as usize;
                    acc += w * ev[src];
                }
                if linear {
                    out[s][b] += acc;
                } else {
                    out[s][b] += mathf::ln_i0(k * mathf::sqrt((acc / wsum) as f64)) as f32;
                }
            }
        }
    }
    out
}

/// Re-estimate the lag weights from the symbol posteriors (ll + a priori bit LLRs `la`, transmitted order).
fn em_taps(c: &ChirpRx, ll: &[Vec<f32>], la: &[f32], gi: &[u32], old: &[f32]) -> Vec<f32> {
    let m = c.m;
    let sf = c.sf;
    let nt = c.nsym * c.reps;
    let ntaps = crate::lattice::PDP_EL + crate::lattice::PDP_EH + 1;
    let mut q = vec![0f64; ntaps];
    let mut nconf = 0usize;
    let _ = nt;
    let mut pm = vec![0f64; m];
    for s in 0..c.nsym {
        let mut mx = f64::MIN;
        for b in 0..m {
            let mut v = ll[s][b] as f64;
            let bits = gi[b];
            for j in 0..sf {
                let h = 0.5 * la[s * sf + j] as f64;
                if (bits >> (sf - 1 - j)) & 1 == 0 {
                    v += h;
                } else {
                    v -= h;
                }
            }
            pm[b] = v;
            if v > mx {
                mx = v;
            }
        }
        let mut tot = 0f64;
        let mut best = 0usize;
        for b in 0..m {
            pm[b] = mathf::exp(pm[b] - mx);
            tot += pm[b];
            if pm[b] > pm[best] {
                best = b;
            }
        }
        let soft = MODE.load(core::sync::atomic::Ordering::Relaxed) & 2 != 0;
        if !soft {
            // only symbols whose posterior is concentrated on one value take part (a diffuse posterior would smear the lag estimate over its own spread)
            if pm[best] / tot < 0.7 {
                continue;
            }
            nconf += c.reps;
            for r in 0..c.reps {
                let idx = r * c.nsym + s;
                let dir = c.dirs[idx] as i64;
                for (ti, qv) in q.iter_mut().enumerate() {
                    let lag = tap_lag(ti);
                    let src = (best as i64 - dir * lag).rem_euclid(m as i64) as usize;
                    *qv += c.e[idx][src] as f64 - 1.0;
                }
            }
        } else {
            nconf += c.reps;
            for r in 0..c.reps {
                let idx = r * c.nsym + s;
                let dir = c.dirs[idx] as i64;
                for (ti, qv) in q.iter_mut().enumerate() {
                    let lag = tap_lag(ti);
                    let mut acc = 0f64;
                    for b in 0..m {
                        if pm[b] < 1e-4 * tot {
                            continue;
                        }
                        let src = (b as i64 - dir * lag).rem_euclid(m as i64) as usize;
                        acc += pm[b] / tot * (c.e[idx][src] as f64 - 1.0);
                    }
                    *qv += acc;
                }
            }
        }
    }
    if nconf < 8 {
        return old.to_vec();
    }
    let thr = 3.0 / mathf::sqrt(nconf as f64);
    let rho: Vec<f64> = q.iter().map(|&v| v / nconf as f64).collect();
    let rmax = rho.iter().cloned().fold(0.0, f64::max);
    let sat = MODE.load(core::sync::atomic::Ordering::Relaxed) & 4 != 0;
    rho.iter().map(|&r| if r > thr { (if sat { r / (1.0 + r) } else { r / (1.0 + rmax) }) as f32 } else { 0.0 }).collect()
}

/// Iterative demapper / LDPC decoder with multipath lag weights re-estimated each round (`em`). `w0` = initial lag weights (lattice), empty = single path.
/// Experiment switches: bit 0 linear (square-law) metric with several paths, bit 1 soft EM posteriors, bit 2 saturating tap weights.
pub static MODE: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(6);
pub fn decode_chirp_em(
    p: &Profile,
    c: &ChirpRx,
    w0: &[f32],
    design_snr_db: f64,
    outer: usize,
    inner: i32,
    em: bool,
) -> Option<(Vec<u8>, i32)> {
    let sf = c.sf;
    let code = ldpc::profile_code(p.id)?;
    let nsym = c.nsym;
    let m = c.m;
    let gi: Vec<u32> = (0..m as u32).map(crate::chirp::gray_inv).collect();
    let perm = permutation(p.n);
    let tot = nsym * sf;
    let mut la = vec![0f32; tot];
    for i in p.n..tot {
        la[i] = 25.0;
    }
    let mut ext = vec![0f32; tot];
    let mut scratch = Vec::new();
    let mut info = vec![0u8; p.k];
    let mut cw_in = vec![0f32; p.n];
    let mut post = vec![0f32; p.n];
    // lattice relative powers -> square-law weights rho / (1 + rho) with rho = relative power x the design bin SNR
    let rho_main = m as f64 * mathf::pow10(design_snr_db / 10.0);
    let wmax = w0.iter().cloned().fold(0.0f32, f32::max) as f64;
    let sat = MODE.load(core::sync::atomic::Ordering::Relaxed) & 4 != 0;
    let mut taps: Vec<f32> = w0
        .iter()
        .map(|&w| {
            let r = w as f64 * rho_main;
            (if sat { r / (1.0 + r) } else { r / (1.0 + wmax * rho_main) }) as f32
        })
        .collect();
    let mut ll = combine_ll(c, &taps, design_snr_db);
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
        for i in 0..p.n {
            let e = post[perm[i] as usize] - cw_in[perm[i] as usize];
            la[i] = e.clamp(-25.0, 25.0);
        }
        if em && round >= 1 {
            taps = em_taps(c, &ll, &la, &gi, &taps);
            if taps.iter().all(|w| *w == 0.0) {
                taps.clear();
            }
            ll = combine_ll(c, &taps, design_snr_db);
        }
    }
    Some((info, last_it))
}
