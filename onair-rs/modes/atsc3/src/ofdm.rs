// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC 3.0 OFDM layer (A/322 sections 7.2.5, 7.3 and 8): the Preamble's parameters, carriers and pilots, the
//! reference sequence, the frequency interleaver, the channel estimate from a pilot comb with its noise taps dropped,
//! and the Preamble symbols both ways. After `core/src/atsc3/atsc3_ofdm.cpp`.

use crate::fft::with_fft;
use crate::tables::data::{D_CP8, D_CP16, D_CP32};
use crate::util::{C32, c32};
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

/// What preamble_structure (A/322 Table H.1.1) says about the Preamble.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PreambleParams {
    pub fft_size: usize,
    pub guard: usize,
    pub dx: usize,
    pub l1_basic_mode: usize,
}

const K8: [(usize, usize); 7] = [
    (192, 16),
    (384, 8),
    (512, 6),
    (768, 4),
    (1024, 3),
    (1536, 4),
    (2048, 3),
];
const K16: [(usize, usize); 11] = [
    (192, 32),
    (384, 16),
    (512, 12),
    (768, 8),
    (1024, 6),
    (1536, 4),
    (2048, 3),
    (2432, 3),
    (3072, 4),
    (3648, 4),
    (4096, 3),
];
const K32: [(usize, usize); 14] = [
    (192, 32),
    (384, 32),
    (512, 24),
    (768, 16),
    (1024, 12),
    (1536, 8),
    (2048, 6),
    (2432, 6),
    (3072, 8),
    (3072, 3),
    (3648, 8),
    (3648, 3),
    (4096, 3),
    (4864, 3),
];

pub fn preamble_params(ps: u32) -> Option<PreambleParams> {
    if ps > 159 {
        return None;
    }
    let (mode, row) = (ps as usize % 5 + 1, ps as usize / 5);
    let (fft, (g, dx)) = if row < 7 {
        (8192, K8[row])
    } else if row < 18 {
        (16384, K16[row - 7])
    } else {
        (32768, *K32.get(row - 18)?)
    };
    Some(PreambleParams {
        fft_size: fft,
        guard: g,
        dx,
        l1_basic_mode: mode,
    })
}

fn cunit(fft: usize) -> usize {
    match fft {
        8192 => 96,
        16384 => 192,
        _ => 384,
    }
}

/// NoC without carrier reduction.
pub fn max_carriers(fft: usize) -> usize {
    match fft {
        8192 => 6913,
        16384 => 13825,
        _ => 27649,
    }
}

/// NoC with Cred_coeff 0..4.
pub fn num_carriers(fft: usize, cred: usize) -> usize {
    max_carriers(fft) - cred.min(4) * cunit(fft)
}

/// Relative carrier indices of the common continual pilots (sorted).
pub fn continual_pilots(fft: usize, cred: usize) -> Vec<usize> {
    let t: &[i32] = match fft {
        8192 => &D_CP8,
        16384 => &D_CP16,
        _ => &D_CP32,
    };
    let shift = (cred.min(4) * cunit(fft) / 2) as i32;
    let noc = num_carriers(fft, cred) as i32;
    t.iter()
        .map(|&v| v - shift)
        .filter(|&r| r >= 0 && r < noc)
        .map(|r| r as usize)
        .collect()
}

/// The reference sequence r_k of A/322 8.1.2 (restarted every symbol), 32768 values.
pub fn reference_sequence() -> &'static [u8] {
    static R: OnceLock<Vec<u8>> = OnceLock::new();
    R.get_or_init(|| {
        let mut r = vec![0u8; 32768];
        let mut x = [0u8, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 1, 1];
        for v in r.iter_mut() {
            *v = x[12];
            let fb = x[8] ^ x[9] ^ x[11] ^ x[12];
            for j in (1..13).rev() {
                x[j] = x[j - 1];
            }
            x[0] = fb;
        }
        r
    })
}

/// Amplitude of the Preamble pilots (Table 8.6).
pub fn preamble_pilot_amplitude(p: &PreambleParams) -> f64 {
    let dx = p.dx;
    let db = match p.fft_size {
        8192 => match dx {
            16 => 5.3,
            8 => 3.6,
            6 => 2.9,
            4 => 1.8,
            _ => 0.9,
        },
        16384 => match dx {
            32 => 6.8,
            16 => 5.3,
            12 => 4.6,
            8 => 3.6,
            6 => 2.9,
            4 => 2.1,
            _ => 1.3,
        },
        _ => match dx {
            32 => 6.8,
            24 => 6.2,
            16 => 5.3,
            12 => 4.6,
            8 => 4.0,
            6 => 3.2,
            _ => 1.3,
        },
    };
    10f64.powf(db / 20.0)
}

/// Amplitude of the continual pilots (Table 8.5).
pub fn continual_pilot_amplitude() -> f64 {
    10f64.powf(8.52 / 20.0)
}

/// 0 data, 1 Preamble pilot, 2 continual pilot.
fn preamble_kinds(p: &PreambleParams, cred: usize) -> Vec<u8> {
    let noc = num_carriers(p.fft_size, cred);
    let mut k = vec![0u8; noc];
    for i in (0..noc).step_by(p.dx.max(1)) {
        k[i] = 1;
    }
    for c in continual_pilots(p.fft_size, cred) {
        k[c] = 2;
    }
    k
}

/// Data carriers of a Preamble symbol (A/322 Table 7.2), in increasing order.
pub fn preamble_data_carriers(p: &PreambleParams, cred: usize) -> usize {
    preamble_kinds(p, cred).iter().filter(|&&k| k == 0).count()
}

fn interleaver_uncached(fft: usize, n_data: usize, l: usize) -> Vec<u32> {
    let nr = match fft {
        8192 => 13,
        16384 => 14,
        _ => 15,
    };
    let mmax = 1usize << nr;
    const W8E: [u32; 12] = [5, 11, 3, 0, 10, 8, 6, 9, 2, 4, 1, 7];
    const W8O: [u32; 12] = [8, 10, 7, 6, 0, 5, 2, 1, 3, 9, 4, 11];
    const W16E: [u32; 13] = [8, 4, 3, 2, 0, 11, 1, 5, 12, 10, 6, 7, 9];
    const W16O: [u32; 13] = [7, 9, 5, 3, 11, 1, 4, 0, 2, 12, 10, 8, 6];
    const W32: [u32; 14] = [6, 5, 0, 10, 8, 1, 11, 12, 2, 9, 4, 3, 13, 7];
    let perm: &[u32] = match fft {
        8192 => {
            if l & 1 == 1 {
                &W8O
            } else {
                &W8E
            }
        }
        16384 => {
            if l & 1 == 1 {
                &W16O
            } else {
                &W16E
            }
        }
        _ => &W32,
    };
    let rbits = nr - 1;
    let mut g: u32 = (1u32 << nr) - 1;
    for _ in 0..l / 2 {
        let fb = match fft {
            8192 => (g ^ (g >> 1) ^ (g >> 4) ^ (g >> 5) ^ (g >> 9) ^ (g >> 11)) & 1,
            16384 => (g ^ (g >> 1) ^ (g >> 2) ^ (g >> 12)) & 1,
            _ => (g ^ (g >> 1)) & 1,
        };
        g = (g >> 1) | (fb << (nr - 1));
    }
    let mut h = Vec::with_capacity(n_data);
    let mut rp: u32 = 0;
    for i in 0..mmax {
        if i == 2 {
            rp = 1;
        } else if i > 2 {
            let fb = match fft {
                8192 => (rp ^ (rp >> 1) ^ (rp >> 4) ^ (rp >> 6)) & 1,
                16384 => (rp ^ (rp >> 1) ^ (rp >> 4) ^ (rp >> 5) ^ (rp >> 9) ^ (rp >> 11)) & 1,
                _ => (rp ^ (rp >> 1) ^ (rp >> 2) ^ (rp >> 12)) & 1,
            };
            rp = (rp >> 1) | (fb << (rbits - 1));
        }
        let mut r = 0u32;
        for j in 0..rbits {
            if (rp >> (rbits - 1 - j)) & 1 != 0 {
                r |= 1 << perm[j];
            }
        }
        let hv = ((((i & 1) as u32) << (nr - 1)) | r) ^ g;
        if (hv as usize) < n_data {
            h.push(hv);
        }
    }
    h
}

/// The frequency interleaver sequence H_l(p) of A/322 7.3 (cached).
pub fn frequency_interleaver(fft: usize, n_data: usize, l: usize) -> Arc<Vec<u32>> {
    static C: OnceLock<Mutex<HashMap<(usize, usize, usize), Arc<Vec<u32>>>>> = OnceLock::new();
    let c = C.get_or_init(|| Mutex::new(HashMap::new()));
    let key = (fft, n_data, l);
    if let Ok(g) = c.lock()
        && let Some(v) = g.get(&key)
    {
        return v.clone();
    }
    let v = Arc::new(interleaver_uncached(fft, n_data, l));
    if let Ok(mut g) = c.lock() {
        if g.len() > 600 {
            g.clear();
        }
        g.insert(key, v.clone());
    }
    v
}

/// Puts `cells` (in their order) onto the data carriers through the interleaver: returns the cells in carrier order.
pub fn interleave(fft: usize, l: usize, cells: &[C32], nd: usize, on: bool) -> Vec<C32> {
    let cell = |i: usize| cells.get(i).copied().unwrap_or(c32(0.0, 0.0));
    if !on {
        return (0..nd).map(cell).collect();
    }
    let h = frequency_interleaver(fft, nd, l);
    let mut out = vec![c32(0.0, 0.0); nd];
    if fft == 32768 && l.is_multiple_of(2) {
        for (q, &hq) in h.iter().enumerate().take(nd) {
            out[hq as usize] = cell(q);
        }
    } else {
        for (q, &hq) in h.iter().enumerate().take(nd) {
            out[q] = cell(hq as usize);
        }
    }
    out
}

/// The reverse of [`interleave`] for cells and their weights (carrier order in, original order out).
pub fn deinterleave(fft: usize, l: usize, a: &[C32], aw: &[f32], on: bool) -> (Vec<C32>, Vec<f32>) {
    let nd = a.len();
    if !on {
        return (a.to_vec(), aw.to_vec());
    }
    let h = frequency_interleaver(fft, nd, l);
    let mut cells = vec![c32(0.0, 0.0); nd];
    let mut w = vec![1.0f32; if aw.is_empty() { 0 } else { nd }];
    let hw = !aw.is_empty();
    if fft == 32768 && l.is_multiple_of(2) {
        for (q, &hq) in h.iter().enumerate().take(nd) {
            cells[q] = a[hq as usize];
            if hw {
                w[q] = aw[hq as usize];
            }
        }
    } else {
        for (q, &hq) in h.iter().enumerate().take(nd) {
            cells[hq as usize] = a[q];
            if hw {
                w[hq as usize] = aw[q];
            }
        }
    }
    (cells, w)
}

/// FFT bin of carrier k.
#[inline]
pub fn bin_of(k: usize, noc: usize, n: usize) -> usize {
    let mid = (noc - 1) / 2;
    (k + n - mid % n) % n
}

/// Carriers (noc values, already scaled) to a time symbol with guard interval.
pub fn carriers_to_time(c: &[C32], n: usize, guard: usize) -> Vec<C32> {
    let noc = c.len();
    let mut bins = vec![c32(0.0, 0.0); n];
    for (k, &v) in c.iter().enumerate() {
        bins[bin_of(k, noc, n)] = v;
    }
    with_fft(n, |f| f.inverse(&mut bins));
    let g = guard.min(n);
    let mut out = Vec::with_capacity(g + n);
    out.extend_from_slice(&bins[n - g..]);
    out.extend_from_slice(&bins);
    out
}

/// A time symbol (guard first) to its noc carriers.
pub fn time_to_carriers(x: &[C32], n: usize, guard: usize, noc: usize) -> Option<Vec<C32>> {
    let mut bins: Vec<C32> = x.get(guard..guard + n)?.to_vec();
    for b in bins.iter_mut() {
        if !(b.re.is_finite() && b.im.is_finite()) {
            *b = c32(0.0, 0.0);
        }
    }
    with_fft(n, |f| f.forward(&mut bins));
    Some((0..noc).map(|k| bins[bin_of(k, noc, n)]).collect())
}

/// Channel of every carrier from a comb of pilots (k0 + D m) through the impulse response with the taps under the
/// noise dropped. None when the comb is too sparse or the response is not sparse.
pub fn cir_denoise_channel(
    n: usize,
    noc: usize,
    d: usize,
    k0: usize,
    est: &[C32],
    ok: &[bool],
) -> Option<Vec<C32>> {
    if d < 1 || noc < 16 || est.len() < noc || ok.len() < noc {
        return None;
    }
    let ks: Vec<usize> = (k0..noc).step_by(d).collect();
    let m = ks.len();
    if m < 16 {
        return None;
    }
    let have: Vec<bool> = ks.iter().map(|&k| ok[k]).collect();
    let mut hv: Vec<C32> = ks
        .iter()
        .map(|&k| if ok[k] { est[k] } else { c32(0.0, 0.0) })
        .collect();
    let nh = have.iter().filter(|&&v| v).count();
    if nh < m * 3 / 4 {
        return None;
    }
    for i in 0..m {
        if have[i] {
            continue;
        }
        let a = (0..i).rev().find(|&j| have[j]);
        let b = (i + 1..m).find(|&j| have[j]);
        hv[i] = match (a, b) {
            (Some(a), Some(b)) => {
                let t = (i - a) as f32 / (b - a) as f32;
                hv[a] * (1.0 - t) + hv[b] * t
            }
            (Some(a), None) => hv[a],
            (None, Some(b)) => hv[b],
            _ => c32(0.0, 0.0),
        };
    }
    let mut b = vec![c32(0.0, 0.0); n];
    for i in 0..m {
        b[bin_of(ks[i], noc, n)] = hv[i];
    }
    with_fft(n, |f| f.inverse(&mut b));
    let w = n.min((n as f64 / d as f64).round() as usize);
    let pre = w / 4;
    let idx = |j: usize| (j + n - pre) % n;
    let pw: Vec<f32> = (0..w).map(|j| b[idx(j)].norm_sqr()).collect();
    let pmax = pw.iter().cloned().fold(0.0f32, f32::max);
    let mut srt = pw.clone();
    let q = w / 4;
    srt.select_nth_unstable_by(q, |a, b| a.total_cmp(b));
    let mean_noise = srt[q] / 0.288;
    let thr = (4.0 * mean_noise).max(1e-4 * pmax);
    let mut c = vec![c32(0.0, 0.0); n];
    let mut kept = 0;
    for j in 0..w {
        if pw[j] < thr {
            continue;
        }
        c[idx(j)] = b[idx(j)];
        kept += 1;
    }
    if kept == 0 || kept > w * 3 / 4 {
        return None;
    }
    with_fft(n, |f| f.forward(&mut c));
    let g = d as f32 / n as f32;
    Some((0..noc).map(|k| c[bin_of(k, noc, n)] * g).collect())
}

/// Linear interpolation of a channel between pilot estimates (carriers `pk`, values `ph`).
pub fn interpolate(noc: usize, pk: &[usize], ph: &[C32]) -> Vec<C32> {
    let mut h = vec![c32(0.0, 0.0); noc];
    if pk.len() < 2 {
        return h;
    }
    let mut seg = 0usize;
    for (k, hk) in h.iter_mut().enumerate() {
        while seg + 2 < pk.len() && pk[seg + 1] < k {
            seg += 1;
        }
        let t = (k as f32 - pk[seg] as f32) / (pk[seg + 1] - pk[seg]) as f32;
        *hk = ph[seg] * (1.0 - t) + ph[seg + 1] * t;
    }
    h
}

fn pilot_values(p: &PreambleParams, kinds: &[u8]) -> Vec<f32> {
    let r = reference_sequence();
    let (ap, ac) = (preamble_pilot_amplitude(p), continual_pilot_amplitude());
    kinds
        .iter()
        .enumerate()
        .map(|(k, &kd)| match kd {
            0 => 0.0,
            1 => (2.0 * ap * (0.5 - r[k] as f64)) as f32,
            _ => (2.0 * ac * (0.5 - r[k] as f64)) as f32,
        })
        .collect()
}

/// One Preamble symbol in time (guard + fft samples of unit mean power) from its data cells (before interleaving).
pub fn modulate_preamble_symbol(
    p: &PreambleParams,
    cred: usize,
    l: usize,
    cells: &[C32],
) -> Vec<C32> {
    let kinds = preamble_kinds(p, cred);
    let pv = pilot_values(p, &kinds);
    let nd = kinds.iter().filter(|&&k| k == 0).count();
    let inter = interleave(p.fft_size, l, cells, nd, true);
    let mut c = vec![c32(0.0, 0.0); kinds.len()];
    let mut q = 0;
    for (k, &kd) in kinds.iter().enumerate() {
        if kd == 0 {
            c[k] = inter[q];
            q += 1;
        } else {
            c[k] = c32(pv[k], 0.0);
        }
    }
    let power: f64 = c.iter().map(|v| v.norm_sqr() as f64).sum();
    let s = (1.0 / power.sqrt()) as f32;
    for v in c.iter_mut() {
        *v *= s;
    }
    carriers_to_time(&c, p.fft_size, p.guard)
}

/// Demodulated Preamble symbol: the data cells in their original order, their weights, the noise.
pub struct PreambleSymbol {
    pub cells: Vec<C32>,
    pub weights: Vec<f32>,
    pub noise: f32,
}

/// The reverse of [`modulate_preamble_symbol`]: `x` starts at the guard interval.
pub fn demodulate_preamble_symbol(
    p: &PreambleParams,
    cred: usize,
    l: usize,
    x: &[C32],
) -> Option<PreambleSymbol> {
    let kinds = preamble_kinds(p, cred);
    let noc = kinds.len();
    let pv = pilot_values(p, &kinds);
    let n = p.fft_size;
    let y = time_to_carriers(x, n, p.guard, noc)?;
    let mut pk = Vec::new();
    let mut ph = Vec::new();
    for k in 0..noc {
        if kinds[k] != 0 {
            pk.push(k);
            ph.push(y[k] / pv[k]);
        }
    }
    if pk.len() < 2 {
        return None;
    }
    let mut hch = interpolate(noc, &pk, &ph);
    let ap = preamble_pilot_amplitude(p);
    let mut nv = 0.0f64;
    for i in 0..pk.len() - 1 {
        nv += (ph[i + 1] - ph[i]).norm_sqr() as f64 / 2.0;
    }
    let nn = (pk.len() - 1) as f64;
    let hm0: f64 = hch.iter().map(|c| c.norm_sqr() as f64).sum::<f64>() / noc as f64;
    if hm0 > 0.0 && nv / nn * ap * ap / hm0 > 3e-3 {
        let mut est = vec![c32(0.0, 0.0); noc];
        let mut okp = vec![false; noc];
        for k in (0..noc).step_by(p.dx) {
            if kinds[k] != 0 {
                est[k] = y[k] / pv[k];
                okp[k] = true;
            }
        }
        if let Some(h) = cir_denoise_channel(n, noc, p.dx, 0, &est, &okp) {
            hch = h;
        }
    }
    let hmean: f64 = hch.iter().map(|c| c.norm_sqr() as f64).sum::<f64>() / noc as f64;
    let mut a = Vec::new();
    let mut aw = Vec::new();
    for k in 0..noc {
        if kinds[k] == 0 {
            let h = hch[k];
            let hp = h.norm_sqr();
            a.push(if hp > 0.0 { y[k] / h } else { c32(0.0, 0.0) });
            aw.push(if hmean > 0.0 {
                (hp as f64 / hmean).min(8.0) as f32
            } else {
                1.0
            });
        }
    }
    let (cells, weights) = deinterleave(n, l, &a, &aw, true);
    let noise = if hmean > 0.0 {
        (nv / nn * ap * ap / hmean) as f32
    } else {
        0.0
    };
    Some(PreambleSymbol {
        cells,
        weights,
        noise,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interleaver_is_a_permutation() {
        for (fft, cred) in [(8192, 0), (16384, 2), (32768, 4)] {
            let nd = num_carriers(fft, cred) - 300;
            for l in 0..3 {
                let h = frequency_interleaver(fft, nd, l);
                assert_eq!(h.len(), nd);
                let mut s: Vec<u32> = h.to_vec();
                s.sort_unstable();
                assert!(s.iter().enumerate().all(|(i, &v)| v as usize == i));
            }
        }
    }

    #[test]
    fn preamble_symbol_round_trip() {
        let p = preamble_params(10).expect("params");
        assert_eq!(
            (p.fft_size, p.guard, p.dx, p.l1_basic_mode),
            (8192, 512, 6, 1)
        );
        let nd = preamble_data_carriers(&p, 4);
        let cells: Vec<C32> = (0..nd)
            .map(|i| {
                let s = std::f32::consts::FRAC_1_SQRT_2;
                c32(
                    if i % 3 == 0 { s } else { -s },
                    if i % 7 < 3 { s } else { -s },
                )
            })
            .collect();
        let x = modulate_preamble_symbol(&p, 4, 0, &cells);
        let r = demodulate_preamble_symbol(&p, 4, 0, &x).expect("demod");
        let err: f32 = r
            .cells
            .iter()
            .zip(&cells)
            .map(|(a, b)| (a - b).norm_sqr())
            .sum::<f32>()
            / nd as f32;
        assert!(err < 1e-6, "{err}");
    }
}
