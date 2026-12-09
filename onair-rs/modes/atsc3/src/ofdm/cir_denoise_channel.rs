// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
