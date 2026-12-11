// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Symbol l's channel from the scattered pilots of its neighbours as well (a comb of spacing dx).
pub(super) fn time_comb_channel(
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
