// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The 100 baud multi-carrier demodulator.
pub(super) fn demod100(x: &[f32], fcs: &[f64], a: &mut Analysis, rect: bool) {
    let baud = 100.0;
    let w = if rect { 67 } else { box_width(baud) };
    let n = x.len();
    let envs: Vec<Vec<f64>> = fcs.iter().map(|&f| envelope_of(x, f, baud)).collect();
    let tm = find_timing(&envs, baud);
    a.clock_ppm = tm.ppm;
    a.baud = baud * (FS / baud / tm.sps);
    let k_n = ((n as f64 - 40.0 - tm.t0) / tm.sps).floor().max(0.0) as usize;
    a.car.clear();
    for (c, &f0) in fcs.iter().enumerate() {
        let mut fc = f0;
        let mut sy = vec![Cd::new(0.0, 0.0); k_n];
        let mut d = vec![0.0f64; k_n.saturating_sub(1)];
        let mut order = 4usize;
        let mut final_r = 0.0;
        let r_of = |d: &[f64], m: f64| -> (f64, f64) {
            let mut s = Cd::new(0.0, 0.0);
            for &v in d {
                s += Cd::from_polar(1.0, m * v);
            }
            (
                if d.is_empty() {
                    0.0
                } else {
                    s.norm() / d.len() as f64
                },
                s.arg() / m,
            )
        };
        for it in 0..7 {
            let z = mix_down(x, fc);
            for (k, s) in sy.iter_mut().enumerate() {
                *s = symbol_at(&z, tm.t0 + k as f64 * tm.sps, w, rect);
            }
            for k in 1..k_n {
                d[k - 1] = (sy[k] * sy[k - 1].conj()).arg();
            }
            let (r2, a2) = r_of(&d, 2.0);
            let (r4, a4) = r_of(&d, 4.0);
            let (r8, a8) = r_of(&d, 8.0);
            let (r16, a16) = r_of(&d, 16.0);
            // the carrier frequency comes from the 4th power while it is still off; the order is decided after
            let hz_err4 = a4 * baud / (2.0 * PI);
            if (it < 3 || hz_err4.abs() > 2.0) && hz_err4.abs() >= 0.15 {
                order = 4;
                final_r = r4;
                fc += hz_err4;
                continue;
            }
            order = if r2 > 0.7 {
                2
            } else if r4 > 0.5 {
                4
            } else if r8 > 0.5 {
                8
            } else if r16 > 0.4 {
                16
            } else {
                4
            };
            let (ang, r) = match order {
                2 => (a2, r2),
                4 => (a4, r4),
                8 => (a8, r8),
                _ => (a16, r16),
            };
            final_r = r;
            let hz_err = ang * baud / (2.0 * PI);
            if hz_err.abs() < 0.15 {
                break;
            }
            fc += hz_err;
        }
        let step = 2.0 * PI / order as f64;
        let ang_res = r_of(&d, order as f64).1;
        let mut car = Carrier {
            hz: fc,
            order,
            r: final_r,
            sym: vec![0; k_n],
            line_db: 0.0,
        };
        // the constant part of the phase step (a frequency error) is followed block by block
        const B: usize = 96;
        let nb = (k_n + B) / B + 1;
        let mut off = vec![ang_res; nb];
        let mut b = 0;
        while b * B < d.len() {
            let mut acc = Cd::new(0.0, 0.0);
            let lo = (b * B).saturating_sub(B);
            let hi = d.len().min(b * B + 2 * B);
            for &v in &d[lo..hi] {
                acc += Cd::from_polar(1.0, order as f64 * (v - ang_res));
            }
            off[b] = ang_res
                + if acc.norm() > 0.15 * (hi - lo) as f64 {
                    acc.arg() / order as f64
                } else {
                    0.0
                };
            b += 1;
        }
        for k in 1..k_n {
            let v = wrap_pi(d[k - 1] - off[(k - 1) / B]);
            let q = ((v / step).round() as i64).rem_euclid(order as i64);
            car.sym[k] = q as u8;
        }
        car.line_db = to_db(line_stat(&envs[c], baud, 0, 0).0);
        a.car.push(car);
    }
    a.symbols = k_n;
    a.start_sec = tm.t0 / FS;
    a.length_sec = k_n as f64 * tm.sps / FS;
}

/// Frame structure from repeats.
pub(super) fn find_frames(a: &mut Analysis) {
    let mut fi = FrameInfo::default();
    if a.car.is_empty() {
        a.frame = fi;
        return;
    }
    let k_n = a.car[0].sym.len();
    let order = if a.car[0].order > 0 {
        a.car[0].order
    } else {
        4
    };
    let n_use = a.car.len().min(4);
    let mut used: Vec<usize> = (0..n_use)
        .map(|i| i * (a.car.len() - 1) / (n_use - 1).max(1))
        .collect();
    if used.len() > 1 && used[0] == used[1] {
        used.truncate(1);
    }
    const WIN: usize = 24;
    let ch = 1.0 / order as f64;
    let max_lag = (k_n / 5).min(3000);
    let mut cands: Vec<(usize, f64, f64)> = Vec::new();
    let mut prof = Vec::new();
    let mut cnt = Vec::new();
    for l in 40..=max_lag {
        prof.clear();
        prof.resize(l, 0.0);
        cnt.clear();
        cnt.resize(l, 0.0);
        let (mut tot, mut tot_n) = (0.0, 0.0);
        for &c in &used {
            let s = &a.car[c].sym;
            for k in 1..k_n.saturating_sub(l) {
                let eq = if s[k] == s[k + l] { 1.0 } else { 0.0 };
                prof[k % l] += eq;
                cnt[k % l] += 1.0;
                tot += eq;
                tot_n += 1.0;
            }
        }
        if tot_n < 4.0 * l as f64 * used.len() as f64 {
            continue;
        }
        // best cyclic window, as a z-score against chance
        let z_of = |e: f64, c: f64| {
            if c > 0.0 {
                (e - ch * c) / (c * ch * (1.0 - ch)).sqrt()
            } else {
                -1e9
            }
        };
        let (mut se, mut sc) = (0.0, 0.0);
        for i in 0..WIN {
            se += prof[i % l];
            sc += cnt[i % l];
        }
        let mut best_z = z_of(se, sc);
        for i in 1..l {
            se += prof[(i + WIN - 1) % l] - prof[(i - 1) % l];
            sc += cnt[(i + WIN - 1) % l] - cnt[(i - 1) % l];
            best_z = best_z.max(z_of(se, sc));
        }
        cands.push((l, best_z, tot / tot_n));
    }
    let top = cands.iter().map(|c| c.1).fold(0.0, f64::max);
    if top < 9.0 {
        a.frame = fi;
        return;
    }
    // smallest lag that is as good as the best
    let Some(&(lag, _, mean)) = cands.iter().find(|c| c.1 >= top * 0.97) else {
        a.frame = fi;
        return;
    };
    fi.found = true;
    fi.period = lag;
    fi.period_sec = lag as f64 / if a.baud > 0.0 { a.baud } else { 100.0 };
    fi.matching = mean;
    // constant region: positions with agreement well above chance, the longest cyclic run
    let mut prof2 = vec![0.0; lag];
    let mut cnt2 = vec![0.0; lag];
    for &c in &used {
        let s = &a.car[c].sym;
        for k in 1..k_n.saturating_sub(lag) {
            if s[k] == s[k + lag] {
                prof2[k % lag] += 1.0;
            }
            cnt2[k % lag] += 1.0;
        }
    }
    let good: Vec<bool> = (0..lag)
        .map(|i| cnt2[i] > 0.0 && prof2[i] / cnt2[i] > 0.5 + 0.5 * ch)
        .collect();
    let (mut best_len, mut best_pos) = (0, 0);
    for st in 0..lag {
        if good[st] && good[(st + lag - 1) % lag] {
            continue;
        }
        let mut len = 0;
        while len < lag && good[(st + len) % lag] {
            len += 1;
        }
        if len > best_len {
            best_len = len;
            best_pos = st;
        }
        if len >= lag {
            break;
        }
    }
    fi.sync_pos = best_pos;
    fi.sync_len = best_len;
    // majority symbols of carrier 0 over that region, as hex (2 bits per symbol)
    let s = &a.car[0].sym;
    let mut hex = String::new();
    let (mut acc, mut nb) = (0u32, 0);
    for i in 0..best_len.min(64) {
        let mut votes = [0usize; 16];
        let mut k = (best_pos + i) % lag;
        while k < k_n {
            if k > 0 {
                votes[(s[k] & 15) as usize] += 1;
            }
            k += lag;
        }
        let mut m = 0;
        for q in 1..16 {
            if votes[q] > votes[m] {
                m = q;
            }
        }
        acc = (acc << 2) | (m as u32 & 3);
        nb += 2;
        if nb == 8 {
            hex.push_str(&format!("{:02X}", acc & 0xFF));
            acc = 0;
            nb = 0;
        }
    }
    fi.sync_hex = hex;
    fi.copies = k_n / lag + usize::from(!k_n.is_multiple_of(lag)) + 1;
    a.frame = fi;
}

/// Analysis of the 100 baud signals.
pub(super) fn analyse100(x: &[f32], variant: i32) -> Option<Analysis> {
    let n = x.len();
    // the last 12 s for the search, everything for the demodulation
    let scan_n = n.min((12.0 * FS) as usize);
    let xs = &x[n - scan_n..];
    let mut coarse = scan_lines(xs, 300.0, 3300.0, 10.0, 100.0);
    let max_db = coarse.iter().map(|p| p.db).fold(0.0, f64::max);
    if max_db < 22.0 {
        return None; // noise alone reaches 14 .. 17 dB over ~300 candidate frequencies
    }
    let max_pw = coarse.iter().map(|p| p.pw).fold(0.0, f64::max);
    for p in coarse.iter_mut() {
        if p.pw < 0.06 * max_pw {
            p.db = 0.0;
        }
    }
    let mut pk = local_maxima(&coarse, (max_db - 12.0).max(10.0), 6);
    if pk.len() < 2 {
        return None;
    }
    for p in pk.iter_mut() {
        p.hz = refine_line(xs, p.hz, 100.0);
    }
    let mut sel: Vec<Peak> = Vec::new();
    let mut kind = 0;
    let mut grid_off = 0.0;
    // PACTOR-III: the carriers sit on 480 + 120 n Hz (plus the tuning error). Score every grid point at every
    // tuning error: a D-PSK carrier on the grid shows a tight 4th power of its phase steps.
    if variant != 2 {
        let seg_n = n.min((6.0 * FS) as usize);
        let grid_sum = |o: f64| -> f64 {
            (-1..=18)
                .map(|g| score_carrier(x, 480.0 + 120.0 * g as f64 + o, seg_n, true))
                .sum()
        };
        let (mut best_sum, mut best_o) = (-1.0, 0.0);
        let mut o = -60.0;
        while o < 60.0 {
            let s = grid_sum(o);
            if s > best_sum {
                best_sum = s;
                best_o = o;
            }
            o += 8.0;
        }
        let (mut bo, mut bs) = (best_o, best_sum);
        let mut o = best_o - 6.0;
        while o <= best_o + 6.01 {
            let s = grid_sum(o);
            if s > bs {
                bs = s;
                bo = o;
            }
            o += 2.0;
        }
        let row: Vec<f64> = (-1..=18)
            .map(|g| score_carrier(x, 480.0 + 120.0 * g as f64 + bo, seg_n, true))
            .collect();
        let mx = row.iter().cloned().fold(0.0, f64::max);
        let g3: Vec<Peak> = (-1..=18)
            .filter(|&g| mx > 0.0 && row[(g + 1) as usize] >= 0.3 * mx)
            .map(|g| Peak {
                hz: 480.0 + 120.0 * g as f64 + bo,
                db: 0.0,
                pw: row[(g + 1) as usize],
            })
            .collect();
        if g3.len() >= 3 || (variant == 3 && g3.len() >= 2) {
            sel = g3;
            kind = 3;
            grid_off = bo;
        }
    }
    // a pair 170 .. 270 Hz apart
    let mut best_pair = -1.0;
    let (mut pa, mut pb) = (0, 0);
    for i in 0..pk.len() {
        for j in i + 1..pk.len() {
            let dlt = pk[j].hz - pk[i].hz;
            if (170.0..=270.0).contains(&dlt) {
                let sc = pk[i].db.min(pk[j].db);
                if sc > best_pair {
                    best_pair = sc;
                    pa = i;
                    pb = j;
                }
            }
        }
    }
    if kind == 3 {
    } else if variant == 2 || (variant == 0 && best_pair > 0.0) {
        if best_pair < 0.0 {
            return None;
        }
        sel = vec![pk[pa], pk[pb]];
        kind = 2;
    } else {
        return None;
    }
    // fill gaps of the grid (a carrier that is weak under fading)
    if kind == 3 && sel.len() >= 2 {
        sel.sort_by(|a, b| a.hz.total_cmp(&b.hz));
        let mut filled = Vec::new();
        for i in 0..sel.len() {
            filled.push(sel[i]);
            if i + 1 < sel.len() {
                let gaps = ((sel[i + 1].hz - sel[i].hz) / 120.0).round() as i64 - 1;
                for g in 1..=gaps.clamp(0, 20) {
                    filled.push(Peak {
                        hz: sel[i].hz + 120.0 * g as f64,
                        db: 0.0,
                        pw: 0.0,
                    });
                }
            }
        }
        sel = filled;
    }
    let mut fcs: Vec<f64> = sel.iter().map(|p| p.hz).collect();
    fcs.sort_by(|a, b| a.total_cmp(b));
    if fcs.len() < 2 {
        return None;
    }
    {
        // start frequencies from the standard: PACTOR-II is a pair 200 Hz apart, PACTOR-III sits on the grid
        let seg_n = n.min((8.0 * FS) as usize);
        if kind == 2 {
            let c0 = (fcs[0] + fcs[1]) / 2.0;
            let (mut bs, mut bc) = (-1.0, c0);
            let mut c = c0 - 24.0;
            while c <= c0 + 24.01 {
                let sc = score_carrier(x, c - 100.0, seg_n, false)
                    + score_carrier(x, c + 100.0, seg_n, false);
                if sc > bs {
                    bs = sc;
                    bc = c;
                }
                c += 2.0;
            }
            fcs = vec![bc - 100.0, bc + 100.0];
        } else {
            let idx: Vec<i64> = fcs
                .iter()
                .map(|f| ((f - 480.0 - grid_off) / 120.0).round() as i64)
                .collect();
            let (mut bs, mut bo) = (-1.0, grid_off);
            let mut o = grid_off - 6.0;
            let step = (idx.len() / 4).max(1);
            while o <= grid_off + 6.01 {
                let sc: f64 = idx
                    .iter()
                    .step_by(step)
                    .map(|&i| score_carrier(x, 480.0 + 120.0 * i as f64 + o, seg_n, true))
                    .sum();
                if sc > bs {
                    bs = sc;
                    bo = o;
                }
                o += 2.0;
            }
            for (f, &i) in fcs.iter_mut().zip(&idx) {
                *f = 480.0 + 120.0 * i as f64 + bo;
            }
        }
    }
    let mut a = Analysis {
        variant: kind,
        n_carriers: fcs.len(),
        centre_hz: (fcs[0] + fcs[fcs.len() - 1]) / 2.0,
        spacing_hz: (fcs[fcs.len() - 1] - fcs[0]) / (fcs.len() - 1) as f64,
        bw_hz: (fcs[fcs.len() - 1] - fcs[0]) + if kind == 2 { 100.0 } else { 130.0 },
        ..Analysis::default()
    };
    if kind == 3 {
        a.level = level_for_carriers(a.n_carriers);
    }
    demod100(x, &fcs, &mut a, kind == 3);
    a.snr_db = a.car.iter().map(|c| c.line_db).fold(0.0, f64::max);
    if kind == 3 && a.n_carriers == 14 && !a.car.is_empty() {
        // the same carrier count: DBPSK is level 3, DQPSK level 4
        a.level = if a.car[0].order == 2 { 3 } else { 4 };
    }
    a.found = true;
    find_frames(&mut a);
    Some(a)
}

pub(super) fn lowpass_taps(cut_hz: f64, ntap: usize) -> Vec<f64> {
    let m = (ntap / 2) as f64;
    let mut h: Vec<f64> = (0..ntap)
        .map(|i| {
            let t = i as f64 - m;
            let sinc = if t == 0.0 {
                2.0 * cut_hz / FS
            } else {
                (2.0 * PI * cut_hz / FS * t).sin() / (PI * t)
            };
            sinc * (0.54 - 0.46 * (2.0 * PI * i as f64 / (ntap - 1) as f64).cos())
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= s);
    h
}

pub(super) fn baseband1500(x: &[f32], fc: f64, h: &[f64]) -> Vec<Cd> {
    let m = mix_down(x, fc);
    let n = x.len();
    let nt = h.len();
    let mut z = vec![Cd::new(0.0, 0.0); n];
    for i in nt..n {
        let mut a = Cd::new(0.0, 0.0);
        for k in 0..nt {
            a += m[i - k] * h[k];
        }
        z[i - nt / 2] = a;
    }
    z
}
