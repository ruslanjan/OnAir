// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Loran-C / eLoran at 100 kHz (port of `core/src/eloran/eloran_rx.cpp`, `eloran_engine.cpp` and `eloran_gen.h`).
//
// Signal model (public sources only, see the C++ header): pulse envelope t^2 exp(-2t / 65 us), groups of 8 pulses 1000 us
// apart, the master adds a 9th pulse 2000 us after the 8th, the group repeats every GRI, the carrier phase of each pulse
// follows the A / B phase codes of master and secondaries.
//
// The receiver low-passes the baseband to +-11 kHz, keeps the last 2 s and once a second runs the detector: a matched
// filter on the pulse envelope, a comb over the 8 pulses, a fold over every GRI from 40000 to 99990 us (pooled to 40 us)
// with a z score, a fine fold at the found GRI, the stations peeled one by one, then a coherent refinement of each station
// (phase code hypotheses master / secondary, A / B, position over +-2.5 ms, quarter-sample search). The master is the
// station with a master phase code; arrival times are relative to it.
// The eLoran data channel (9th pulse, Eurofix) is not decoded: its code tables are not public text.

use super::*;

/// The Loran-C detector over one window of baseband (carrier at 0 Hz, about +-11 kHz). `hint`: try this GRI (us) first.
pub fn analyze(x: &[C32], fs: f64, hint: i64) -> Analysis {
    let mut res = Analysis::default();
    let n = x.len();
    let off = |us: f64| (us * 1e-6 * fs).round() as i64;
    let d1 = off(1000.0);
    let lh = off(ENV_LEN_US) as usize + 1;
    if fs < 100_000.0 || n < (0.45 * fs) as usize || n <= lh + 8 * d1 as usize {
        return res;
    }
    let h: Vec<f32> = (0..lh)
        .map(|t| pulse_envelope(t as f64 / fs * 1e6) as f32)
        .collect();
    let sumh: f64 = h.iter().map(|&v| v as f64).sum();
    let sumh2: f64 = h.iter().map(|&v| (v as f64) * (v as f64)).sum();
    let gain_a = sumh2 / sumh;
    let nm = n - lh;
    let mut m = vec![0f32; nm];
    let mut mc = vec![C32::new(0.0, 0.0); nm];
    let (mut mmean, mut npow) = (0f64, 0f64);
    for i in 0..nm {
        let (mut sr, mut si) = (0f32, 0f32);
        for (t, hv) in h.iter().enumerate() {
            let e = x[i + t];
            sr += hv * e.re;
            si += hv * e.im;
        }
        mc[i] = C32::new((sr as f64 / sumh) as f32, (si as f64 / sumh) as f32);
        m[i] = mc[i].norm();
        mmean += m[i] as f64;
        npow += (m[i] as f64) * (m[i] as f64);
    }
    mmean /= nm as f64;
    npow /= nm as f64;
    for v in m.iter_mut() {
        *v -= mmean as f32;
    }
    let mut offk = [0i64; 9];
    for k in 0..8 {
        offk[k] = off(k as f64 * 1000.0);
    }
    offk[8] = off(9000.0);
    let nc = nm - offk[7] as usize;
    let c: Vec<f32> = (0..nc)
        .map(|i| (0..8).map(|k| m[i + offk[k] as usize]).sum())
        .collect();
    let w = off(40.0).max(1) as usize;
    let np = nc / w;
    let cp: Vec<f32> = (0..np)
        .map(|b| c[b * w..b * w + w].iter().sum::<f32>() / w as f32)
        .collect();
    let dt_us = w as f64 / fs * 1e6;
    let fold_z = |gri_code: i64, f: &mut Vec<f32>| -> f64 {
        let step = gri_code as f64 * 10.0 / dt_us;
        let lb = step.floor() as usize;
        if lb < 8 || lb >= np {
            return 0.0;
        }
        let mut mm = ((np as f64 - lb as f64) / step).floor() as i64 + 1;
        while mm > 0 && ((mm - 1) as f64 * step).round() as usize + lb > np {
            mm -= 1;
        }
        if mm < 4 {
            return 0.0;
        }
        f.clear();
        f.resize(lb, 0.0);
        for i in 0..mm {
            let s0 = (i as f64 * step).round() as usize;
            for (fj, v) in f.iter_mut().zip(&cp[s0..s0 + lb]) {
                *fj += v;
            }
        }
        let (mut s1, mut s2, mut mx) = (0f64, 0f64, -1e30f64);
        for &v in f.iter() {
            s1 += v as f64;
            s2 += (v as f64) * (v as f64);
            mx = mx.max(v as f64);
        }
        let mu = s1 / lb as f64;
        let sd = (s2 / lb as f64 - mu * mu).max(1e-30).sqrt();
        (mx - mu) / sd
    };
    let mut gri = 0i64;
    let mut z_best = 0.0;
    let mut ftmp = Vec::new();
    if (40_000..=99_990).contains(&hint) {
        z_best = fold_z(hint / 10, &mut ftmp);
        if z_best >= GRI_Z_MIN {
            gri = hint;
        }
    }
    if gri == 0 {
        z_best = 0.0;
        let mut best = 0i64;
        for p in 4000..=9999 {
            let z = fold_z(p, &mut ftmp);
            if z > z_best {
                z_best = z;
                best = p;
            }
        }
        if best % 2 == 0 && best / 2 >= 4000 && fold_z(best, &mut ftmp) > 0.0 {
            let l = ftmp.len();
            let hh = l / 2;
            let mu: f64 = ftmp.iter().map(|&v| v as f64).sum::<f64>() / l as f64;
            let (mut sxy, mut sxx) = (0.0, 0.0);
            for j in 0..l {
                let u = ftmp[j] as f64 - mu;
                let v = ftmp[(j + hh) % l] as f64 - mu;
                sxy += u * v;
                sxx += u * u;
            }
            if sxx > 0.0 && sxy / sxx > 0.6 {
                best /= 2;
                z_best = fold_z(best, &mut ftmp);
            }
        }
        if best != 0 && z_best >= GRI_Z_MIN {
            gri = best * 10;
        }
    }
    res.z = z_best;
    if gri == 0 {
        return res;
    }
    // fine fold at full rate
    let step_s = gri as f64 * 1e-6 * fs;
    let lf = step_s.round() as usize;
    let mut mcount = 0i64;
    while (mcount as f64 * step_s).floor() as usize + lf + 2 <= nm {
        mcount += 1;
    }
    if mcount < 4 {
        return res;
    }
    let mut fm = vec![0f32; lf];
    for i in 0..mcount {
        let pos = i as f64 * step_s;
        let b = pos.floor() as usize;
        let f = (pos - b as f64) as f32;
        for j in 0..lf {
            fm[j] += (1.0 - f) * m[b + j] + f * m[b + j + 1];
        }
    }
    let wrap = |v: i64| v.rem_euclid(lf as i64) as usize;
    let comb = |fm: &[f32], cc: &mut Vec<f32>| {
        cc.clear();
        cc.extend((0..lf).map(|j| (0..8).map(|k| fm[wrap(j as i64 + offk[k])]).sum::<f32>()));
    };
    let mut cc = Vec::new();
    comb(&fm, &mut cc);
    let med0 = median_f32(&cc);
    let dev: Vec<f32> = cc.iter().map(|&v| (v as f64 - med0).abs() as f32).collect();
    let sig0 = (1.4826 * median_f32(&dev)).max(1e-12);
    let thr = med0 + STATION_SIGMA * sig0;
    let peel_half = off(350.0);
    let first_peak = cc.iter().fold(f32::MIN, |a, &b| a.max(b)) as f64;
    struct Raw {
        pos: f64,
        ninth: bool,
        margin: f32,
        wt: f64,
    }
    let mut raws = Vec::new();
    for _ in 0..MAX_STATIONS {
        let mut jb = 0;
        for j in 1..lf {
            if cc[j] > cc[jb] {
                jb = j;
            }
        }
        if (cc[jb] as f64) < thr || (cc[jb] as f64) < 0.05 * first_peak {
            break;
        }
        let y0 = cc[wrap(jb as i64 - 1)] as f64;
        let y1 = cc[jb] as f64;
        let y2 = cc[wrap(jb as i64 + 1)] as f64;
        let den = y0 - 2.0 * y1 + y2;
        let delta = if den.abs() > 1e-12 {
            (0.5 * (y0 - y2) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let pos = jb as f64 + delta;
        let vmean = y1 / 8.0;
        let mut v9 = f32::MIN;
        for d in -3..=3 {
            v9 = v9.max(fm[wrap(jb as i64 + offk[8] + d)]);
        }
        let sig1 = sig0 / 8f64.sqrt();
        let ninth = v9 as f64 > (0.5 * vmean).max(3.0 * sig1);
        let mut acc = C64::new(0.0, 0.0);
        let pi0 = pos.round() as i64;
        for i in 0..mcount {
            let bi = (i as f64 * step_s).round() as i64 + pi0;
            for k in 0..7 {
                let (i0, i1) = (bi + offk[k], bi + offk[k + 1]);
                if i0 < 0 || i1 >= nm as i64 {
                    continue;
                }
                let a = mc[i1 as usize];
                let b = mc[i0 as usize];
                let d = C64::new(a.re as f64, a.im as f64) * C64::new(b.re as f64, -b.im as f64);
                acc += d * d;
            }
        }
        let wt = if acc.norm() > 0.0 {
            0.5 * acc.arg()
        } else {
            0.0
        };
        raws.push(Raw {
            pos,
            ninth,
            margin: (20.0 * ((y1 - med0) / (STATION_SIGMA * sig0)).max(1e-9).log10()) as f32,
            wt,
        });
        for k in 0..if ninth { 9 } else { 8 } {
            for d in -peel_half..=peel_half {
                fm[wrap(jb as i64 + offk[k] + d)] = 0.0;
            }
        }
        comb(&fm, &mut cc);
    }
    if raws.is_empty() {
        return res;
    }
    // coherent refinement
    let q = off(2500.0);
    struct Ref {
        pos: f64,
        ninth: bool,
        margin: f32,
        code_master: bool,
        a: usize,
        acc: f64,
        second: f64,
        wt: f64,
    }
    let mut refs: Vec<Ref> = Vec::new();
    let mut qacc = vec![0f64; (2 * q + 1) as usize];
    let pat_of =
        |mst: bool, a: usize, i: i64| phase_pattern(mst, (if i & 1 == 0 { a } else { 1 - a }) == 1);
    for r in &raws {
        let pi = r.pos.round() as i64;
        let rot: Vec<C32> = (0..8)
            .map(|k| {
                let v = C64::from_polar(1.0, -(k as f64) * r.wt);
                C32::new(v.re as f32, v.im as f32)
            })
            .collect();
        let (mut best_acc, mut best_q, mut best_mst, mut best_a) = (-1.0f64, 0i64, false, 0usize);
        for mst in [false, true] {
            for a in 0..2 {
                qacc.iter_mut().for_each(|v| *v = 0.0);
                for i in 0..mcount {
                    let bi = (i as f64 * step_s).round() as i64 + pi;
                    let pat = pat_of(mst, a, i);
                    for qq in -q..=q {
                        let i0 = bi + qq;
                        if i0 < 0 || i0 + offk[7] >= nm as i64 {
                            continue;
                        }
                        let mut s = C32::new(0.0, 0.0);
                        for k in 0..8 {
                            let v = mc[(i0 + offk[k]) as usize] * rot[k];
                            if pat[k] == b'+' {
                                s += v;
                            } else {
                                s -= v;
                            }
                        }
                        qacc[(qq + q) as usize] += s.norm_sqr() as f64;
                    }
                }
                for (qi, &v) in qacc.iter().enumerate() {
                    if v > best_acc {
                        best_acc = v;
                        best_q = qi as i64 - q;
                        best_mst = mst;
                        best_a = a;
                    }
                }
            }
        }
        if best_acc <= 0.0 {
            continue;
        }
        let group_pow = |mst: bool, a: usize, pos_real: f64| -> f64 {
            let mut acc = 0.0;
            let d1 = 1000.0 * 1e-6 * fs;
            for i in 0..mcount {
                let pat = pat_of(mst, a, i);
                let t0 = i as f64 * step_s + pos_real;
                let mut s = C64::new(0.0, 0.0);
                let mut ok = true;
                for k in 0..8 {
                    let t = t0 + k as f64 * d1;
                    let i1 = t.floor() as i64;
                    if i1 < 1 || i1 + 2 >= nm as i64 {
                        ok = false;
                        break;
                    }
                    let f = (t - i1 as f64) as f32;
                    let (p0, p1, p2, p3) = (
                        mc[i1 as usize - 1],
                        mc[i1 as usize],
                        mc[i1 as usize + 1],
                        mc[i1 as usize + 2],
                    );
                    let v = (p1
                        + ((p2 - p0)
                            + ((p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3)
                                + ((p1 - p2) * 3.0 + p3 - p0) * f)
                                * f)
                            * (0.5 * f))
                        * rot[k];
                    let sg = if pat[k] == b'+' { 1.0 } else { -1.0 };
                    s += C64::new(sg * v.re as f64, sg * v.im as f64);
                }
                if ok {
                    acc += s.norm_sqr();
                }
            }
            acc
        };
        let coarse = (pi + best_q) as f64;
        let mut ys = [0f64; 17];
        let (mut fine_best, mut fine_at) = (-1.0, 0usize);
        for j in 0..17 {
            ys[j] = group_pow(best_mst, best_a, coarse + (j as f64 - 8.0) * 0.25);
            if ys[j] > fine_best {
                fine_best = ys[j];
                fine_at = j;
            }
        }
        let mut delta = (fine_at as f64 - 8.0) * 0.25;
        if fine_at > 0 && fine_at < 16 {
            let (y0, y1, y2) = (ys[fine_at - 1], ys[fine_at], ys[fine_at + 1]);
            let den = y0 - 2.0 * y1 + y2;
            if den.abs() > 1e-18 {
                delta += (0.25 * 0.5 * (y0 - y2) / den).clamp(-0.25, 0.25);
            }
        }
        let pos_fine = coarse + delta;
        let mut sec = 0.0f64;
        for mst in [false, true] {
            for a in 0..2 {
                if !(mst == best_mst && a == best_a) {
                    sec = sec.max(group_pow(mst, a, pos_fine));
                }
            }
        }
        refs.push(Ref {
            pos: pos_fine,
            ninth: r.ninth,
            margin: r.margin,
            code_master: best_mst,
            a: best_a,
            acc: group_pow(best_mst, best_a, pos_fine),
            second: sec,
            wt: r.wt,
        });
    }
    refs.sort_by(|a, b| b.acc.total_cmp(&a.acc));
    let mut kept: Vec<&Ref> = Vec::new();
    for r in &refs {
        let dup = kept.iter().any(|k| {
            let d = (r.pos - k.pos).rem_euclid(lf as f64);
            d.min(lf as f64 - d) < off(400.0) as f64
        });
        if !dup {
            kept.push(r);
        }
    }
    for r in kept {
        if !(r.acc > 0.0 && 1.0 - r.second / r.acc >= MIN_CODE_SCORE) {
            continue;
        }
        let pos = r.pos.rem_euclid(lf as f64);
        let last_cl = ((mcount - 1) & 1) as usize;
        let pw = (r.acc / mcount as f64 - 8.0 * npow).max(0.0);
        res.stations.push(Station {
            master: r.code_master,
            code_master: r.code_master,
            abs_us: pos / fs * 1e6,
            toa_us: 0.0,
            level_db: (20.0 * (pw.sqrt() / (8.0 * gain_a)).max(1e-9).log10()) as f32,
            margin_db: r.margin,
            code: if (if last_cl == 0 { r.a } else { 1 - r.a }) == 1 {
                'B'
            } else {
                'A'
            },
            code_score: (1.0 - r.second / r.acc).max(0.0) as f32,
            groups: mcount as usize,
            ninth: r.ninth,
            cfo_hz: r.wt / (TWO_PI * 1e-3),
            hyp_a: r.a,
        });
    }
    if res.stations.is_empty() {
        return res;
    }
    res.gri_us = gri;
    let mut rf: Option<usize> = None;
    for (i, s) in res.stations.iter().enumerate() {
        if s.master && rf.is_none_or(|r| s.level_db > res.stations[r].level_db) {
            rf = Some(i);
        }
    }
    if rf.is_none() {
        for (i, s) in res.stations.iter().enumerate() {
            if s.ninth && rf.is_none_or(|r| s.level_db > res.stations[r].level_db) {
                rf = Some(i);
            }
        }
    }
    res.master_found = rf.is_some();
    let ref_pos = rf.map_or(res.stations[0].abs_us, |r| res.stations[r].abs_us);
    for (i, s) in res.stations.iter_mut().enumerate() {
        s.master = rf == Some(i);
        s.toa_us = (s.abs_us - ref_pos).rem_euclid(gri as f64);
    }
    res.stations
        .sort_by(|a, b| b.master.cmp(&a.master).then(a.toa_us.total_cmp(&b.toa_us)));
    // averaged pulse of the first station
    {
        let s0 = &res.stations[0];
        let pi = (s0.abs_us / 1e6 * fs).round() as i64;
        let wt = s0.cfo_hz * TWO_PI * 1e-3;
        let (u0, u1) = (-off(50.0), off(400.0));
        res.env_start_us = -50.0;
        res.env_step_us = 1e6 / fs;
        let mut acc = vec![0f64; (u1 - u0 + 1) as usize];
        let mut used = 0usize;
        for i in 0..mcount {
            let bi = (i as f64 * step_s).round() as i64 + pi;
            if bi + u0 < 0 || bi + offk[7] + u1 >= n as i64 {
                continue;
            }
            let pat = pat_of(s0.code_master, s0.hyp_a, i);
            let mut ph = C64::new(0.0, 0.0);
            for k in 0..8 {
                let v = mc[(bi + offk[k]) as usize];
                let v = C64::new(v.re as f64, v.im as f64) * C64::from_polar(1.0, -(k as f64) * wt);
                ph += if pat[k] == b'+' { v } else { -v };
            }
            if ph.norm() < 1e-20 {
                continue;
            }
            ph /= ph.norm();
            for k in 0..8 {
                let sg = if pat[k] == b'+' { 1.0 } else { -1.0 };
                let rot = C64::from_polar(1.0, -(k as f64) * wt) * ph.conj();
                for u in u0..=u1 {
                    let xv = x[(bi + offk[k] + u) as usize];
                    acc[(u - u0) as usize] += sg * (C64::new(xv.re as f64, xv.im as f64) * rot).re;
                }
            }
            used += 1;
        }
        res.pulse_env = acc
            .iter()
            .map(|v| {
                if used > 0 {
                    (v / (used * 8) as f64) as f32
                } else {
                    0.0
                }
            })
            .collect();
    }
    res.found = true;
    res
}
