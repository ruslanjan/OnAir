// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Cell search and the decoding of the MIB of each cell found.

use super::*;

/// Searches a block (rate `fs`, the candidate SS_REF at `offset_hz`) for SSBs of one subcarrier spacing and decodes
/// their PBCH.
pub fn search_decode(x: &[Complex32], fs: f64, offset_hz: f64, o: &SearchOpts) -> Vec<CellResult> {
    let mut out: Vec<CellResult> = Vec::new();
    let scs = o.scs_khz as f64 * 1e3;
    let (fs_d, fs_s) = (ND as f64 * scs, NS as f64 * scs);
    if !(fs.is_finite() && offset_hz.is_finite())
        || fs < fs_s * 0.97
        || (x.len() as f64) < fs * 0.012
    {
        return out;
    }
    let c = Ctx {
        x,
        fs,
        off: offset_hz,
        scs,
        fs_s,
        nm: Numerology {
            scs_khz: o.scs_khz,
            nfft: NS,
        },
        fft: fft_plan(NS, false),
    };
    let n_d = (x.len() as f64 * fs_d / fs).floor() as usize;
    let y = resample_block(x, fs, fs_d, offset_hz, fs_d.min(130.0 * scs), 0.0, n_d, 1.0);
    let peaks = pss_peaks(&y, fs_d, scs, o.max_cfo_hz, o.min_pss_db, 10);
    let p = (PERIOD * fs_d).round() as usize;
    let to_in = fs / fs_d;
    let wlen = 4 * (NS + 18) + 2 * 40;
    let t = tpl();
    struct Anchor {
        pss: Vec<f64>,
        cfo: f64,
        noise: f64,
        ok: bool,
    }
    let mut anchors: Vec<Anchor> = Vec::new();
    for (tried, pk) in peaks.iter().enumerate() {
        if tried >= o.max_cells * 4 {
            break;
        }
        let mut at = Vec::new();
        let mut tt = pk.t;
        while tt + 4 * (ND + 9) + ND < n_d {
            at.push(tt as f64 * to_in);
            tt += p.max(1);
        }
        if at.is_empty() {
            continue;
        }
        let ts = &t.time_s[pk.nid2];
        let mut cfo = pk.cfo;
        let mut u0s = vec![40usize; at.len()];
        let mut ws: Vec<Vec<Complex32>> = vec![Vec::new(); at.len()];
        for _pass in 0..2 {
            let mut split = ZERO;
            for m in 0..at.len() {
                ws[m] = c.take(at[m] - 40.0 * fs / fs_s, cfo, wlen);
                let w = &ws[m];
                let (mut best, mut bv) = (40usize, -1f32);
                for u in 34..=46 {
                    let v = dot_conj(&w[u..u + NS], ts).norm_sqr();
                    if v > bv {
                        bv = v;
                        best = u;
                    }
                }
                u0s[m] = best;
                let c1 = dot_conj(&w[best..best + NS / 2], &ts[..NS / 2]);
                let c2 = dot_conj(&w[best + NS / 2..best + NS], &ts[NS / 2..]);
                split += c2 * c1.conj();
            }
            if split.norm() > 0.0 {
                cfo += split.arg() as f64 / (2.0 * PI * (NS / 2) as f64 / fs_s);
            }
        }
        let ss: Vec<Ssb> = (0..at.len())
            .filter_map(|m| c.ssb_at(&ws[m], u0s[m]))
            .collect();
        if ss.is_empty() {
            continue;
        }
        let d_p = pss(pk.nid2);
        let mut score = vec![0f32; 336];
        for s in &ss {
            let e: Vec<Complex32> = (0..127)
                .map(|i| s.y[2][56 + i] * (s.y[0][56 + i] * d_p[i]).conj())
                .collect();
            for (n1, sc) in score.iter_mut().enumerate() {
                let d = &t.sss[pk.nid2 * 336 + n1];
                let a: Complex32 = e.iter().zip(d.iter()).map(|(&v, &q)| v * q).sum();
                *sc += a.norm();
            }
        }
        let nid1 = score
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map_or(0, |(i, _)| i);
        let mu = score
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != nid1)
            .map(|(_, &v)| v as f64)
            .sum::<f64>()
            / 335.0;
        let sd = (score
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != nid1)
            .map(|(_, &v)| (v as f64 - mu).powi(2))
            .sum::<f64>()
            / 334.0)
            .sqrt()
            + 1e-30;
        let sig = ((score[nid1] as f64 - mu) / sd) as f32;
        if sig.is_nan() || sig < 4.5 {
            continue;
        }
        let pci = 3 * nid1 + pk.nid2;
        let mut r = CellResult {
            pci,
            nid1,
            nid2: pk.nid2,
            scs_khz: o.scs_khz,
            cfo_hz: cfo,
            pss_db: pk.db,
            sss_sig: sig,
            mib: None,
            issb_bar: 0,
            rsrp_db: -200.0,
            rsrq_db: -99.0,
            sinr_db: -99.0,
            beams: Vec::new(),
            pbch_ok: 0,
            pbch_tried: 0,
        };
        let mut dm = [0f32; 8];
        for s in &ss {
            for (i, v) in dm.iter_mut().enumerate() {
                *v += dmrs_metric(s, pci, i);
            }
        }
        let issb = dm
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map_or(0, |(i, _)| i);
        r.issb_bar = issb;
        let dm_next = dm
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != issb)
            .map(|(_, &v)| v)
            .fold(0f32, f32::max);
        let issb_sure = dm[issb] > 1.6 * dm_next;
        let d_s = sss(nid1, pk.nid2);
        // the residual carrier offset from the phase two symbols later: the SSS against the PSS, and the DMRS of
        // symbol 3 against symbol 1 (unambiguous to +-SCS / 4)
        {
            let mut acc = ZERO;
            let rr = pbch_dmrs(pci, issb);
            let mre = pbch_dmrs_res(pci);
            for s in &ss {
                for i in 0..127 {
                    acc += s.y[2][56 + i] * d_s[i] * (s.y[0][56 + i] * d_p[i]).conj();
                }
                for j in 0..60 {
                    let z1 = s.y[1][mre[j].k] * rr[j].conj();
                    let z3 = s.y[3][mre[84 + j].k] * rr[84 + j].conj();
                    acc += z3 * z1.conj();
                }
            }
            if acc.norm() > 0.0 {
                r.cfo_hz += acc.arg() as f64 / (2.0 * PI * 2.0 * (NS + 18) as f64 / fs_s);
            }
        }
        let (mut rsrp, mut rssi, mut noise) = (0f64, 0f64, 0f64);
        let dre = pbch_data_res(pci);
        let mut llr = vec![0f32; 864];
        for s in &ss {
            let ch = dmrs_channel(s, pci, issb);
            let ps: f64 = (0..127).map(|i| s.y[2][56 + i].norm_sqr() as f64).sum();
            let tot: f64 =
                s.y.iter()
                    .flat_map(|row| row.iter())
                    .map(|v| v.norm_sqr() as f64)
                    .sum();
            rsrp += (ps / 127.0 - ch.noise as f64).max(1e-15);
            rssi += tot / 4.0;
            noise += ch.noise as f64;
            if r.mib.is_some() && r.pbch_tried >= 2 {
                continue;
            }
            for (j, re) in dre.iter().enumerate() {
                let z = s.y[re.l][re.k] * ch.h[re.l][re.k].conj();
                llr[2 * j] = z.re / ch.noise;
                llr[2 * j + 1] = z.im / ch.noise;
            }
            r.pbch_tried += 1;
            if let Some(m) = pbch_decode(&llr, pci, issb, 8) {
                if r.mib.is_none() {
                    r.mib = Some(m);
                }
                r.pbch_ok += 1;
            }
        }
        let k = ss.len() as f64;
        rsrp /= k;
        rssi /= k;
        noise /= k;
        r.rsrp_db = (10.0 * rsrp.log10()) as f32;
        r.rsrq_db = (10.0 * (20.0 * rsrp / rssi.max(1e-15)).log10()) as f32;
        r.sinr_db = (10.0 * (rsrp / noise.max(1e-15)).log10()) as f32;
        let mut an = Anchor {
            pss: Vec::new(),
            cfo: 0.0,
            noise: 1.0,
            ok: false,
        };
        if let Some(m) = &r.mib {
            an.ok = true;
            an.cfo = cfo;
            an.noise = noise;
            an.pss = (0..at.len())
                .map(|m| at[m] + (u0s[m] as f64 - 40.0) * fs / fs_s)
                .collect();
            r.beams.push(Beam {
                ssb_idx: m.ssb_idx as i32,
                rsrp_db: r.rsrp_db,
            });
        } else if issb_sure {
            r.beams.push(Beam {
                ssb_idx: -1 - issb as i32,
                rsrp_db: r.rsrp_db,
            });
        }
        // another peak of the same cell (another beam) joins it
        if let Some(qi) = out.iter().position(|q| q.pci == r.pci) {
            if an.ok && (!anchors[qi].ok || r.rsrp_db > out[qi].rsrp_db) {
                anchors[qi] = an;
            }
            let q = &mut out[qi];
            if let Some(b0) = r.beams.first()
                && !q.beams.iter().any(|b| b.ssb_idx == b0.ssb_idx)
            {
                q.beams.push(*b0);
            }
            if r.rsrp_db > q.rsrp_db && (r.mib.is_some() || q.mib.is_none()) {
                let beams = std::mem::take(&mut q.beams);
                *q = r;
                q.beams = beams;
            } else if q.mib.is_none() && r.mib.is_some() {
                q.mib = r.mib;
                q.issb_bar = r.issb_bar;
            }
        } else if r.mib.is_some() || sig >= 6.0 {
            out.push(r);
            anchors.push(an);
        }
        if out.len() >= o.max_cells {
            break;
        }
    }
    // the other SSBs of every decoded cell, at the places the burst gives them: their PSS and SSS power, coherent over
    // 16 subcarriers and averaged over the periods
    for (q, an) in out.iter_mut().zip(&anchors) {
        let Some(mib) = q.mib else { continue };
        if !an.ok {
            continue;
        }
        let lm = if mib.lmax == 4 && q.issb_bar >= 4 {
            4
        } else {
            8
        };
        let i0 = mib.ssb_idx;
        let Some(l0) = ssb_first_symbol(i0, lm) else {
            continue;
        };
        let d_p = pss(q.nid2);
        let d_s = sss(q.nid1, q.nid2);
        let ts = &t.time_s[q.nid2];
        for j in 0..lm {
            if j == i0 || q.beams.iter().any(|b| b.ssb_idx == j as i32) {
                continue;
            }
            let Some(lj) = ssb_first_symbol(j, lm) else {
                continue;
            };
            let dj = ((c.nm.sym_start(lj) + c.nm.cp_len(lj)) as f64
                - (c.nm.sym_start(l0) + c.nm.cp_len(l0)) as f64)
                * fs
                / fs_s;
            let (mut pw, mut np) = (0f64, 0usize);
            for &t0 in &an.pss {
                let w = c.take(t0 + dj - 40.0 * fs / fs_s, an.cfo, wlen);
                let (mut best, mut bv) = (40usize, -1f32);
                for u in 38..=42 {
                    let v = dot_conj(&w[u..u + NS], ts).norm_sqr();
                    if v > bv {
                        bv = v;
                        best = u;
                    }
                }
                let Some(s) = c.ssb_at(&w, best) else {
                    continue;
                };
                for b0 in (0..127).step_by(16) {
                    let len = 16.min(127 - b0);
                    let (mut a, mut e) = (ZERO, ZERO);
                    for i in b0..b0 + len {
                        a += s.y[0][56 + i] * d_p[i];
                        e += s.y[2][56 + i] * d_s[i];
                    }
                    pw += (a.norm_sqr() + e.norm_sqr()) as f64 / (len * len) as f64
                        - an.noise / len as f64 * 2.0;
                    np += 2;
                }
            }
            if np == 0 {
                continue;
            }
            pw /= np as f64;
            if pw > an.noise * 0.125 {
                q.beams.push(Beam {
                    ssb_idx: j as i32,
                    rsrp_db: (10.0 * pw.log10()) as f32,
                });
            }
        }
    }
    for q in out.iter_mut() {
        // beams known from their DMRS index only: the SSB index under the cell's Lmax (dropped when no MIB gave it)
        let mut bs: Vec<Beam> = Vec::new();
        for b in &q.beams {
            let mut v = *b;
            if v.ssb_idx < 0 {
                let Some(m) = q.mib else { continue };
                let ib = -1 - v.ssb_idx;
                v.ssb_idx = if m.lmax == 4 { ib & 3 } else { ib };
            }
            if let Some(o2) = bs.iter_mut().find(|o2| o2.ssb_idx == v.ssb_idx) {
                o2.rsrp_db = o2.rsrp_db.max(v.rsrp_db);
            } else {
                bs.push(v);
            }
        }
        bs.sort_by_key(|b| b.ssb_idx);
        q.beams = bs;
    }
    out
}
