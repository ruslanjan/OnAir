// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NB-IoT cell search and decode in a block: NPSS detection at 240 ksps (the differential metric of its eleven
//! symbols, folded over the 10 ms frame, carrier offset hypotheses), timing per window of frames and the sample clock,
//! the residual carrier offset, NSSS (cell id and n_f mod 8), NPBCH (MIB-NB, 80 ms blocks combined over the 640 ms
//! period) and SIB1-NB (its repetitions combined). One carrier holds at most one cell.

use super::phy::*;
use crate::dsp::{Resampler, mix_down, resample_block};
use crate::fec::{CRC16, CRC24A, check_crc, conv_rate_recover, gold, viterbi_tb};
use onair_core::Complex32;
use std::f64::consts::PI;
use std::sync::OnceLock;

const F240: f64 = 240_000.0;
const HYP: f64 = 2500.0;
const MIN_NPSS: f32 = 3.6;
const MIN_NSSS: f32 = 2.6;
const ZERO: Complex32 = Complex32::new(0.0, 0.0);

#[derive(Clone, Debug)]
pub struct CellResult {
    pub pci: usize,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub npss_score: f32,
    pub nsss_score: f32,
    pub mib: Option<(Mib, usize, usize)>,
    pub rot14: bool,
    pub sib1: Option<Sib1>,
    pub sib1_tries: usize,
    pub level_db: f32,
    pub snr_db: f32,
}

struct Tmpl {
    c16: Vec<Complex32>,
    c128: Vec<Complex32>,
    o240: [usize; 15],
    g: [f32; 15],
    nsss: Vec<[Complex32; 132]>,
}

fn tm() -> &'static Tmpl {
    static T: OnceLock<Tmpl> = OnceLock::new();
    T.get_or_init(|| {
        let mut o240 = [0; 15];
        let mut g = [0f32; 15];
        for l in 0..14 {
            o240[l] = (sym_useful(l) as f64 / 8.0).round() as usize;
        }
        for l in 3..13 {
            g[l] = npss_cover(l) * npss_cover(l + 1);
        }
        Tmpl {
            c16: npss_symbol(16).iter().map(|v| v.conj()).collect(),
            c128: npss_symbol(128).iter().map(|v| v.conj()).collect(),
            o240,
            g,
            nsss: (0..504).map(|p| nsss_seq(p, 0)).collect(),
        }
    })
}

struct Det {
    h_hz: f64,
    phi: usize,
    score: f32,
}

fn detect240(y: &[Complex32], range_hz: f64) -> Option<Det> {
    let t = tm();
    let n = y.len();
    let o13 = t.o240[13];
    if n < 2 * 2400 + o13 + 32 {
        return None;
    }
    let mut pw = vec![0f64; n + 1];
    for i in 0..n {
        pw[i + 1] = pw[i] + y[i].norm_sqr() as f64;
    }
    let nh = (range_hz / HYP) as i64;
    let mut peaks = Vec::new();
    let mut z = vec![ZERO; n - 15];
    let mut f = vec![0f32; 2400];
    for hi in -nh..=nh {
        let h = hi as f64 * HYP;
        let tpl: Vec<Complex32> = (0..16)
            .map(|m| {
                let ph = -2.0 * PI * h * m as f64 / F240;
                t.c16[m] * Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        for (i, zv) in z.iter_mut().enumerate() {
            *zv = y[i..i + 16].iter().zip(&tpl).map(|(a, b)| a * b).sum();
        }
        f.fill(0.0);
        for i in 0..n - 16 - o13 {
            let mut s = ZERO;
            for l in 3..13 {
                s += z[i + t.o240[l]] * z[i + t.o240[l + 1]].conj() * t.g[l];
            }
            let p = pw[i + o13 + 16] - pw[i];
            f[i % 2400] += (s.norm() as f64 / (p + 1e-20)) as f32;
        }
        let pk = (0..2400)
            .max_by(|&a, &b| f[a].total_cmp(&f[b]))
            .unwrap_or(0);
        let (mut sum, mut cnt) = (0f64, 0);
        for (i, &v) in f.iter().enumerate() {
            let d = (i as i64 - pk as i64).unsigned_abs() as usize;
            if d.min(2400 - d) > 10 {
                sum += v as f64;
                cnt += 1;
            }
        }
        peaks.push((
            (f[pk] as f64 / (sum / cnt.max(1) as f64 + 1e-20)) as f32,
            pk,
        ));
    }
    let bi = (0..peaks.len()).max_by(|&a, &b| peaks[a].0.total_cmp(&peaks[b].0))?;
    let mut h = (bi as i64 - nh) as f64 * HYP;
    if bi > 0 && bi + 1 < peaks.len() {
        let (a, b, c) = (peaks[bi - 1].0, peaks[bi].0, peaks[bi + 1].0);
        let den = a - 2.0 * b + c;
        if den < 0.0 {
            h += HYP * 0.5 * ((a - c) / den) as f64;
        }
    }
    Some(Det {
        h_hz: h,
        phi: peaks[bi].1,
        score: peaks[bi].0,
    })
}

struct Aligned {
    buf: Vec<Complex32>,
    frames: usize,
    cfo_hz: f64,
    clock_ppm: f64,
}

impl Aligned {
    fn sub(&self, f: usize, sf: usize) -> &[Complex32] {
        let s = f * FRAME + sf * SUBFRAME;
        &self.buf[s..s + SUBFRAME]
    }
}

fn npss_metric(y: &[Complex32], s: i64) -> f32 {
    let t = tm();
    if s < 0 || s as usize + sym_useful(13) + NFFT > y.len() {
        return 0.0;
    }
    let s = s as usize;
    let mut z = [ZERO; 14];
    for (l, zl) in z.iter_mut().enumerate().skip(3) {
        let p = &y[s + sym_useful(l)..s + sym_useful(l) + NFFT];
        *zl = p.iter().zip(&t.c128).map(|(a, b)| a * b).sum();
    }
    (3..13)
        .map(|l| z[l] * z[l + 1].conj() * t.g[l])
        .sum::<Complex32>()
        .norm()
}

fn align(y240: &[Complex32], d: &Det) -> Option<Aligned> {
    let mut z = y240.to_vec();
    mix_down(&mut z, d.h_hz, F240, 0.0);
    let rs = Resampler::new(0.47, 14);
    let mut y1 = vec![ZERO; z.len() * 8];
    rs.run(&z, 0.0, 0.125, &mut y1);
    let n1 = y1.len();
    let p0 = (d.phi * 8 + 4) as f64;
    let (mut a0, mut l) = (p0, FRAME as f64);
    let mut pts: Vec<(f64, f64)> = Vec::new();
    let max_frames = ((n1 as f64 - p0) / FRAME as f64) as usize;
    if max_frames < 4 {
        return None;
    }
    let w = 8;
    let mut j0 = 0;
    while j0 + 2 <= max_frames {
        let jn = w.min(max_frames - j0);
        let scan = |r: i64, a0: f64, l: f64| -> (Vec<f64>, usize) {
            let mut s = vec![0f64; (2 * r + 1) as usize];
            let mut used = 0;
            for dl in -r..=r {
                let mut sum = 0.0;
                used = 0;
                for j in j0..j0 + jn {
                    let st = (a0 + l * j as f64).round() as i64 + dl;
                    if st < 0 || st as usize + sym_useful(13) + NFFT + 2 > n1 {
                        continue;
                    }
                    sum += npss_metric(&y1, st) as f64;
                    used += 1;
                }
                s[(dl + r) as usize] = sum;
            }
            (s, used)
        };
        let mut r = 20i64;
        let (mut s, used) = scan(r, a0, l);
        if used < 2 {
            j0 += w;
            continue;
        }
        let mut pk = (0..s.len())
            .max_by(|&a, &b| s[a].total_cmp(&s[b]))
            .unwrap_or(0);
        let mut sorted = s.clone();
        sorted.sort_by(|a, b| a.total_cmp(b));
        if s[pk] < 2.2 * sorted[r as usize] {
            j0 += w;
            continue;
        }
        if pts.is_empty() {
            let (w2, u2) = scan(128, a0, l);
            if u2 >= 2 {
                let p2 = (0..w2.len())
                    .max_by(|&a, &b| w2[a].total_cmp(&w2[b]))
                    .unwrap_or(0);
                if p2 > 0 && p2 < 256 && w2[p2] > s[pk] {
                    r = 128;
                    s = w2;
                    pk = p2;
                }
            }
        }
        let mut frac = 0.0;
        if pk > 0 && pk + 1 < s.len() {
            let (a, b, c) = (s[pk - 1], s[pk], s[pk + 1]);
            let den = a - 2.0 * b + c;
            if den < 0.0 {
                frac = 0.5 * (a - c) / den;
            }
        }
        let jc = j0 as f64 + 0.5 * (jn as f64 - 1.0);
        pts.push((jc, a0 + l * jc + (pk as f64 - r as f64) + frac));
        if pts.len() >= 2 {
            let n = pts.len() as f64;
            let (sx, sy) = (
                pts.iter().map(|p| p.0).sum::<f64>(),
                pts.iter().map(|p| p.1).sum::<f64>(),
            );
            let sxx = pts.iter().map(|p| p.0 * p.0).sum::<f64>();
            let sxy = pts.iter().map(|p| p.0 * p.1).sum::<f64>();
            let den = n * sxx - sx * sx;
            if den > 1e-9 {
                l = ((n * sxy - sx * sy) / den)
                    .clamp(FRAME as f64 * (1.0 - 300e-6), FRAME as f64 * (1.0 + 300e-6));
                a0 = (sy - l * sx) / n;
            }
        } else {
            a0 = pts[0].1 - l * jc;
        }
        j0 += w;
    }
    if pts.is_empty() {
        return None;
    }
    let scale = l / FRAME as f64;
    let mut a = a0 - 5.0 * SUBFRAME as f64 * scale;
    while a < 24.0 {
        a += l;
    }
    let nf = ((n1 as f64 - 40.0 - a) / l).floor();
    if nf < 4.0 {
        return None;
    }
    let nf = nf as usize;
    let mut buf = vec![ZERO; nf * FRAME];
    Resampler::new(0.47, 14).run(&y1, a, scale, &mut buf);
    Some(Aligned {
        buf,
        frames: nf,
        cfo_hz: d.h_hz,
        clock_ppm: (scale - 1.0) * 1e6,
    })
}

fn refine_cfo(al: &Aligned) -> f64 {
    let t = tm();
    let z: Vec<[Complex32; 14]> = (0..al.frames)
        .map(|f| {
            let s = al.sub(f, 5);
            let mut zz = [ZERO; 14];
            for (l, v) in zz.iter_mut().enumerate().skip(3) {
                *v = s[sym_useful(l)..sym_useful(l) + NFFT]
                    .iter()
                    .zip(&t.c128)
                    .map(|(a, b)| a * b)
                    .sum();
            }
            zz
        })
        .collect();
    let mut total = 0.0;
    for lag in [1, 5, 10] {
        let mut acc = ZERO;
        let (mut tsum, mut tn) = (0.0, 0);
        for zf in &z {
            for l in 3..14 - lag {
                let t0 = sym_useful(l) as f64 / FS;
                let t1 = sym_useful(l + lag) as f64 / FS;
                let r0 = Complex32::from_polar(1.0, (-2.0 * PI * total * t0) as f32);
                let r1 = Complex32::from_polar(1.0, (-2.0 * PI * total * t1) as f32);
                acc +=
                    zf[l] * r0 * (zf[l + lag] * r1).conj() * (npss_cover(l) * npss_cover(l + lag));
                tsum += t1 - t0;
                tn += 1;
            }
        }
        if tn == 0 || acc.norm() <= 0.0 {
            continue;
        }
        total += -(acc.arg() as f64) / (2.0 * PI * (tsum / tn as f64));
    }
    total
}

/// The cell id and n_f mod 8 of frame 0, with the score.
fn find_nsss(al: &Aligned) -> (usize, usize, f32) {
    let t = tm();
    let nf = al.frames;
    let mut c = vec![0f32; nf * 504 * 4];
    let rot = [
        Complex32::new(1.0, 0.0),
        Complex32::new(0.0, 1.0),
        Complex32::new(-1.0, 0.0),
        Complex32::new(0.0, -1.0),
    ];
    for f in 0..nf {
        let g = demod(al.sub(f, 9));
        let y: Vec<Complex32> = (0..132).map(|n| g[3 + n / 12][n % 12]).collect();
        let e: f64 = y.iter().map(|v| v.norm_sqr() as f64).sum();
        if e <= 0.0 {
            continue;
        }
        let ym: Vec<Vec<Complex32>> = (0..4)
            .map(|m| (0..132).map(|n| y[n] * rot[(m * n) % 4]).collect())
            .collect();
        for pci in 0..504 {
            let d = &t.nsss[pci];
            for m in 0..4 {
                let s: Complex32 = ym[m].iter().zip(d.iter()).map(|(a, b)| a * b.conj()).sum();
                c[(f * 504 + pci) * 4 + m] = (s.norm_sqr() as f64 / (132.0 * e)) as f32;
            }
        }
    }
    let mut sc = vec![0f32; 504 * 8];
    let mut sum = 0f64;
    let mut best = 0;
    for pci in 0..504 {
        for j0 in 0..8 {
            let s: f64 = (0..nf)
                .filter(|f| (f + j0) % 2 == 0)
                .map(|f| c[(f * 504 + pci) * 4 + ((f + j0) / 2) % 4] as f64)
                .sum();
            sc[pci * 8 + j0] = s as f32;
            sum += s;
            if s > sc[best] as f64 {
                best = pci * 8 + j0;
            }
        }
    }
    let mean = (sum - sc[best] as f64) / (504.0 * 8.0 - 1.0);
    (
        best / 8,
        best % 8,
        (sc[best] as f64 / (mean + 1e-20)) as f32,
    )
}

fn db(p: f64) -> f32 {
    (10.0 * p.max(1e-20).log10()) as f32
}

/// Search a block (rate `fs`, the carrier at `offset_hz`) for an NB-IoT cell and decode what it broadcasts.
pub fn search_decode(
    x: &[Complex32],
    fs: f64,
    offset_hz: f64,
    max_cfo_hz: f64,
) -> Option<CellResult> {
    if !(fs.is_finite() && offset_hz.is_finite()) || fs < F240 * 0.97 {
        return None;
    }
    let n_out = ((x.len() as f64 / fs * F240).floor() - 2.0).max(0.0) as usize;
    let y240 = resample_block(x, fs, F240, offset_hz, F240, 0.0, n_out, 1.0);
    let d = detect240(&y240, max_cfo_hz)?;
    if d.score.is_nan() || d.score < MIN_NPSS {
        return None;
    }
    let mut al = align(&y240, &d)?;
    let dcfo = refine_cfo(&al);
    mix_down(&mut al.buf, dcfo, FS, 0.0);
    al.cfo_hz += dcfo;
    let (pci, j0, nsss_score) = find_nsss(&al);
    if nsss_score.is_nan() || nsss_score < MIN_NSSS {
        return None;
    }
    let nf = al.frames;
    let mut cr = CellResult {
        pci,
        cfo_hz: al.cfo_hz,
        clock_ppm: al.clock_ppm,
        npss_score: d.score,
        nsss_score,
        mib: None,
        rot14: false,
        sib1: None,
        sib1_tries: 0,
        level_db: -200.0,
        snr_db: -99.0,
    };
    // NPBCH: subframe 0 of every frame; port and rotation hypotheses
    let pb_res = npbch_res(pci);
    let grids: Vec<Grid> = (0..nf).map(|f| demod(al.sub(f, 0))).collect();
    let (mut rsrp, mut nv, mut nm) = (0f64, 0f64, 0);
    let mut llr: Vec<[[Vec<f32>; 2]; 2]> = Vec::with_capacity(nf);
    for (f, g) in grids.iter().enumerate() {
        let mut per: [[Vec<f32>; 2]; 2] = Default::default();
        let rot = npbch_rotation(pci, j0 + f);
        for p in 1..=2 {
            let Some(c) = estimate_channel(g, pci, 0, p) else {
                continue;
            };
            if p == 1 {
                rsrp += c.rsrp as f64;
                nv += c.nv as f64;
                nm += 1;
            }
            for (ri, r) in [None, Some(rot.as_slice())].into_iter().enumerate() {
                demap(g, &c, &pb_res, p, r, &mut per[ri][p - 1]);
            }
        }
        llr.push(per);
    }
    if nm > 0 {
        cr.level_db = db(rsrp / nm as f64 * 12.0);
        cr.snr_db = db(rsrp / nv.max(1e-20));
    }
    let scr = gold(pci as u32, 1600);
    let groups: Vec<usize> = ((8 - j0) % 8..)
        .step_by(8)
        .take_while(|j| j + 8 <= nf)
        .collect();
    let mut found = None;
    'mib: for ri in 0..2 {
        for p in 1..=2 {
            let seg: Vec<Vec<f32>> = groups
                .iter()
                .map(|&g0| {
                    let mut s = vec![0f32; 200];
                    for t in 0..8 {
                        let v = &llr[g0 + t][ri][p - 1];
                        if v.len() == 200 {
                            for (a, b) in s.iter_mut().zip(v) {
                                *a += b;
                            }
                        }
                    }
                    s
                })
                .collect();
            for i0 in 0..8 {
                let mut g = 0;
                while g < groups.len() {
                    let mut full = vec![0f32; 1600];
                    let b_first = (i0 + g) % 8;
                    let mut g2 = g;
                    while g2 < groups.len() {
                        let b = (i0 + g2) % 8;
                        if g2 > g && b == 0 {
                            break;
                        }
                        for t in 0..200 {
                            let k = 200 * b + t;
                            full[k] += if scr[k] != 0 { -seg[g2][t] } else { seg[g2][t] };
                        }
                        g2 += 1;
                    }
                    let bits = viterbi_tb(&conv_rate_recover(&full, 50), 50);
                    if check_crc(&bits, CRC16, 16, if p == 2 { 0xFFFF } else { 0 })
                        && let Some(m) = mib_parse(&bits[..34])
                    {
                        let sfn_run = m.sfn_msb as usize * 64 + 8 * b_first;
                        let sfn0 = (sfn_run + 1024 * 2 - groups[g]) % 1024;
                        if sfn0 % 8 == j0 {
                            found = Some((m, p, sfn0));
                            cr.rot14 = ri == 1;
                            break 'mib;
                        }
                    }
                    g = g2;
                }
            }
        }
    }
    cr.mib = found;
    let Some((mib, ports, sfn0)) = found else {
        return Some(cr);
    };
    // SIB1-NB: subframe 4 of every other frame of the repetitions, combined
    let (reps, tbs) = (sib1_reps(mib.sched), sib1_tbs(mib.sched));
    if reps == 0 || tbs == 0 {
        return Some(cr);
    }
    let (step, s0) = (256 / reps, sib1_start_frame(reps, pci));
    let blocks: Vec<usize> = (0..nf.saturating_sub(14))
        .filter(|&j| (0..reps).any(|r| (sfn0 + j) % 256 == s0 + step * r))
        .collect();
    if blocks.is_empty() {
        return Some(cr);
    }
    let inband = mib.mode == INBAND_SAME || mib.mode == INBAND_DIFF;
    let hyps: Vec<(usize, usize)> = if !inband {
        vec![(0, 0)]
    } else if mib.mode == INBAND_SAME {
        vec![(ports, pci % 6)]
    } else {
        (0..6)
            .map(|sh| (if mib.num_crs == 1 { 4 } else { ports }, sh))
            .collect()
    };
    let sub4: Vec<(usize, Grid, Option<Chan>)> = blocks
        .iter()
        .flat_map(|&j| (0..8).map(move |i| j + 2 * i))
        .map(|f| {
            let g = demod(al.sub(f, 4));
            let c = estimate_channel(&g, pci, 4, ports);
            (f, g, c)
        })
        .collect();
    for (crs_ports, crs_shift) in hyps {
        let res4 = npdsch_res(pci, ports, inband, crs_ports, crs_shift);
        let nb = res4.len() * 2;
        let e_len = nb * 8;
        let mut acc = vec![0f32; e_len];
        let mut nblk = 0;
        for &j in &blocks {
            let cinit =
                (0xFFFFu32 << 14) + ((((sfn0 + j) & 1) as u32) << 13) + (4 << 9) + pci as u32;
            let c = gold(cinit, e_len);
            let mut v = Vec::with_capacity(e_len);
            let mut all = true;
            for i in 0..8 {
                match sub4.iter().find(|s| s.0 == j + 2 * i) {
                    Some((_, g, Some(ch))) => demap(g, ch, &res4, ports, None, &mut v),
                    _ => {
                        all = false;
                        break;
                    }
                }
            }
            if !all || v.len() != e_len {
                continue;
            }
            for i in 0..e_len {
                acc[i] += if c[i] != 0 { -v[i] } else { v[i] };
            }
            nblk += 1;
        }
        if nblk == 0 {
            continue;
        }
        cr.sib1_tries += 1;
        let k = tbs + 24;
        let b = viterbi_tb(&conv_rate_recover(&acc, k), k);
        if !check_crc(&b, CRC24A, 24, 0) {
            continue;
        }
        if let Some(s) = sib1_parse(&b[..tbs]) {
            cr.sib1 = Some(s);
            break;
        }
    }
    Some(cr)
}
