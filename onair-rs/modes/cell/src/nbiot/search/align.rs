// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NPSS alignment, frequency offset refinement and the NSSS search.

use super::*;

pub(super) struct Aligned {
    pub(super) buf: Vec<Complex32>,
    pub(super) frames: usize,
    pub(super) cfo_hz: f64,
    pub(super) clock_ppm: f64,
}

impl Aligned {
    pub(super) fn sub(&self, f: usize, sf: usize) -> &[Complex32] {
        let s = f * FRAME + sf * SUBFRAME;
        &self.buf[s..s + SUBFRAME]
    }
}

pub(super) fn npss_metric(y: &[Complex32], s: i64) -> f32 {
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

pub(super) fn align(y240: &[Complex32], d: &Det) -> Option<Aligned> {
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

pub(super) fn refine_cfo(al: &Aligned) -> f64 {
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
pub(super) fn find_nsss(al: &Aligned) -> (usize, usize, f32) {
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
