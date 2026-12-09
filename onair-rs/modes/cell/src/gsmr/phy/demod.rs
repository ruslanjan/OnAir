// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The burst demodulator.

use super::*;

pub(super) const L: usize = 5;

#[inline]
pub(super) fn derot(v: Complex32, k: usize) -> Complex32 {
    match k & 3 {
        0 => v,
        1 => Complex32::new(v.im, -v.re),
        2 => -v,
        _ => Complex32::new(-v.im, v.re),
    }
}

pub(super) fn invert5(m: &[[f64; L]; L]) -> Option<[[f64; L]; L]> {
    let mut a = [[0f64; 2 * L]; L];
    for i in 0..L {
        for j in 0..L {
            a[i][j] = m[i][j];
        }
        a[i][L + i] = 1.0;
    }
    for c in 0..L {
        let mut p = c;
        for r in c + 1..L {
            if a[r][c].abs() > a[p][c].abs() {
                p = r;
            }
        }
        if a[p][c].abs() < 1e-9 {
            return None;
        }
        a.swap(p, c);
        let dv = a[c][c];
        for j in 0..2 * L {
            a[c][j] /= dv;
        }
        for r in 0..L {
            if r != c {
                let f = a[r][c];
                if f != 0.0 {
                    for j in 0..2 * L {
                        a[r][j] -= f * a[c][j];
                    }
                }
            }
        }
    }
    let mut inv = [[0f64; L]; L];
    for i in 0..L {
        for j in 0..L {
            inv[i][j] = a[i][L + j];
        }
    }
    Some(inv)
}

pub struct BurstRx {
    pub ok: bool,
    pub pos: f64,
    pub snr_db: f32,
    pub llr: [f32; 148],
}

/// Finds the burst of a known training sequence near `predicted` (search_syms either side), estimates a 5-tap channel
/// on the training sequence and equalises with a max-log BCJR (soft output).
pub fn demod_burst(
    x: &[Complex32],
    predicted: f64,
    search_syms: usize,
    train: &[u8],
    train_pos: usize,
) -> BurstRx {
    let mut r = BurstRx {
        ok: false,
        pos: 0.0,
        snr_db: -99.0,
        llr: [0.0; 148],
    };
    let n = x.len() as i64;
    let tl = train.len();
    let rows = tl - (L - 1);
    let s: Vec<f32> = train
        .iter()
        .map(|&b| if b != 0 { -1.0 } else { 1.0 })
        .collect();
    let mut ata = [[0f64; L]; L];
    for m in L - 1..tl {
        for i in 0..L {
            for j in 0..L {
                ata[i][j] += (s[m - i] * s[m - j]) as f64;
            }
        }
    }
    let Some(inv) = invert5(&ata) else { return r };
    let mut pm = vec![0f32; L * rows];
    for i in 0..L {
        for m in 0..rows {
            let v: f64 = (0..L).map(|j| inv[i][j] * s[m + L - 1 - j] as f64).sum();
            pm[i * rows + m] = v as f32;
        }
    }
    if !predicted.is_finite() {
        return r;
    }
    let rr = (search_syms * SPS) as i64;
    let p0 = predicted.round() as i64;
    let last_needed = ((BURST_SYMS - 1) * SPS) as i64;
    let mut y = vec![Complex32::new(0.0, 0.0); rows];
    let (mut best_e, mut best_p) = (-1.0f64, 0i64);
    let fill = |p: i64, y: &mut Vec<Complex32>| {
        for m in 0..rows {
            let k = train_pos + (L - 1) + m;
            y[m] = derot(x[(p + (k * SPS) as i64) as usize], k);
        }
    };
    for p in p0 - rr..=p0 + rr {
        if p < 0 || p + last_needed >= n {
            continue;
        }
        fill(p, &mut y);
        let mut e = 0.0;
        for i in 0..L {
            let mut h = Complex32::new(0.0, 0.0);
            for m in 0..rows {
                h += y[m] * pm[i * rows + m];
            }
            e += h.norm_sqr() as f64;
        }
        if e > best_e {
            best_e = e;
            best_p = p;
        }
    }
    if best_e < 0.0 {
        return r;
    }
    let p = best_p;
    fill(p, &mut y);
    let mut h = [Complex32::new(0.0, 0.0); L];
    for i in 0..L {
        for m in 0..rows {
            h[i] += y[m] * pm[i * rows + m];
        }
    }
    let mut resid = 0.0f64;
    for m in 0..rows {
        let mut pr = Complex32::new(0.0, 0.0);
        for l in 0..L {
            pr += h[l] * s[m + L - 1 - l];
        }
        resid += (y[m] - pr).norm_sqr() as f64;
    }
    let hp: f64 = h.iter().map(|v| v.norm_sqr() as f64).sum();
    let nv = (resid / rows as f64).max(hp * 1e-4).max(1e-30);
    r.snr_db = (10.0 * (hp / nv).max(1e-30).log10()) as f32;
    r.pos = p as f64;
    r.ok = r.snr_db > 1.5;
    const N: usize = BURST_SYMS;
    let yy: Vec<Complex32> = (0..N)
        .map(|k| derot(x[(p + (k * SPS) as i64) as usize], k))
        .collect();
    let mut pred = [Complex32::new(0.0, 0.0); 32];
    for st in 0..16 {
        for u in 0..2 {
            let mut v = h[0] * if u != 0 { -1.0 } else { 1.0 };
            for l in 1..L {
                v += h[l] * if (st >> (l - 1)) & 1 != 0 { -1.0 } else { 1.0 };
            }
            pred[st * 2 + u] = v;
        }
    }
    const NI: f32 = -1e30;
    let mut alpha = vec![NI; (N + 1) * 16];
    let mut beta = vec![NI; (N + 1) * 16];
    let mut gam = vec![0f32; N * 32];
    let inv2 = (1.0 / nv) as f32;
    for k in 0..N {
        let forced = !(3..N - 3).contains(&k);
        for st in 0..16 {
            for u in 0..2 {
                gam[k * 32 + st * 2 + u] = if forced && u == 1 {
                    NI
                } else {
                    -(yy[k] - pred[st * 2 + u]).norm_sqr() * inv2
                };
            }
        }
    }
    alpha[0] = 0.0;
    for k in 0..N {
        for st in 0..16 {
            let a = alpha[k * 16 + st];
            if a <= NI {
                continue;
            }
            for u in 0..2 {
                let g = gam[k * 32 + st * 2 + u];
                if g <= NI {
                    continue;
                }
                let ns = ((st << 1) | u) & 15;
                let t = &mut alpha[(k + 1) * 16 + ns];
                if a + g > *t {
                    *t = a + g;
                }
            }
        }
    }
    for st in 0..16 {
        beta[N * 16 + st] = 0.0;
    }
    for k in (0..N).rev() {
        for st in 0..16 {
            let mut best = NI;
            for u in 0..2 {
                let g = gam[k * 32 + st * 2 + u];
                let b = beta[(k + 1) * 16 + (((st << 1) | u) & 15)];
                if g <= NI || b <= NI {
                    continue;
                }
                best = best.max(g + b);
            }
            beta[k * 16 + st] = best;
        }
    }
    for k in 0..N {
        let (mut m0, mut m1) = (NI, NI);
        for st in 0..16 {
            let a = alpha[k * 16 + st];
            if a <= NI {
                continue;
            }
            for u in 0..2 {
                let g = gam[k * 32 + st * 2 + u];
                let b = beta[(k + 1) * 16 + (((st << 1) | u) & 15)];
                if g <= NI || b <= NI {
                    continue;
                }
                let v = a + g + b;
                if u == 0 {
                    m0 = m0.max(v);
                } else {
                    m1 = m1.max(v);
                }
            }
        }
        let l = if m0 <= NI {
            -20.0
        } else if m1 <= NI {
            20.0
        } else {
            m0 - m1
        };
        r.llr[k] = if l.is_finite() {
            l.clamp(-20.0, 20.0)
        } else {
            0.0
        };
    }
    r
}
