// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One signal of a burst: the narrow and FSK paths, the tone marks and the folding of trains.

use super::*;

impl<'a> Demod<'a> {
    /// A burst that the standard envelope did not give to any protocol is sliced again with narrower ones (40 / 80 / 160 us
    /// boxcars of the carrier); the protocols' own checks accept or refuse the result.
    pub(super) fn narrow_try(&self, out: &mut Vec<Found>) -> bool {
        if !self.fe.narrow_retry {
            return false;
        }
        let m = self.m;
        let y = &self.y;
        let (mut ar, mut ai) = (0f64, 0f64);
        for k in 1..m {
            let a = y[k] * y[k - 1].conj();
            ar += a.re as f64;
            ai += a.im as f64;
        }
        let fe = ai.atan2(ar) * self.rd / (2.0 * PI);
        let z: Vec<(f64, f64)> = (0..m)
            .map(|k| {
                let a = -2.0 * PI * fe / self.rd * k as f64;
                let (c, s) = (a.cos(), a.sin());
                let (re, im) = (y[k].re as f64, y[k].im as f64);
                (re * c - im * s, re * s + im * c)
            })
            .collect();
        for us_n in [40.0, 80.0, 160.0] {
            let w1n = ((self.rd * us_n * 1e-6).round() as usize).max(2);
            let mut a = vec![0f32; m];
            let (mut cr, mut ci) = (0f64, 0f64);
            for k in 0..m {
                cr += z[k].0;
                ci += z[k].1;
                if k >= w1n {
                    cr -= z[k - w1n].0;
                    ci -= z[k - w1n].1;
                }
                a[k] = ((cr * cr + ci * ci).sqrt() / (k + 1).min(w1n) as f64) as f32;
            }
            let mut mg = vec![0f32; m];
            let mut acc = 0f64;
            for k in 0..m {
                acc += a[k] as f64;
                if k >= self.w2 {
                    acc -= a[k - self.w2] as f64;
                }
                mg[k] = (acc / (k + 1).min(self.w2) as f64) as f32;
            }
            let Some(s2) = self.slice(&mg) else { continue };
            let (n2, f2, l2, p2) = self.span(&s2);
            if n2 < 10 {
                continue;
            }
            let mut t2 = train_of(&s2, f2, l2, self.us, false);
            fold(&mut t2, self.rd);
            let r2 = decode(&t2);
            if r2.is_empty() {
                continue;
            }
            self.emit(t2, r2, self.fc + fe, p2, 0.0, out);
            return true;
        }
        false
    }

    /// FSK: the carrier stays up and the frequency takes two values. `min_frac`: the share of the burst the envelope must hold up
    /// (0.5 on the second try, with the dropouts of a weak carrier bridged, handing on only what a protocol reads).
    pub(super) fn fsk_path(&self, min_frac: f64, need_decode: bool, out: &mut Vec<Found>) -> bool {
        let m = self.m;
        let y = &self.y;
        let Some(mut st) = self.slice(&self.mag_w) else {
            return false;
        };
        let (n_on, first, last, p_on) = self.span(&st);
        if n_on < 10 || (n_on as f64) / ((last - first + 1) as f64) < min_frac {
            return false;
        }
        if min_frac < 0.9 {
            st[first..=last].fill(1); // the dropouts of a weak carrier are not gaps
        }
        let mut f0 = vec![0f32; m];
        for k in 1..m {
            f0[k] = (y[k] * y[k - 1].conj()).arg();
        }
        {
            // median of three: the discriminator's clicks at low C/N are single samples
            let g = f0.clone();
            for k in 1..m.saturating_sub(1) {
                f0[k] = g[k - 1].min(g[k]).max(g[k - 1].max(g[k]).min(g[k + 1]));
            }
        }
        let mut fr = vec![0f32; m];
        let mut mid = 0f32;
        let mut dev_hz = 0f32;
        let mut fw = 3usize;
        let mut chip_len = 0usize;
        let mut fsk = false;
        for pass in 0..2 {
            let mut acc = 0f64;
            for k in 0..m {
                acc += f0[k] as f64;
                if k >= fw {
                    acc -= f0[k - fw] as f64;
                }
                fr[k] = (acc / fw as f64) as f32;
            }
            let v: Vec<f32> = (first + fw..=last)
                .filter(|&k| k < m && st[k] != 0)
                .map(|k| fr[k])
                .collect();
            if v.len() <= 20 {
                break;
            }
            let mut sv = v.clone();
            sv.sort_by(|a, b| a.total_cmp(b));
            let (mut c1, mut c2) = (sv[sv.len() / 10], sv[sv.len() * 9 / 10]);
            for _ in 0..12 {
                let md = 0.5 * (c1 + c2);
                let (mut a, mut b, mut na, mut nb) = (0f64, 0f64, 0usize, 0usize);
                for &q in &v {
                    if q < md {
                        a += q as f64;
                        na += 1;
                    } else {
                        b += q as f64;
                        nb += 1;
                    }
                }
                if na > 0 {
                    c1 = (a / na as f64) as f32;
                }
                if nb > 0 {
                    c2 = (b / nb as f64) as f32;
                }
            }
            mid = 0.5 * (c1 + c2);
            dev_hz = ((c2 - c1) as f64 * self.rd / (4.0 * PI)) as f32;
            fsk = dev_hz > 4e3;
            if !fsk || pass == 1 {
                break;
            }
            let mut runs = Vec::new();
            let mut a = first;
            for k in first + 1..=last {
                if (fr[k] > mid) != (fr[k - 1] > mid) {
                    runs.push(k - a);
                    a = k;
                }
            }
            if runs.len() < 8 {
                break;
            }
            runs.sort_unstable();
            let med = runs[runs.len() / 2];
            let big: Vec<usize> = runs.iter().copied().filter(|&r| r * 10 >= med).collect();
            let chip = if big.is_empty() {
                3
            } else {
                big[big.len() / 4]
            };
            chip_len = chip;
            let nfw = (chip / 3).clamp(1, 64);
            if nfw == fw {
                break;
            }
            fw = nfw;
        }
        if !fsk {
            return false;
        }
        let dl = fw / 2;
        let mark = |j: usize| fr[(j + dl).min(m - 1)] > mid;
        let mut mk2: Option<Vec<u8>> = None;
        let split = (SPLIT_SEC * self.rd) as usize;
        let mut any = false;
        let mut k = first;
        while k <= last {
            let mut e = k;
            let mut off_run = 0;
            while e <= last {
                if st[e] == 0 {
                    off_run += 1;
                    if off_run > split {
                        break;
                    }
                } else {
                    off_run = 0;
                }
                e += 1;
            }
            let end = e - off_run;
            let mut t = Train {
                fsk: true,
                p: Vec::new(),
            };
            push_runs(&mut t, k, end, self.us, mark);
            fold(&mut t, self.rd);
            let mut rs = decode(&t);
            if self.fe.narrow_retry && chip_len >= 4 && rs.is_empty() {
                let marks = mk2.get_or_insert_with(|| self.tone_marks(mid, dev_hz, chip_len));
                let mut u = Train {
                    fsk: true,
                    p: Vec::new(),
                };
                push_runs(&mut u, k, end, self.us, |j| marks[j] != 0);
                fold(&mut u, self.rd);
                let ru = decode(&u);
                if !ru.is_empty() {
                    t = u;
                    rs = ru;
                }
            }
            if !need_decode || !rs.is_empty() {
                if t.p.len() >= 3 {
                    any = true;
                }
                self.emit(t, rs, self.fc, p_on, dev_hz, out);
            }
            k = e;
            while k <= last && st[k] == 0 {
                k += 1;
            }
        }
        if need_decode { any } else { true }
    }

    /// The chips judged by the energy at the upper tone against the lower one over half a chip (noncoherent matched detection).
    pub(super) fn tone_marks(&self, mid: f32, dev_hz: f32, chip_len: usize) -> Vec<u8> {
        let m = self.m;
        let sep = dev_hz as f64 * 4.0 * PI / self.rd;
        let wh = mid as f64 + 0.5 * sep;
        let wl = mid as f64 - 0.5 * sep;
        let w = (chip_len / 2).max(2);
        let mut ph = vec![(0f64, 0f64); m + 1];
        let mut pl = vec![(0f64, 0f64); m + 1];
        for k in 0..m {
            let (re, im) = (self.y[k].re as f64, self.y[k].im as f64);
            let (ch, sh) = ((-wh * k as f64).cos(), (-wh * k as f64).sin());
            let (cl, sl) = ((-wl * k as f64).cos(), (-wl * k as f64).sin());
            ph[k + 1] = (ph[k].0 + re * ch - im * sh, ph[k].1 + re * sh + im * ch);
            pl[k + 1] = (pl[k].0 + re * cl - im * sl, pl[k].1 + re * sl + im * cl);
        }
        (0..m)
            .map(|j| {
                let a = j.saturating_sub(w / 2);
                let b = (a + w).min(m);
                let eh = (ph[b].0 - ph[a].0).powi(2) + (ph[b].1 - ph[a].1).powi(2);
                let el = (pl[b].0 - pl[a].0).powi(2) + (pl[b].1 - pl[a].1).powi(2);
                u8::from(eh > el)
            })
            .collect()
    }
}

/// Mark and space runs between `k` and `end` (the train starts at the first mark).
pub(super) fn push_runs(
    t: &mut Train,
    k: usize,
    end: usize,
    us: f64,
    mark: impl Fn(usize) -> bool,
) {
    let mut j = k;
    while j < end && !mark(j) {
        j += 1;
    }
    while j < end {
        let a = j;
        while j < end && mark(j) {
            j += 1;
        }
        let pl = j - a;
        let a = j;
        while j < end && !mark(j) {
            j += 1;
        }
        t.push((pl as f64 * us) as f32, ((j - a) as f64 * us) as f32);
    }
}

/// Noise splits a pulse or a gap with a sliver of the other state. The shortest real element is found from the train itself (the
/// quarter point of the lengths, slivers under a tenth of the median left out), and anything under a third of it is merged into
/// its neighbours.
pub fn fold(t: &mut Train, rd: f64) {
    if t.p.len() < 4 {
        return;
    }
    let mut d: Vec<f32> = Vec::with_capacity(t.p.len() * 2);
    for q in &t.p {
        d.push(q.pulse_us);
        d.push(q.gap_us);
    }
    let Some(last) = d.pop() else { return };
    let mut s = d.clone();
    s.sort_by(|a, b| a.total_cmp(b));
    let med = s[s.len() / 2];
    let big: Vec<f32> = s.iter().copied().filter(|&v| v >= 0.1 * med).collect();
    if big.is_empty() {
        return;
    }
    let thr = ((2.5e6 / rd) as f32).max(big[big.len() / 4] / 3.0);
    // the C++ erase loop as one pass: an element under thr is merged with the next into the one before
    let mut o: Vec<f32> = Vec::with_capacity(d.len());
    let mut i = 0;
    while i < d.len() {
        if !o.is_empty() && i + 1 < d.len() && d[i] < thr {
            let x = d[i] + d[i + 1];
            if let Some(p) = o.last_mut() {
                *p += x;
            }
            i += 2;
        } else {
            o.push(d[i]);
            i += 1;
        }
    }
    let mut d = o;
    if d.len() >= 2 && d[0] < thr {
        d.drain(..2);
    }
    d.push(last);
    let mut p = Vec::with_capacity(d.len() / 2);
    for c in d.chunks_exact(2) {
        p.push(super::super::slice::Pulse {
            pulse_us: c[0],
            gap_us: c[1],
        });
    }
    t.p = p;
}
