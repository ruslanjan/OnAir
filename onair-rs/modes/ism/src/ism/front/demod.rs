// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One signal of a burst: the demodulator, the OOK slicer and the pulse trains.

use super::*;

/// The analysis of one signal of one burst at the decimated rate.
pub(super) struct Demod<'a> {
    pub(super) fe: &'a FrontEnd,
    pub(super) y: Vec<Complex32>,
    pub(super) m: usize,
    pub(super) rd: f64,
    pub(super) w2: usize,
    pub(super) skip: usize,
    pub(super) head: usize,
    pub(super) tail: usize,
    pub(super) noise_p: f64,
    pub(super) us: f64,
    pub(super) fc: f64,
    pub(super) sec: f64,
    pub(super) mag_w: Vec<f32>,
    pub(super) mag_n: Vec<f32>,
}

/// Pulses from an on / off state between `first` and `last`.
pub(super) fn train_of(st: &[u8], first: usize, last: usize, us: f64, fsk: bool) -> Train {
    let mut t = Train { fsk, p: Vec::new() };
    let mut j = first;
    while j <= last {
        let a = j;
        while j <= last && st[j] != 0 {
            j += 1;
        }
        let pl = j - a;
        let a = j;
        while j <= last && st[j] == 0 {
            j += 1;
        }
        let g = if j > last {
            1e6
        } else {
            ((j - a) as f64 * us) as f32
        };
        t.push((pl as f64 * us) as f32, g);
    }
    t
}

impl<'a> Demod<'a> {
    pub(super) fn new(fe: &'a FrontEnd, y: Vec<Complex32>, fc: f64, s0: u64) -> Demod<'a> {
        let m = y.len();
        let rd = fe.rd;
        let w1 = ((rd * 20e-6).round() as usize).max(2);
        let w2 = ((rd * 8e-6).round() as usize).max(1);
        // the wide envelope: |y| over 8 us; the narrow one: a 20 us complex average, then its magnitude over 8 us
        let mut mag_w = vec![0f32; m];
        let mut mag_n = vec![0f32; m];
        {
            let (mut car, mut cai) = (0f64, 0f64);
            let mut a = vec![0f32; m];
            let mut b = vec![0f32; m];
            for k in 0..m {
                car += y[k].re as f64;
                cai += y[k].im as f64;
                if k >= w1 {
                    car -= y[k - w1].re as f64;
                    cai -= y[k - w1].im as f64;
                }
                a[k] = ((car * car + cai * cai).sqrt() / (k + 1).min(w1) as f64) as f32;
                b[k] = y[k].norm();
            }
            let (mut acc_a, mut acc_b) = (0f64, 0f64);
            for k in 0..m {
                acc_a += a[k] as f64;
                acc_b += b[k] as f64;
                if k >= w2 {
                    acc_a -= a[k - w2] as f64;
                    acc_b -= b[k - w2] as f64;
                }
                let nn = (k + 1).min(w2) as f64;
                mag_n[k] = (acc_a / nn) as f32;
                mag_w[k] = (acc_b / nn) as f32;
            }
        }
        let head = (m / 4).min((0.8 * PRE_SEC * rd) as usize);
        let tail = (m / 4).min((0.8 * POST_SEC * rd) as usize);
        let skip = 12 + w1;
        let mut noise_p = 1e-20;
        if head > skip {
            let hp: f64 = y[skip..head].iter().map(|v| v.norm_sqr() as f64).sum();
            noise_p = (hp / (head - skip) as f64).max(1e-20);
        }
        Demod {
            fe,
            y,
            m,
            rd,
            w2,
            skip,
            head,
            tail,
            noise_p,
            us: 1e6 / rd,
            fc,
            sec: s0 as f64 / fe.rate,
            mag_w,
            mag_n,
        }
    }

    /// On / off: levels from the noise before (and after) the burst and the middle of the samples clearly above it, a 2-sample
    /// debounce.
    pub(super) fn slice(&self, mag: &[f32]) -> Option<Vec<u8>> {
        let m = self.m;
        let stats = |a: usize, b: usize| {
            let (mut s1, mut s2) = (0f64, 0f64);
            for &v in &mag[a..b] {
                s1 += v as f64;
                s2 += v as f64 * v as f64;
            }
            let mean = s1 / (b - a) as f64;
            (mean, (s2 / (b - a) as f64 - mean * mean).max(0.0).sqrt())
        };
        let (mut lo, mut sd) = stats(self.skip, self.head);
        if self.tail > 16 {
            let (l2, s2) = stats(m - self.tail, m);
            if l2 < lo {
                lo = l2;
                sd = s2;
            }
        }
        let mut sm: Vec<f32> = mag
            .iter()
            .copied()
            .filter(|&v| v as f64 > lo + 6.0 * sd + 1e-12)
            .collect();
        if sm.len() < 20 {
            return None;
        }
        let mid = sm.len() / 2;
        let (_, hi, _) = sm.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let hi = *hi as f64;
        if hi.is_nan() || hi <= lo * 1.6 {
            return None;
        }
        let on = (lo + 0.55 * (hi - lo)) as f32;
        let off = (lo + 0.45 * (hi - lo)) as f32;
        let mut st = vec![0u8; m];
        let (mut s, mut cand, mut run) = (0u8, 0u8, 0usize);
        for k in 0..m {
            let want = if s != 0 {
                u8::from(mag[k] >= off)
            } else {
                u8::from(mag[k] > on)
            };
            if want != s {
                if want == cand {
                    run += 1;
                } else {
                    cand = want;
                    run = 1;
                }
                if run >= 2 {
                    s = want;
                    for b in 0..run {
                        st[k - b] = s;
                    }
                    run = 0;
                    continue;
                }
            } else {
                run = 0;
            }
            st[k] = s;
        }
        Some(st)
    }

    /// (samples on, first, last, mean power while on)
    pub(super) fn span(&self, st: &[u8]) -> (usize, usize, usize, f64) {
        let (mut n, mut first, mut last, mut p) = (0usize, self.m, 0usize, 0f64);
        for k in 0..self.m {
            if st[k] != 0 {
                first = first.min(k);
                last = k;
                n += 1;
                p += self.y[k].norm_sqr() as f64;
            }
        }
        if n > 0 {
            p /= n as f64;
        }
        (n, first, last, p)
    }

    pub(super) fn db(p: f64) -> f32 {
        (10.0 * p.max(1e-20).log10()) as f32
    }

    pub(super) fn emit(
        &self,
        t: Train,
        readings: Vec<Reading>,
        off: f64,
        p_on: f64,
        dev: f32,
        out: &mut Vec<Found>,
    ) {
        if t.p.len() < 3 {
            return;
        }
        out.push(Found {
            train: t,
            readings,
            offset_hz: off,
            rssi_db: Self::db(p_on),
            snr_db: Self::db(p_on / self.noise_p),
            dev_hz: dev,
            sec: self.sec,
        });
    }

    pub(super) fn run(&self, out: &mut Vec<Found>) {
        if self.head < self.skip + 16 {
            return;
        }
        if self.fsk_path(0.9, false, out) {
            return;
        }
        let retry = self.fe.narrow_retry;
        let Some(st) = self.slice(&self.mag_n) else {
            if !self.narrow_try(out) && retry {
                self.fsk_path(0.5, true, out);
            }
            return;
        };
        let (n_on, first, last, p_on) = self.span(&st);
        if n_on < 10 {
            if !self.narrow_try(out) && retry {
                self.fsk_path(0.5, true, out);
            }
            return;
        }
        let mut t = train_of(&st, first, last, self.us, false);
        fold(&mut t, self.rd);
        let rs = decode(&t);
        if rs.is_empty() {
            // a fast ASK (EnOcean: 8 us chips) is smeared by the narrow envelope: slice the channel envelope itself and keep that
            // train only when a protocol reads it
            let mut mag_f = vec![0f32; self.m];
            mag_f[0] = self.y[0].norm();
            for k in 1..self.m {
                mag_f[k] = 0.5 * (self.y[k].norm() + self.y[k - 1].norm());
            }
            if let Some(st2) = self.slice(&mag_f) {
                let (n2, f2, l2, _) = self.span(&st2);
                if n2 >= 10 {
                    let mut t2 = train_of(&st2, f2, l2, self.us, false);
                    fold(&mut t2, self.rd);
                    let r2 = decode(&t2);
                    if !r2.is_empty() {
                        self.emit(t2, r2, self.fc, p_on, 0.0, out);
                        return;
                    }
                }
            }
            if self.narrow_try(out) || (retry && self.fsk_path(0.5, true, out)) {
                return;
            }
        }
        self.emit(t, rs, self.fc, p_on, 0.0, out);
    }
}
