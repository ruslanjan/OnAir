// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The spectrum stage of the SSB scanner (port of `findCandidates` of
//! `scanner.cpp`): Welch spectrum, DC spike removal, 250 Hz smoothing, a
//! decayed max-hold, the occupied bands, their strength and their tilt.

use super::dsp::{fft, hann, median_of};
use super::scanner::{CARRIER_TO_EDGE, Cand};
use super::{Cf, Scanner, Side, convention_side};

impl Scanner {
    pub(super) fn find_candidates(&mut self) -> (Vec<Cand>, f64) {
        let (rate, win_n, o) = (self.rate, self.win.len(), &self.o);
        let mut n = 1024usize;
        while (n as f64) < rate / 45.0 && n < o.max_fft {
            n <<= 1;
        }
        while n > win_n && n > 256 {
            n >>= 1;
        }
        let nb = (win_n / n).clamp(1, o.max_fft_blocks.max(1));
        let bin_hz = rate / n as f64;
        let wnd = hann(n);
        let w2: f64 = wnd.iter().map(|&v| f64::from(v) * f64::from(v)).sum();
        let mut p = vec![0.0f64; n];
        let mut buf = vec![Cf::new(0.0, 0.0); n];
        for b in 0..nb {
            let s0 = if nb == 1 {
                0
            } else {
                b * (win_n - n) / (nb - 1)
            };
            for i in 0..n {
                buf[i] = self.win[s0 + i] * wnd[i];
            }
            fft(&mut buf);
            for i in 0..n {
                p[i] += f64::from(buf[i].norm_sqr());
            }
        }
        let scale = nb as f64 * n as f64 * w2;
        // ascending frequency: index j is f = (j - n/2) * bin_hz
        let mut q: Vec<f64> = (0..n).map(|j| p[(j + n / 2) % n] / scale).collect();
        let h = ((o.dc_guard_hz / bin_hz).ceil() as usize).max(1);
        if n / 2 > h + 3 {
            let v = 0.5 * (q[n / 2 - h - 2] + q[n / 2 + h + 2]);
            q[n / 2 - h..=n / 2 + h].fill(v);
        }
        let sm = ((250.0 / bin_hz).round() as usize).max(1) | 1;
        let mut pre = vec![0.0f64; n + 1];
        for j in 0..n {
            pre[j + 1] = pre[j] + q[j];
        }
        let s_cur: Vec<f64> = (0..n)
            .map(|j| {
                let (a, e) = (j.saturating_sub(sm / 2), (j + sm / 2 + 1).min(n));
                (pre[e] - pre[a]) / (e - a) as f64
            })
            .collect();
        let floor = median_of(&s_cur);
        self.noise_db = 10.0 * (floor + 1e-30).log10();
        let noise_chan = 10.0 * (floor * 6400.0 / bin_hz + 1e-30).log10();
        let decay = 10f64.powf(-0.06);
        if self.held.len() != n {
            self.held = s_cur.clone();
        } else {
            for k in 0..n {
                self.held[k] = s_cur[k].max(self.held[k] * decay);
            }
        }
        let s = &self.held;
        let thr = floor * 10f64.powf(o.min_snr_db / 10.0);
        let gap = ((400.0 / bin_hz) as usize).max(1);
        let freq_of = |j: f64| (j - (n / 2) as f64) * bin_hz;
        let mut res = Vec::new();
        let mut j = 0;
        while j < n {
            if s[j] < thr {
                j += 1;
                continue;
            }
            let (a, mut e, mut miss) = (j, j, 0);
            for k in j..n {
                if s[k] >= thr {
                    e = k;
                    miss = 0;
                } else {
                    miss += 1;
                    if miss > gap {
                        break;
                    }
                }
            }
            j = e + 1;
            let pk = (a..=e).max_by(|&x, &y| s[x].total_cmp(&s[y])).unwrap_or(a);
            let thr_e = thr.max(s[pk] * 3.2e-3);
            let (mut lo, mut hi) = (pk, pk);
            let mut ms = 0;
            let mut k = pk;
            while k > a && ms <= gap {
                if s[k - 1] >= thr_e {
                    lo = k - 1;
                    ms = 0;
                } else {
                    ms += 1;
                }
                k -= 1;
            }
            ms = 0;
            k = pk;
            while k < e && ms <= gap {
                if s[k + 1] >= thr_e {
                    hi = k + 1;
                    ms = 0;
                } else {
                    ms += 1;
                }
                k += 1;
            }
            let cross = |inn: usize, out: usize| {
                let (a1, b1) = (s[inn], s[out]);
                let t = if a1 > b1 {
                    (a1 / thr_e).ln() / (a1 / b1.max(1e-30)).ln()
                } else {
                    0.0
                };
                inn as f64 + (out as f64 - inn as f64) * t.clamp(0.0, 1.0)
            };
            let low_idx = if lo > 0 { cross(lo, lo - 1) } else { lo as f64 };
            let high_idx = if hi + 1 < n {
                cross(hi, hi + 1)
            } else {
                hi as f64
            };
            let (low, high) = (freq_of(low_idx), freq_of(high_idx));
            let bw = high - low;
            if bw < o.min_bw_hz * 0.8 || bw > o.max_bw_hz * 1.15 {
                continue;
            }
            if low < -rate / 2.0 + o.edge_guard_hz || high > rate / 2.0 - o.edge_guard_hz {
                continue;
            }
            let (k0, k1) = (
                low_idx.floor().max(0.0) as usize,
                (high_idx.ceil() as usize).min(n - 1),
            );
            let ps: f64 = q[k0..=k1].iter().sum();
            let pn = floor * (k1 - k0 + 1) as f64;
            let snr = 10.0 * ((ps - pn) / pn).max(1e-3).log10();
            let level = 10.0 * (ps + 1e-30).log10();
            // the end with more energy is the carrier side
            let third = bw / 3.0;
            let (mut pl, mut ph) = (0.0, 0.0);
            for (k, &v) in s.iter().enumerate() {
                let f = freq_of(k as f64);
                if f >= low && f < low + third {
                    pl += v;
                }
                if f > high - third && f <= high {
                    ph += v;
                }
            }
            pl = (pl - floor * third / bin_hz).max(1e-30);
            ph = (ph - floor * third / bin_hz).max(1e-30);
            let tilt = 10.0 * (pl / ph).log10();
            let mut vote = (tilt / 8.0).clamp(-1.0, 1.0);
            if o.use_convention {
                vote += match convention_side(self.centre + 0.5 * (low + high)) {
                    Side::Usb => 0.25,
                    Side::Lsb => -0.25,
                    Side::Unknown => 0.0,
                };
            }
            res.push(Cand {
                low,
                high,
                bw,
                snr,
                level,
                vote,
                dial_u: self.centre + low - CARRIER_TO_EDGE,
                dial_l: self.centre + high + CARRIER_TO_EDGE,
            });
        }
        (res, noise_chan)
    }
}
