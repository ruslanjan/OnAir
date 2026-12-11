// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Where the tones are when the receiver is not on the dial frequency.

use super::*;

/// The preamble is looked for this far from the dial frequency.
const REACH_HZ: f64 = 3500.0;

impl Link11Rx {
    /// The preamble is two tones 2310 Hz apart with nothing between them. When the window at `pos` shows such a
    /// pair somewhere else than at 605 and 2915 Hz, `tune` is set to where it is. True when `tune` changed.
    pub(super) fn search_tune(&mut self) -> bool {
        let a = self.pos - self.x0;
        if a < 0 || a + FAST_W > self.x.len() as i64 {
            return false;
        }
        let n = SEARCH_N;
        let mut buf = vec![Cd::default(); n];
        for (i, v) in self.x[a as usize..(a + FAST_W) as usize].iter().enumerate() {
            let w = 0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / FAST_W as f64).cos();
            buf[i] = Cd::new(v.re as f64 * w, v.im as f64 * w);
        }
        self.fft.process(&mut buf);
        let p: Vec<f64> = buf.iter().map(|v| v.norm_sqr()).collect();
        let bin = FS / n as f64;
        let hz = |k: usize| if k < n / 2 { k as f64 } else { k as f64 - n as f64 } * bin;
        let at = |f: f64| (f / bin).round().rem_euclid(n as f64) as usize;
        let peak_near = |f: f64| {
            let c = at(f) as i64;
            (-3..=3)
                .map(|d| (c + d).rem_euclid(n as i64) as usize)
                .max_by(|&x, &y| p[x].total_cmp(&p[y]))
                .unwrap_or(0)
        };
        let Some(top) = (0..n).max_by(|&x, &y| p[x].total_cmp(&p[y])) else {
            return false;
        };
        let mut sorted = p.clone();
        let mid = n / 2;
        sorted.select_nth_unstable_by(mid, |x, y| x.total_cmp(y));
        let floor = sorted[mid].max(1e-30);
        // the strongest tone is one of the two; the other is 2310 Hz above or below it
        let (up, down) = (
            peak_near(hz(top) + SYNC - DOPPLER),
            peak_near(hz(top) - (SYNC - DOPPLER)),
        );
        let low = if p[up] >= p[down] { top } else { down };
        let high = if p[up] >= p[down] { up } else { top };
        if p[low].min(p[high]) < 20.0 * floor {
            return false;
        }
        // between the bins: a parabola through the peak of the Doppler tone (in dB)
        let l = |k: usize| p[k % n].max(1e-30).ln();
        let (y0, y1, y2) = (l(low + n - 1), l(low), l(low + 1));
        let den = y0 - 2.0 * y1 + y2;
        let frac = if den < -1e-12 {
            (0.5 * (y0 - y2) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let tune = hz(low) + frac * bin - DOPPLER;
        if tune.abs() > REACH_HZ || (tune - self.tune).abs() < 20.0 {
            return false;
        }
        // the same test as a hop of the preamble, with both tones
        let (ed, es, em, en) = self.energies(self.pos, FAST_W, tune);
        let noise = en.max(1e-12);
        if ed > 8.0 * noise && es > 8.0 * noise && em < 0.2 * ed.min(es) {
            self.tune = tune;
            return true;
        }
        false
    }
}
