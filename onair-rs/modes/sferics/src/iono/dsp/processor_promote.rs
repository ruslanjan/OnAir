// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Processor {
    pub(super) fn promote(&mut self, ri: usize, tz: f64, count: i32, snr_sum: f64) {
        let mut t0abs = self.t_abs(tz);
        if self.locked {
            let rr = t0abs.round();
            t0abs = if (t0abs - rr).abs() < 0.05 {
                rr
            } else {
                t0abs - 0.002
            };
        } else {
            t0abs -= 0.002;
        }
        let t0 = t0abs - self.origin;
        if self
            .sweeps
            .iter()
            .any(|s| s.rate_idx == ri && (s.t0 - t0).abs() < 0.5)
        {
            return;
        }
        let si = self.match_sounder(ri, t0abs);
        self.sounder_sweep(
            si,
            t0abs,
            10.0 * (snr_sum / count.max(1) as f64).max(1e-9).log10(),
        );
        self.open_sweep(ri, t0, Some(si), false, count, snr_sum);
    }

    pub(super) fn evaluate(&mut self, now: f64) {
        for i in 0..RATES.len() {
            self.acc[i].retain(|_, a| a.last >= now - 1.5);
            let mut best: Option<(i64, Acc)> = None;
            // a deterministic order of the cells
            let mut keys: Vec<i64> = self.acc[i].keys().copied().collect();
            keys.sort_unstable();
            for key in keys {
                if self.acc[i][&key].last < now - 0.1 {
                    continue;
                }
                let mut c = Acc::default();
                for d in -2..=2 {
                    if let Some(a) = self.acc[i].get(&(key + d)) {
                        c.count += a.count;
                        c.frames += a.frames;
                        c.w += a.w;
                        c.wtz += a.wtz;
                        c.snr += a.snr;
                    }
                }
                if c.count >= self.min_hits[i]
                    && c.frames as f64 * self.frame_dur >= self.min_span[i]
                    && best.is_none_or(|b| c.count > b.1.count)
                {
                    best = Some((key, c));
                }
            }
            if let Some((key, b)) = best {
                for d in -3..=3 {
                    self.acc[i].remove(&(key + d));
                }
                if b.w > 0.0 {
                    self.promote(i, b.wtz / b.w, b.count, b.snr);
                }
            }
        }
        let (f_ent, f_exit) = self.span();
        for k in 0..self.sounders.len() {
            let so = &self.sounders[k];
            if so.info.period_s <= 0.0 {
                self.sounders[k].info.next_t0 = 0.0;
                continue;
            }
            let r = RATES[so.rate_idx];
            let p = so.info.period_s;
            let mut next = so.info.last_t0 + p;
            if f_exit > f_ent {
                let behind = (now - (next - self.origin + f_exit / r)) / p;
                if behind > 0.0 {
                    next += (behind.floor() + 1.0).min(1e9) * p;
                }
                while next - self.origin + f_exit / r < now {
                    next += p;
                }
            }
            self.sounders[k].info.next_t0 = next;
            if f_exit <= f_ent || self.sounders[k].armed_for == next {
                continue;
            }
            let t0 = next - self.origin;
            if now >= t0 + f_ent / r - 0.2 && now < t0 + f_exit / r {
                let ri = self.sounders[k].rate_idx;
                let open = self
                    .sweeps
                    .iter()
                    .any(|s| s.rate_idx == ri && (s.t0 - t0).abs() < 0.5);
                self.sounders[k].armed_for = next;
                if !open {
                    self.open_sweep(ri, t0, Some(k), true, 0, 0.0);
                }
            }
        }
    }

    pub(super) fn frame(&mut self, g_start: u64) {
        let n = self.n;
        let fs = self.fs;
        let tmid = (g_start as f64 + n as f64 / 2.0) / fs;
        for i in 0..n {
            self.tmp[i] = self.buf[i] * self.win[i];
        }
        self.fft.forward(&mut self.tmp);
        for j in 0..n {
            self.pw[j] = self.tmp[(j + n / 2) % n].norm_sqr();
        }
        let half = (EDGE * n as f64) as usize;
        let (lo, hi) = (n / 2 - half, n / 2 + half);
        self.scratch.clear();
        self.scratch.extend((lo..hi).step_by(4).map(|j| self.pw[j]));
        let med = crate::util::median_f32(&self.scratch) as f64;
        let mean = (med / 2f64.ln()).max(1e-30);
        let thr = mean * 10f64.powf(THR_DB / 10.0);
        let mut pk: Vec<(f32, usize)> = Vec::with_capacity(PEAKS);
        for j in lo.max(1)..hi.min(n - 1) {
            let v = self.pw[j];
            if (v as f64) < thr
                || v < self.pw[j - 1]
                || v < self.pw[j + 1]
                || j.abs_diff(n / 2) <= 2
            {
                continue;
            }
            if pk.len() < PEAKS {
                pk.push((v, j));
                continue;
            }
            let mut mi = 0;
            for q in 1..PEAKS {
                if pk[q].0 < pk[mi].0 {
                    mi = q;
                }
            }
            if v > pk[mi].0 {
                pk[mi] = (v, j);
            }
        }
        for &(_, j) in &pk {
            let (a, b, c) = (
                self.pw[j - 1] as f64,
                self.pw[j] as f64,
                self.pw[j + 1] as f64,
            );
            let den = a - 2.0 * b + c;
            let dl = if den != 0.0 {
                (0.5 * (a - c) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let f = self.fc + (j as f64 + dl - (n / 2) as f64) * fs / n as f64;
            let snr = b / mean;
            let mut taken = false;
            for k in 0..self.sweeps.len() {
                let s = &mut self.sweeps[k];
                let tz = tmid - f / s.r;
                if tz >= s.t0 + WIN_LO && tz <= s.t0 + WIN_HI {
                    s.hits += 1;
                    s.snr_sum += snr;
                    taken = true;
                    let (si, conf, hits, ri) = (s.sounder, s.confirmed, s.hits, s.rate_idx);
                    if let Some(si) = si {
                        self.sounders[si].info.last_seen = self.origin + tmid;
                    }
                    if !conf && hits >= (self.min_hits[ri] / 3).max(6) {
                        self.confirm(k);
                    }
                    break;
                }
            }
            if taken || !(0.0..=BAND_HZ).contains(&f) {
                continue;
            }
            self.hits += 1;
            for i in 0..RATES.len() {
                let tz = tmid - f / RATES[i];
                let key = (tz / KEY).floor() as i64;
                if self.acc[i].len() > 100_000 {
                    continue;
                }
                let ac = self.acc[i].entry(key).or_insert(Acc {
                    last_frame: u64::MAX,
                    ..Default::default()
                });
                ac.count += 1;
                ac.w += b;
                ac.wtz += b * tz;
                ac.snr += snr;
                ac.last = tmid;
                if ac.last_frame != self.frames {
                    ac.last_frame = self.frames;
                    ac.frames += 1;
                }
            }
        }
        self.frames += 1;
        if self.frames.is_multiple_of(16) {
            self.evaluate(tmid);
            self.mark_coverage();
        }
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        if self.retuned {
            self.retuned = false;
            for k in 0..self.sweeps.len() {
                self.end_sweep(k);
            }
            self.sweeps.clear();
            for a in self.acc.iter_mut() {
                a.clear();
            }
        }
        let mut cleaned = Vec::new();
        let mut off = 0;
        while off < x.len() {
            let m = (x.len() - off).min(self.n - self.buf.len());
            cleaned.clear();
            cleaned.extend(x[off..off + m].iter().map(|&v| clean(v)));
            let g0 = self.g;
            for k in 0..self.sweeps.len() {
                self.run_sweep(k, &cleaned, g0);
            }
            for &v in &cleaned {
                self.p_acc += v.norm_sqr() as f64;
                self.p_n += 1;
                self.buf.push(v);
            }
            self.g += m as u64;
            off += m;
            if self.buf.len() == self.n {
                self.frame(self.g - self.n as u64);
                self.buf.clear();
                if self.p_n as f64 >= self.fs / 4.0 {
                    self.power_db = 10.0 * (self.p_acc / self.p_n as f64).max(1e-20).log10();
                    self.p_acc = 0.0;
                    self.p_n = 0;
                }
            }
            let mut k = 0;
            while k < self.sweeps.len() {
                if self.sweeps[k].done {
                    self.end_sweep(k);
                    self.sweeps.remove(k);
                } else {
                    k += 1;
                }
            }
        }
    }
}

/// The ionogram as CSV (frequency MHz, delay ms, group range km, dB), one line per cell with data.
pub fn ionogram_csv(io: &Ionogram) -> String {
    let mut out = String::from("frequency_mhz,delay_ms,group_range_km,db\n");
    if io.db.len() != ROWS * COLS {
        return out;
    }
    for c in 0..COLS {
        if io.swept.get(c) == Some(&false) {
            continue;
        }
        for j in 0..ROWS {
            let v = io.db[j * COLS + c];
            if v.is_nan() {
                continue;
            }
            out += &format!(
                "{:.3},{:.3},{:.1},{:.2}\n",
                (c as f64 + 0.5) * COL_HZ / 1e6,
                row_delay(j) * 1e3,
                group_range_km(row_delay(j)),
                v
            );
        }
    }
    out
}
