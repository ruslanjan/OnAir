// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl EvtMonitor {
    pub(super) fn schumann_frame(&mut self) {
        const MODE: [f64; 5] = [7.83, 14.1, 20.3, 26.3, 32.5];
        let h = self.n / 2;
        if self.avg.is_empty() {
            self.avg = vec![0.0; h];
        }
        self.avg_count += 1;
        let alpha = (1.0 / self.avg_count as f64).max(self.st.row_sec / 300.0);
        for k in 0..h {
            self.avg[k] += alpha * (self.p[k] - self.avg[k]);
        }
        let bh = self.fs / self.n as f64;
        let k_lo = ((3.0 / bh) as usize).max(1);
        let k_hi = (h - 1).min((60.0 / bh) as usize);
        if k_hi <= k_lo + 4 {
            return;
        }
        let w_half = (5.0 / bh) as usize;
        let mut base = vec![1.0; k_hi + 1];
        for k in k_lo..=k_hi {
            let a = k.saturating_sub(w_half);
            let b = h.min(k + w_half + 1);
            base[k] = median(&self.avg[a..b]).max(1e-30);
        }
        let k_end = k_hi.min((45.0 / bh) as usize);
        let mut row = Vec::new();
        let mut k = k_lo;
        while k + 3 <= k_end {
            let mut m = 0f64;
            for j in 0..4 {
                m = m.max(self.p[k + j] / base[k + j]);
            }
            row.push(db10(m) as f32);
            k += 4;
        }
        self.st.f0_hz = k_lo as f64 * bh;
        self.st.bin_hz = bh * 4.0;
        self.push_row(row);
        self.st.avg_spec = (k_lo..=k_end)
            .map(|k| db10(self.avg[k] / base[k]) as f32)
            .collect();
        self.st.avg_f0_hz = k_lo as f64 * bh;
        self.st.avg_bin_hz = bh;
        if (self.avg_count as f64) * self.st.row_sec < 60.0 {
            return;
        }
        self.st.peak_hz = vec![0.0; 5];
        self.st.peak_db = vec![0.0; 5];
        self.st.peak_q = vec![0.0; 5];
        let mut found = 0;
        for (m, &fm) in MODE.iter().enumerate() {
            let a = ((fm - 1.6) / bh).max(1.0) as usize;
            let b = k_hi.min(((fm + 1.6) / bh) as usize);
            if b <= a {
                continue;
            }
            let (mut kb, mut best) = (a, 0.0);
            for k in a..=b {
                let r = self.avg[k] / base[k];
                if r > best {
                    best = r;
                    kb = k;
                }
            }
            if db10(best) < 2.0 {
                continue;
            }
            let mut f = kb as f64 * bh;
            if kb > 1 && kb + 1 < h && kb < k_hi {
                let l0 = (self.avg[kb - 1] / base[kb - 1]).ln();
                let l1 = best.ln();
                let l2 = (self.avg[kb + 1] / base[kb + 1]).ln();
                let d = l0 - 2.0 * l1 + l2;
                if d < 0.0 {
                    f += (0.5 * (l0 - l2) / d).clamp(-0.5, 0.5) * bh;
                }
            }
            let half = 1.0 + (best - 1.0) / 2.0;
            let (mut lo, mut hi) = (kb, kb);
            while lo > a && self.avg[lo] / base[lo] > half {
                lo -= 1;
            }
            while hi < b && self.avg[hi] / base[hi] > half {
                hi += 1;
            }
            let w = bh.max((hi - lo) as f64 * bh);
            self.st.peak_hz[m] = f as f32;
            self.st.peak_db[m] = db10(best) as f32;
            self.st.peak_q[m] = (f / w) as f32;
            found += 1;
        }
        self.st.info.clear();
        self.st
            .info
            .push(format!("{found} of 5 resonance peaks found"));
        if self.st.peak_hz[0] > 0.0 {
            self.st.info.push(format!(
                "fundamental {:.2} Hz, {:.1} dB over the baseline",
                self.st.peak_hz[0], self.st.peak_db[0]
            ));
        }
    }

    // ------------------------------------------------------------------------------------- whistler and tweek
    // Spectrogram of the audio (512 points, 128 hop), per-bin noise floor. Tweeks: after a broadband impulse, a narrow
    // ridge near n x 1.8 kHz. Whistlers: a descending tone t = t0 + D / sqrt(f), found by a path sum over D and t0.
    pub(super) fn whistler_row(&mut self) {
        let n = self.n;
        let h = n / 2 + 1;
        let fs = self.fs;
        let hop_sec = self.hop as f64 / fs;
        if self.floor_p.is_empty() {
            self.floor_p = vec![0.0; h];
        }
        let abs_row = self.ring_base + self.ring.len() as u64;
        let init = abs_row < 200;
        let mut d = vec![0f32; h];
        for k in 0..h {
            let pk = self.p[k];
            if init {
                self.floor_p[k] += (pk - self.floor_p[k]) / (abs_row as f64 + 1.0);
            } else {
                self.floor_p[k] +=
                    (pk.min(3.0 * self.floor_p[k]) - self.floor_p[k]) * (hop_sec / 20.0);
            }
            d[k] = db10(pk / self.floor_p[k].max(1e-30)).clamp(-10.0, 40.0) as f32;
        }
        let bh = fs / n as f64;
        let ka = (1000.0 / bh) as usize;
        let kb = (h - 1).min((10_000.0 / bh) as usize);
        let tot: f64 = d[ka..=kb].iter().map(|&v| f64::from(v.max(0.0))).sum();
        self.bb_hist.push_back((tot / (kb - ka + 1) as f64) as f32);
        // display row: max over 19 hops, 0.5 .. 10 kHz, bins grouped by 2
        if self.disp_acc.len() != h {
            self.disp_acc = vec![-10.0; h];
        }
        for k in 0..h {
            self.disp_acc[k] = self.disp_acc[k].max(d[k]);
        }
        self.ring.push_back(d);
        let keep = (4.0 / hop_sec) as usize;
        while self.ring.len() > keep {
            self.ring.pop_front();
            self.bb_hist.pop_front();
            self.ring_base += 1;
        }
        self.disp_acc_n += 1;
        if self.disp_acc_n >= 19 {
            let k0 = (500.0 / bh) as usize;
            let mut row = Vec::new();
            let mut k = k0;
            while k < kb {
                row.push(self.disp_acc[k].max(self.disp_acc[k + 1]));
                k += 2;
            }
            self.push_row(row);
            self.disp_acc = vec![-10.0; h];
            self.disp_acc_n = 0;
            self.st.f0_hz = k0 as f64 * bh;
        }
        self.st.level_db = db10(self.p[ka]) as f32;
        if abs_row < 400 {
            return;
        }
        let cur = abs_row;
        if self.next_check < 250 {
            self.next_check = 250;
        }
        let tail = 18u64;
        while self.next_check + tail <= cur {
            let r = self.next_check;
            self.next_check += 1;
            if r < self.ring_base + 10 || r + 10 > self.ring_base + self.ring.len() as u64 {
                continue;
            }
            self.tweek_check(r);
        }
        if abs_row.is_multiple_of(94) && self.ring.len() >= (3.0 / hop_sec) as usize {
            self.whistler_search();
        }
    }

    pub(super) fn bb_at(&self, r: u64) -> f32 {
        self.bb_hist[(r - self.ring_base) as usize]
    }

    pub(super) fn tweek_check(&mut self, r: u64) {
        let fs = self.fs;
        let n = self.n;
        let bh = fs / n as f64;
        let hop_sec = self.hop as f64 / fs;
        let c = self.bb_at(r);
        if c < 5.0 {
            return;
        }
        for j in -8i64..=8 {
            let rr = (r as i64 + j) as u64;
            let v = self.bb_at(rr);
            if v > c || (v == c && j < 0) {
                return;
            }
        }
        self.sferic_count += 1;
        let t = r as f64 * hop_sec;
        if t - self.last_tweek_t < 0.12 {
            return;
        }
        let h = n / 2 + 1;
        let mut m = vec![0f64; h];
        let mut m_late = vec![0f64; h];
        for j in 3..=9u64 {
            let row = &self.ring[(r + j - self.ring_base) as usize];
            for k in 0..h {
                m[k] += f64::from(row[k]) / 7.0;
                if j >= 7 {
                    m_late[k] += f64::from(row[k]) / 3.0;
                }
            }
        }
        let ka = (1200.0 / bh) as usize;
        let kb = (h - 3).min((5000.0 / bh) as usize);
        let (mut kp, mut mp) = (ka, -100.0);
        for k in ka..=kb {
            let v = (m[k - 1] + m[k] + m[k + 1]) / 3.0;
            if v > mp {
                mp = v;
                kp = k;
            }
        }
        let fp = kp as f64 * bh;
        if mp < 6.0 {
            return;
        }
        let n1 = (1400.0..=2300.0).contains(&fp);
        let n2 = (3100.0..=4600.0).contains(&fp);
        if !n1 && !n2 {
            return;
        }
        let dk = (600.0 / bh) as usize;
        let side = (if kp > dk { m[kp - dk] } else { 0.0 }).max(if kp + dk < h {
            m[kp + dk]
        } else {
            0.0
        });
        let (mut hi, mut hn) = (0.0, 0);
        for k in (6000.0 / bh) as usize..h.min((9000.0 / bh) as usize) {
            hi += m[k];
            hn += 1;
        }
        if mp - side < 4.0 || (hn > 0 && hi / hn as f64 > 4.0) {
            return;
        }
        let mut kl = ka;
        let mut b = -100.0;
        for k in ka..=kb {
            if m_late[k] > b {
                b = m_late[k];
                kl = k;
            }
        }
        self.last_tweek_t = t;
        let mode = if n1 { 1 } else { 2 };
        let f = kl as f64 * bh;
        let ev = EvtEvent {
            time_sec: t,
            dur_sec: 0.04,
            kind: "tweek".into(),
            freq_hz: f,
            peak_db: mp,
            aux1: f64::from(mode),
            note: format!(
                "ridge settles near {f:.0} Hz (mode {mode}, cut-off about {mode} x 1.8 kHz)"
            ),
            ..EvtEvent::default()
        };
        self.emit(ev);
        self.trend_cnt1 += 1;
    }

    pub(super) fn whistler_search(&mut self) {
        let fs = self.fs;
        let n = self.n;
        let bh = fs / n as f64;
        let hop_sec = self.hop as f64 / fs;
        let h = n / 2 + 1;
        let rows = self.ring.len();
        if rows < 100 {
            return;
        }
        let mut kf = Vec::new();
        let mut f = 1500.0;
        while f <= 9000.0 {
            let k = (f / bh) as usize;
            if k < h {
                kf.push(k);
            }
            f += 3.0 * bh;
        }
        if kf.is_empty() {
            return;
        }
        let ref_f: f64 = 4000.0;
        let isr = 1.0 / ref_f.sqrt();
        let (mut best_s, mut best_d, mut best_t, mut best_fr) = (0.0, 0.0, 0.0, 0.0);
        let max_end = rows as i64 - 1;
        let mut ds = 10.0;
        while ds <= 300.0 {
            let off: Vec<i64> = kf
                .iter()
                .map(|&k| (ds * (1.0 / (k as f64 * bh).sqrt() - isr) / hop_sec).round() as i64)
                .collect();
            let off_min = *off.iter().min().unwrap_or(&0);
            let off_max = *off.iter().max().unwrap_or(&0);
            let mut t4 = -off_min;
            while t4 + off_max <= max_end - 4 {
                let mut s = 0.0;
                let mut hit = 0;
                for (i, &k) in kf.iter().enumerate() {
                    let v = self.ring[(t4 + off[i]) as usize][k];
                    s += f64::from(v.clamp(0.0, 15.0));
                    if v > 4.0 {
                        hit += 1;
                    }
                }
                s /= kf.len() as f64;
                if (hit as f64) >= 0.75 * kf.len() as f64 && s > best_s {
                    best_s = s;
                    best_d = ds;
                    best_t = (self.ring_base as i64 + t4) as f64 * hop_sec;
                    best_fr = hit as f64 / kf.len() as f64;
                }
                t4 += 1;
            }
            ds *= 1.07;
        }
        if best_s < self.thr(6.0) || best_t - self.last_whistler_t < 1.5 {
            return;
        }
        self.last_whistler_t = best_t;
        let ev = EvtEvent {
            time_sec: best_t,
            dur_sec: best_d * (1.0 / 1500f64.sqrt() - 1.0 / 9000f64.sqrt()),
            kind: "whistler".into(),
            freq_hz: ref_f,
            peak_db: best_s,
            aux1: best_d,
            note: format!(
                "D = {best_d:.0} s sqrt(Hz), {:.0} % of the path above 4 dB, time given at 4 kHz",
                best_fr * 100.0
            ),
            ..EvtEvent::default()
        };
        self.emit(ev);
        self.trend_cnt1 += 1;
    }

    // ------------------------------------------------------------------------------------- Moon echo
    // Finds the strong keyed carrier of your own transmission and looks 2.3 .. 2.85 s after each pulse for a weaker
    // copy of the same length within +-500 Hz; the echo must stand out against the same search at control delays.
    pub(super) fn eme_row(&mut self) {
        let n = self.n;
        let fs = self.fs;
        let hop_sec = self.hop as f64 / fs;
        let abs_row = self.row_no;
        self.row_no += 1;
        let (mut kmax, mut pmax) = (0usize, 0.0);
        for k in 0..n {
            if self.p[k] > pmax {
                pmax = self.p[k];
                kmax = k;
            }
        }
        let med = median(&self.p) / 0.693;
        if self.g_noise_n < 60 {
            self.g_noise += (med - self.g_noise) / (self.g_noise_n + 1) as f64;
            self.g_noise_n += 1;
        } else if !self.tx_on {
            self.g_noise += (med - self.g_noise) * (hop_sec / 30.0);
        }
        self.pring
            .push_back(self.p.iter().map(|&v| v as f32).collect());
        let keep = (24.0 / hop_sec) as usize;
        while self.pring.len() > keep {
            self.pring.pop_front();
            self.ring_base += 1;
        }
        self.st.level_db = db10(med) as f32;
        let on = self.g_noise_n >= 60 && pmax > self.g_noise * 10f64.powf(2.5);
        if on {
            if !self.tx_on {
                self.tx_on = true;
                self.tx_start = abs_row;
                self.tx_bins.clear();
                self.tx_psum = 0.0;
                self.tx_pn = 0;
            }
            if self.tx_bins.len() < 100_000 {
                self.tx_bins.push(kmax as i64);
            }
            self.tx_psum += pmax;
            self.tx_pn += 1;
            self.off_rows = 0;
        } else if self.tx_on {
            self.off_rows += 1;
            if self.off_rows >= 3 {
                self.tx_on = false;
                let r1 = abs_row - 2;
                if (r1 - self.tx_start) as f64 * hop_sec >= 0.5 {
                    let mut b = self.tx_bins.clone();
                    b.sort_unstable();
                    let k0 = b[b.len() / 2];
                    let p = Pulse {
                        r0: self.tx_start,
                        r1,
                        k0,
                        tx_p: self.tx_psum / self.tx_pn.max(1) as f64,
                        done: false,
                    };
                    self.st.tx_pulses += 1;
                    self.st.tx_freq_hz = (if k0 < n as i64 / 2 { k0 } else { k0 - n as i64 })
                        as f64
                        * (fs / n as f64);
                    self.pulses.push(p);
                }
            }
        }
        for i in 0..self.pulses.len() {
            let p = &self.pulses[i];
            if p.done {
                continue;
            }
            if ((abs_row - p.r0) as f64) * hop_sec < 3.9 + 2.0 * (p.r1 - p.r0 + 1) as f64 * hop_sec
            {
                continue;
            }
            self.pulses[i].done = true;
            self.eme_search(i);
        }
        while self
            .pulses
            .first()
            .is_some_and(|p| p.done && p.r0 < self.ring_base)
            || self.pulses.len() > 64
        {
            self.pulses.remove(0);
        }
        self.st.info.clear();
        if self.st.tx_pulses == 0 {
            self.st
                .info
                .push("no keyed strong carrier yet: send a pulse of 1 s or more".into());
        } else {
            self.st.info.push(format!(
                "own carrier {:+.1} Hz, {} pulses seen, {} echoes",
                self.st.tx_freq_hz, self.st.tx_pulses, self.st.events_total
            ));
        }
        self.disp_acc_n += 1;
        if self.disp_acc_n >= 4 {
            self.disp_acc_n = 0;
            let kc = self.pulses.last().map(|p| p.k0).unwrap_or(0);
            let half = (500.0 / (fs / n as f64)) as i64;
            let nn = n as i64;
            let mut r = Vec::new();
            let mut j = -half;
            while j < half {
                let k1 = (kc + j).rem_euclid(nn) as usize;
                let k2 = (kc + j + 1).rem_euclid(nn) as usize;
                r.push(db10(self.p[k1].max(self.p[k2]) / self.g_noise.max(1e-30)) as f32);
                j += 2;
            }
            self.st.f0_hz = -500.0;
            self.push_row(r);
        }
    }
}
