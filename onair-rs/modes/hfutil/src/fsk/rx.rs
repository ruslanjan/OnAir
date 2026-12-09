// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl FskRx {
    pub fn new(kind: FskKind) -> Self {
        FskRx::bare(kind)
    }

    pub fn kind(&self) -> FskKind {
        self.kind
    }

    pub fn reset(&mut self) {
        let (k, b, s) = (self.kind, self.forced_baud, self.forced_shift);
        let fft = self.fft.take();
        let golay = std::mem::take(&mut self.golay);
        *self = FskRx {
            fft,
            golay,
            ..FskRx::bare(k)
        };
        self.forced_baud = b;
        self.forced_shift = s;
    }

    pub(super) fn bare(kind: FskKind) -> Self {
        FskRx {
            kind,
            forced_baud: 0.0,
            forced_shift: 0.0,
            st: FskStatus::default(),
            dec: FirDecimator::new(DECIM, 0.95),
            dtmp: Vec::new(),
            y: Vec::new(),
            since_pump: 0,
            consumed: 0,
            fft: None,
            f0: 0.0,
            f1: 0.0,
            baud: 0.0,
            have_tones: false,
            have_mfsk: false,
            refined: false,
            mf_base: 0.0,
            t_next: 0.0,
            prev_soft: 0.0,
            mbits: Vec::new(),
            ita: Ita2::default(),
            lock_off: -1,
            lock_pol: 0,
            lock_cycle: 0,
            lock_phase: 0,
            lock_depth: 1,
            word_index: 0,
            lock_err: 0.0,
            golay: Vec::new(),
            efr_bytes: Vec::new(),
            slot_tones: Vec::new(),
            slot_pos: 0,
            mf_ts: 0.0,
            mf_next: 0.0,
            mf_ready: false,
            pair_phase: -1,
            idle_run: 0,
            ev: FskEvents::default(),
        }
    }

    /// 0: automatic.
    pub fn set_baud(&mut self, b: f64) {
        self.forced_baud = if b.is_finite() && b > 0.0 { b } else { 0.0 };
        self.baud = 0.0;
    }
    /// 0: automatic.
    pub fn set_shift(&mut self, hz: f64) {
        self.forced_shift = if hz.is_finite() && hz > 0.0 { hz } else { 0.0 };
        self.have_tones = false;
    }
    pub fn forced(&self) -> (f64, f64) {
        (self.forced_baud, self.forced_shift)
    }

    pub fn status(&self) -> &FskStatus {
        &self.st
    }

    pub fn take(&mut self) -> FskEvents {
        std::mem::take(&mut self.ev)
    }

    pub fn push(&mut self, x: &[C]) {
        let mut tmp = std::mem::take(&mut self.dtmp);
        for chunk in x.chunks(4096) {
            let c: Vec<C> = chunk.iter().map(|v| clean(*v)).collect();
            self.dec.process(&c, &mut tmp);
            for &v in &tmp {
                self.y.push(v);
                self.since_pump += 1;
                if self.since_pump >= HOP {
                    self.since_pump = 0;
                    self.pump();
                }
            }
        }
        self.dtmp = tmp;
    }

    pub(super) fn out(&mut self, s: &str) {
        if !s.is_empty() {
            self.ev.text.push_str(s);
            self.st.state = 2;
            self.st.good += s.len() as u64;
        }
    }
    pub(super) fn event(&mut self, s: String) {
        if self.ev.events.len() < 200 {
            self.ev.events.push(s);
        }
    }

    /// Power spectrum (positive frequencies) of the last `n` samples, Hann window.
    pub(super) fn power(&mut self, n: usize) -> Vec<f64> {
        if self.fft.as_ref().map(|f| f.len()) != Some(n) {
            self.fft = Some(FftC::new(n));
        }
        let s = self.y.len() - n;
        let mut b: Vec<C> = (0..n)
            .map(|i| {
                let w = 0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos();
                self.y[s + i] * w as f32
            })
            .collect();
        if let Some(f) = self.fft.as_mut() {
            f.forward(&mut b);
        }
        b[..n / 2].iter().map(|v| v.norm_sqr() as f64).collect()
    }

    pub(super) fn find_fsk_tones(&mut self) -> bool {
        const N: usize = 8192;
        if self.y.len() < N {
            return false;
        }
        let p = self.power(N);
        let bin = FS / N as f64;
        let mut peaks: Vec<usize> = (2..p.len() - 2)
            .filter(|&i| p[i] > p[i - 1] && p[i] >= p[i + 1])
            .collect();
        peaks.sort_by(|&a, &b| p[b].total_cmp(&p[a]));
        let mean = p.iter().sum::<f64>() / p.len() as f64;
        let want_s = if self.forced_shift > 0.0 {
            self.forced_shift
        } else if self.kind == FskKind::Efr {
            340.0
        } else {
            0.0
        };
        let m = peaks.len().min(12);
        for a in 0..m {
            for b in a + 1..m {
                let hz_a = peaks[a] as f64 * bin;
                let hz_b = peaks[b] as f64 * bin;
                let sh = (hz_a - hz_b).abs();
                if !(60.0..=1100.0).contains(&sh) {
                    continue;
                }
                if want_s > 0.0 && (sh - want_s).abs() > 40.0 {
                    continue;
                }
                if p[peaks[b]] < 0.015 * p[peaks[a]] || p[peaks[b]] < 12.0 * mean {
                    continue;
                }
                if hz_a < 100.0 || hz_b < 100.0 || hz_a > 3900.0 || hz_b > 3900.0 {
                    continue;
                }
                self.f0 = hz_a.min(hz_b);
                self.f1 = hz_a.max(hz_b);
                self.have_tones = true;
                self.st.state = self.st.state.max(1);
                self.st.shift_hz = self.f1 - self.f0;
                self.st.centre_hz = (self.f0 + self.f1) / 2.0;
                return true;
            }
        }
        false
    }

    pub(super) fn bauds(&self) -> Vec<f64> {
        if self.forced_baud > 0.0 {
            return vec![self.forced_baud];
        }
        match self.kind {
            FskKind::ArqE => vec![
                46.2, 48.0, 50.0, 64.0, 72.0, 86.0, 96.0, 144.0, 184.6, 192.0, 288.0,
            ],
            FskKind::ArqN => vec![48.0, 64.0, 72.0, 86.0, 96.0, 192.0],
            FskKind::Autospec => vec![62.3, 68.5, 102.63, 137.0],
            FskKind::Spread => vec![68.5, 102.7, 137.0, 218.0],
            FskKind::GTor => vec![100.0, 200.0, 300.0],
            FskKind::Efr => vec![200.0],
            _ => vec![],
        }
    }

    /// The tone signals of the last `n` samples mixed to 0 Hz.
    pub(super) fn mixed(&self, n: usize) -> (Vec<C>, Vec<C>) {
        let st0 = self.y.len() - n;
        let w0 = C::new(
            (-2.0 * PI * self.f0 / FS).cos() as f32,
            (-2.0 * PI * self.f0 / FS).sin() as f32,
        );
        let w1 = C::new(
            (-2.0 * PI * self.f1 / FS).cos() as f32,
            (-2.0 * PI * self.f1 / FS).sin() as f32,
        );
        let (mut r0, mut r1) = (C::new(1.0, 0.0), C::new(1.0, 0.0));
        let mut m0 = Vec::with_capacity(n);
        let mut m1 = Vec::with_capacity(n);
        for i in 0..n {
            m0.push(self.y[st0 + i] * r0);
            m1.push(self.y[st0 + i] * r1);
            r0 *= w0;
            r1 *= w1;
            if i & 255 == 0 {
                r0 /= r0.norm();
                r1 /= r1.norm();
            }
        }
        (m0, m1)
    }

    /// The baud from the eye: for each candidate the decisions are sampled at 12 clock phases; at the right baud the
    /// best phase gives decisions far sharper than the worst. The lowest candidate within 15 % of the best wins.
    pub(super) fn find_baud_eye(&mut self) -> bool {
        const EYE_MIN: f64 = 1.6;
        let cand = self.bauds();
        let n = self.y.len().min(32768);
        if n < 8192 {
            return false;
        }
        let (m0, m1) = self.mixed(n);
        let mut eye = vec![0.0; cand.len()];
        let mut d = vec![0.0f64; n];
        for (c, &bd) in cand.iter().enumerate() {
            let ts = FS / bd;
            let l = (ts.round() as usize).max(2);
            if l * 40 > n {
                continue;
            }
            let (mut a0, mut a1) = (C::default(), C::default());
            for i in 0..n {
                a0 += m0[i];
                a1 += m1[i];
                if i >= l {
                    a0 -= m0[i - l];
                    a1 -= m1[i - l];
                }
                d[i] = a1.norm_sqr() as f64 - a0.norm_sqr() as f64;
            }
            let (mut hi, mut lo) = (0.0f64, f64::INFINITY);
            for k in 0..12 {
                let (mut sum, mut cnt) = (0.0, 0);
                let mut t = l as f64 + ts * k as f64 / 12.0;
                while t < n as f64 {
                    sum += d[t as usize].abs();
                    cnt += 1;
                    t += ts;
                }
                if cnt == 0 {
                    continue;
                }
                sum /= cnt as f64;
                hi = hi.max(sum);
                lo = lo.min(sum);
            }
            eye[c] = if lo > 0.0 && lo.is_finite() {
                hi / lo
            } else {
                0.0
            };
        }
        let best = eye.iter().cloned().fold(0.0, f64::max);
        if best < EYE_MIN {
            return false;
        }
        for (c, &e) in eye.iter().enumerate() {
            if e >= 0.85 * best {
                self.baud = cand[c];
                self.st.baud = self.baud;
                return true;
            }
        }
        false
    }

    pub(super) fn find_baud(&mut self) -> bool {
        if self.forced_baud <= 0.0 && self.find_baud_eye() {
            return true;
        }
        // the transition signal of the demodulated bits: power at the baud against nearby frequencies
        let cand = self.bauds();
        let n = self.y.len().min(32768);
        if n < 64 {
            return false;
        }
        let (m0, m1) = self.mixed(n);
        let win = 16;
        let mut disc = vec![0.0f64; n];
        let (mut a0, mut a1) = (C::default(), C::default());
        let mut p0 = 0.0;
        for i in 0..n {
            a0 += m0[i];
            a1 += m1[i];
            if i >= win {
                a0 -= m0[i - win];
                a1 -= m1[i - win];
            }
            disc[i] = a1.norm_sqr() as f64 - a0.norm_sqr() as f64;
            p0 += disc[i].abs();
        }
        let mean = p0 / n as f64;
        let mut trans = vec![false; n];
        let mut last = 0;
        for i in 1..n {
            let cur = if disc[i] > 0.6 * mean {
                1
            } else if disc[i] < -0.6 * mean {
                -1
            } else {
                last
            };
            if last != 0 && cur != last {
                trans[i] = true;
            }
            if cur != 0 {
                last = cur;
            }
        }
        let total = trans.iter().filter(|&&t| t).count() as f64;
        let mut vals = Vec::new();
        let mut best_v = 0.0f64;
        for &b in &cand {
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for (i, &t) in trans.iter().enumerate() {
                if t {
                    let a = -2.0 * PI * b * i as f64 / FS;
                    re += a.cos();
                    im += a.sin();
                }
            }
            let v = re.hypot(im);
            vals.push((b, v));
            best_v = best_v.max(v);
        }
        let best_b = vals
            .iter()
            .find(|kv| kv.1 >= 0.7 * best_v)
            .map(|kv| kv.0)
            .unwrap_or(0.0);
        if best_b <= 0.0 || total < 20.0 || best_v < 0.25 * total {
            return false;
        }
        self.baud = best_b;
        self.st.baud = best_b;
        true
    }

    /// Decide symbols from the stored 8 kHz signal (integrate over a symbol, noncoherent), with a Gardner-style clock
    /// tracker at the transitions (the C++ kept the first clock forever).
    pub(super) fn slice(&mut self) {
        let ts = FS / self.baud;
        while self.t_next + ts + 2.0 < (self.y.len() + self.consumed) as f64 {
            let start = self.t_next - self.consumed as f64;
            if start < 0.0 {
                self.t_next += ts;
                continue;
            }
            let a = start as usize;
            let b = (start + ts) as usize;
            let (e0, e1) = energies(&self.y, a, b, self.f0, self.f1);
            let d = e1 - e0;
            let prev = self.prev_soft;
            if prev * d < 0.0 && start - ts / 2.0 >= 0.0 {
                let m = start - ts / 2.0;
                let (m0, m1) = energies(&self.y, m as usize, (m + ts) as usize, self.f0, self.f1);
                let dm = m1 - m0;
                let den = prev * prev + d * d;
                if den > 0.0 {
                    let en = (dm * (prev - d) / den).clamp(-1.0, 1.0);
                    self.t_next += CLOCK_GAIN * 0.5 * en * ts;
                }
            }
            self.prev_soft = d;
            self.mbits.push(if d > 0.0 { 1 } else { 0 });
            self.t_next += ts;
        }
    }

    /// Symbol clock: over the last 160 symbols pick the sub-symbol offset with the sharpest decisions.
    pub(super) fn timing(&mut self) -> bool {
        let ts = FS / self.baud;
        let want = (160.0 * ts) as usize;
        if self.y.len() < want + (ts as usize) * 2 {
            return false;
        }
        let a = self.y.len() - want;
        let metric_at = |y: &[C], i0: f64, fa: f64, fb: f64| {
            let mut total = 0.0;
            let mut t = i0;
            while t + ts < want as f64 {
                let (e0, e1) = energies(y, a + t as usize, a + (t + ts) as usize, fa, fb);
                total += (e1 - e0).abs();
                t += ts;
            }
            total
        };
        let mut best_s = -1.0;
        let mut best_ph = 0.0;
        for k in 0..12 {
            let off = ts * k as f64 / 12.0;
            let m = metric_at(&self.y, off, self.f0, self.f1);
            if m > best_s {
                best_s = m;
                best_ph = off;
            }
        }
        if !self.refined {
            // the spectrum peaks of keyed tones sit near but not on the tones: search the pair around them
            self.refined = true;
            let (mut best_m, mut bf0, mut bf1) = (-1.0, self.f0, self.f1);
            let i0 = best_ph.floor();
            for d0 in (-36..=36).step_by(6) {
                for d1 in (-36..=36).step_by(6) {
                    let m = metric_at(&self.y, i0, self.f0 + d0 as f64, self.f1 + d1 as f64);
                    if m > best_m {
                        best_m = m;
                        bf0 = self.f0 + d0 as f64;
                        bf1 = self.f1 + d1 as f64;
                    }
                }
            }
            self.f0 = bf0;
            self.f1 = bf1;
            self.st.shift_hz = bf1 - bf0;
            self.st.centre_hz = (bf0 + bf1) / 2.0;
            return self.timing();
        }
        let abs = a as f64 + best_ph;
        let rel = abs - ts * (abs / ts).floor();
        self.t_next = self.consumed as f64 + rel;
        self.prev_soft = 0.0;
        true
    }
}
