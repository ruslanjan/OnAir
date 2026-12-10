// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Mode S uplink receiver (C++ `uplink_rx.cpp`): the interrogations ground radars and ACAS aircraft send on 1030 MHz.
//
// Pulses are cut from the envelope (runs over a threshold 3.5 sigma over the noise, short dips merged, edges at half
// amplitude), then grouped from each candidate P1:
// * Mode A/C: P3 8 us (A) or 21 us (C) after P1 at the same level; P2 2 us after P1 is the sidelobe suppression
//   pulse: none or well below P1 is the main beam, P2 at P1 or above a sidelobe. A P4 2 us after P3 makes it an
//   intermode all-call (1.6 us: A/C/S, 0.8 us: A/C only).
// * Mode S: P2 2 us after P1 at P1's level, then P6 from 3.5 us, 16.25 or 30.25 us long. The sync phase reversal
//   1.25 us into P6 is found to a fraction of a sample, every 0.25 us chip after it is compared in phase with the
//   one before (DPSK, 4 Mchip/s) with the carrier offset taken out (squared chip products), 56 or 112 bits. A P5
//   over the sync reversal (sidelobe) hides it: counted, not decoded.

use super::*;

impl UplinkRx {
    pub(super) fn pulses(&self, n: usize, thr: f32) -> Vec<Pulse> {
        let mag = &self.mag;
        let mut out = Vec::new();
        let gap = self.smp(0.2).max(1.0) as usize;
        let min_len = self.smp(0.3).max(2.0) as usize;
        let mut tmp: Vec<f32> = Vec::new();
        let mut i = 0;
        while i < n {
            if !(mag[i] > thr) {
                i += 1;
                continue;
            }
            let s = i;
            let mut e = i;
            let mut quiet = 0;
            let mut peak = 0f32;
            while i < n {
                peak = peak.max(mag[i]);
                // hysteresis: the phase reversals dip P6
                if mag[i] > (thr * 0.7).max(peak * 0.3) {
                    e = i + 1;
                    quiet = 0;
                } else {
                    quiet += 1;
                    if quiet > gap {
                        break;
                    }
                }
                i += 1;
            }
            if e - s < min_len {
                continue;
            }
            let strong = mag[s..e].iter().filter(|&&v| v > thr).count();
            if strong * 2 < e - s {
                continue; // mostly under the threshold: noise strung together by the hysteresis
            }
            tmp.clear();
            tmp.extend_from_slice(&mag[s..e]);
            let q = tmp.len() * 6 / 10;
            tmp.select_nth_unstable_by(q, |a, b| a.total_cmp(b));
            let amp = tmp[q];
            let half = amp * 0.5;
            let mut a = if s > 3 { s - 3 } else { 1 };
            while a < e && mag[a] < half {
                a += 1;
            }
            let lead =
                (a - 1) as f64 + ((half - mag[a - 1]) / (mag[a] - mag[a - 1]).max(1e-12)) as f64;
            let mut b = (n - 2).min(e + 2);
            while b > a && mag[b] < half {
                b -= 1;
            }
            let trail = b as f64 + ((mag[b] - half) / (mag[b] - mag[b + 1]).max(1e-12)) as f64;
            if !(trail > lead) {
                continue;
            }
            out.push(Pulse { lead, trail, amp });
        }
        out
    }

    pub(super) fn process(&mut self, all: bool) {
        let n = self.buf.len();
        if n < 64 {
            return;
        }
        let tail = self.smp(40.0) as usize;
        if !all && n < tail * 2 {
            return;
        }
        self.mag.clear();
        self.mag.extend(self.buf.iter().map(|v| v.norm()));
        {
            // noise floor: the mean power of the envelope samples under its median (Rayleigh: 0.614 sigma^2), which an
            // 8-bit radio's quantised noise does not fool the way a low percentile would
            let mut s: Vec<f32> = self.mag.iter().step_by(7).copied().collect();
            let h = s.len() / 2;
            s.select_nth_unstable_by(h, |a, b| a.total_cmp(b));
            let p2: f64 = s[..h].iter().map(|&v| v as f64 * v as f64).sum();
            let rms = (p2 / h.max(1) as f64 / 0.6137).max(1e-14).sqrt() as f32;
            self.noise_rms = if self.noise_rms <= 0.0 || !self.noise_rms.is_finite() {
                rms
            } else {
                0.8 * self.noise_rms + 0.2 * rms
            };
        }
        let thr = (3.5 * self.noise_rms).max(1e-6);
        let mut limit = if all { n } else { n - tail };
        while !all && limit > 0 && self.mag[limit] > thr {
            limit -= 1; // do not cut a pulse in two
        }
        let ps = self.pulses(n, thr);
        let rate = self.rate;
        let width_ok = |p: &Pulse, lo: f64, hi: f64| {
            let w = p.width(rate);
            w >= lo && w <= hi
        };
        for i in 0..ps.len() {
            let p1 = ps[i];
            if p1.lead >= limit as f64 {
                break;
            }
            if !width_ok(&p1, 0.5, 1.15) || self.is_used(self.abs_lead(&p1)) {
                continue;
            }
            self.counts.pulses += 1;
            self.last_pulse = (self.base as f64 + p1.lead) / rate;
            let t1 = self.us(p1.lead);
            let near_by = move |p: &Pulse, t: f64, tol: f64| (p.lead / rate * 1e6 - t).abs() <= tol;
            let mut p2: Option<Pulse> = None;
            let mut p6: Option<Pulse> = None;
            let mut p3: Option<Pulse> = None;
            let mut parts: Vec<Pulse> = Vec::new();
            let mut ac_mode = 'A';
            for j in i + 1..ps.len() {
                let q = ps[j];
                let dt = self.us(q.lead) - t1;
                if dt > 24.0 {
                    break;
                }
                if self.is_used(self.abs_lead(&q)) {
                    continue;
                }
                let rel = db(q.amp) - db(p1.amp);
                if p2.is_none() && near_by(&q, t1 + 2.0, 0.2) && width_ok(&q, 0.5, 1.15) {
                    p2 = Some(q);
                } else if p6.is_none() && near_by(&q, t1 + 3.5, 0.25) && q.width(rate) >= 0.2 {
                    // P6 by its energy (the C++ joined the pieces the phase reversals cut it into, and a run of
                    // reversals that broke it for more than 0.6 us made a 112-bit message read as 56 bits)
                    let start = q.lead;
                    let short = self.mean_mag(start + self.smp(0.5), start + self.smp(15.75));
                    if short > 0.4 * p1.amp {
                        let long = self.mean_mag(start + self.smp(17.0), start + self.smp(29.75));
                        let w = if long > 0.4 * p1.amp { 30.25 } else { 16.25 };
                        let trail = start + self.smp(w);
                        parts.clear();
                        parts.extend(
                            ps[j..]
                                .iter()
                                .take_while(|r| r.lead < trail + self.smp(0.3)),
                        );
                        p6 = Some(Pulse {
                            lead: start,
                            trail,
                            amp: q.amp,
                        });
                    }
                } else if p3.is_none()
                    && rel.abs() <= 4.0
                    && width_ok(&q, 0.5, 1.15)
                    && (near_by(&q, t1 + 8.0, 0.2) || near_by(&q, t1 + 21.0, 0.2))
                {
                    p3 = Some(q);
                    ac_mode = if dt < 14.0 { 'A' } else { 'C' };
                }
            }
            if let (Some(p2), Some(p6)) = (p2, p6)
                && (db(p2.amp) - db(p1.amp)).abs() <= 4.0
            {
                self.mark_used(&p1);
                self.mark_used(&p2);
                for q in &parts {
                    self.mark_used(q);
                }
                self.mode_s(&p1, &p6);
                continue;
            }
            let Some(p3) = p3 else { continue };
            let t3 = self.us(p3.lead);
            let mut p4: Option<Pulse> = None;
            for q in &ps[i + 1..] {
                if self.us(q.lead) - t3 > 3.0 {
                    break;
                }
                if near_by(q, t3 + 2.0, 0.2)
                    && width_ok(q, 0.5, 2.0)
                    && (db(q.amp) - db(p1.amp)).abs() <= 4.0
                    && !self.is_used(self.abs_lead(q))
                {
                    p4 = Some(*q);
                    break;
                }
            }
            self.mark_used(&p1);
            self.mark_used(&p3);
            if let Some(p) = p2 {
                self.mark_used(&p);
            }
            if let Some(p) = p4 {
                self.mark_used(&p);
            }
            let p2_db = p2.map(|p| db(p.amp) - db(p1.amp)).unwrap_or(-99.0);
            let mut e = UplinkEvent {
                sec: (self.base as f64 + p1.lead) / rate,
                ac_mode,
                level_db: db(p1.amp),
                p2_db,
                sidelobe: p2_db >= -1.0,
                ..UplinkEvent::default()
            };
            if let Some(p) = p4 {
                e.kind = 1;
                e.p4 = if p.width(rate) > 1.2 { 2 } else { 1 };
            }
            self.record(e);
        }
        if limit > 0 {
            self.buf.drain(..limit);
            self.base += limit as i64;
            let keep = self.base - self.smp(5.0) as i64;
            while self.used.front().is_some_and(|&u| u < keep) {
                self.used.pop_front();
            }
        }
        let now = self.time_sec();
        if now >= self.next_table {
            self.next_table = now + TABLE_EVERY;
            self.tables_due = true;
        }
    }

    pub(super) fn mode_s(&mut self, p1: &Pulse, p6: &Pulse) {
        let mut e = UplinkEvent {
            sec: (self.base as f64 + p1.lead) / self.rate,
            level_db: db(p1.amp),
            ..UplinkEvent::default()
        };
        let step = self.smp(0.05);
        let metric = |ts: f64| {
            let mut a = Complex32::default();
            let mut b = Complex32::default();
            for m in 1..=8 {
                a += self.at(ts - m as f64 * step);
                b += self.at(ts + m as f64 * step);
            }
            let d = a.norm() * b.norm();
            if d > 0.0 { -(a * b.conj()).re / d } else { 0.0 }
        };
        let nom = p6.lead + self.smp(1.25);
        let mut best = -2f32;
        let mut m = Vec::with_capacity(31);
        for k in 0..=30 {
            let ts = nom + self.smp(-0.3 + 0.02 * k as f64);
            let v = metric(ts);
            m.push((ts, v));
            best = best.max(v);
        }
        if !(best >= 0.6) {
            e.kind = 3;
            self.record(e);
            return;
        }
        let (mut sum, mut cnt) = (0.0, 0);
        for &(ts, v) in &m {
            if v >= best - 0.03 {
                sum += ts;
                cnt += 1;
            }
        }
        let ts0 = sum / cnt.max(1) as f64;
        let nbits = if p6.width(self.rate) > 23.0 { 112 } else { 56 };
        let chip = self.smp(0.25);
        let w = self.smp(0.05);
        let chip_at = |c: f64| self.at(c - w) + self.at(c) + self.at(c + w); // the middle 0.1 us of the chip
        let mut d = vec![Complex32::default(); nbits];
        let mut best_d = d.clone();
        let (mut phi, mut best_e) = (0f32, -1f32);
        // fine timing: the chip instants that give the clearest decisions
        for o in 0..=30 {
            let ts = ts0 + self.smp(-0.15 + 0.01 * o as f64);
            let mut sq = Complex32::default();
            let mut prev = chip_at(ts + chip + chip / 2.0);
            for k in 1..=nbits {
                let cur = chip_at(ts + chip * (k + 1) as f64 + chip / 2.0);
                let x = cur * prev.conj();
                d[k - 1] = x;
                sq += x * x / x.norm().max(1e-20);
                prev = cur;
            }
            let ph = sq.arg() / 2.0;
            let r = Complex32::from_polar(1.0, -ph);
            let en: f32 = d.iter().map(|x| (x * r).re.abs()).sum();
            if en > best_e {
                best_e = en;
                best_d.copy_from_slice(&d);
                phi = ph;
            }
        }
        let rot = Complex32::from_polar(1.0, -phi);
        let mut b = [0u8; 14];
        for (k, x) in best_d.iter().enumerate() {
            if (x * rot).re < 0.0 {
                b[k / 8] |= 0x80 >> (k % 8);
            }
        }
        e.cfo_hz = phi as f64 / (2.0 * std::f64::consts::PI * 0.25e-6);
        // the address / parity formats carry no check: a chip decided on almost nothing is likely a wrong address,
        // so such a message is counted as not decoded (not in the C++)
        let mut q: Vec<f32> = best_d.iter().map(|x| (x * rot).re.abs()).collect();
        let h = q.len() / 2;
        let (_, med, _) = q.select_nth_unstable_by(h, |a, b| a.total_cmp(b));
        let med = *med;
        if q.iter().any(|&v| v < WEAK_CHIP * med) {
            e.kind = 4;
            self.record(e);
            return;
        }
        match msg::decode(&b, nbits) {
            Some(u) if !(u.uf == 11 && !u.all_call_ok) => {
                e.kind = 2;
                e.msg = Some(u);
            }
            _ => e.kind = 4,
        }
        self.record(e);
    }
}
