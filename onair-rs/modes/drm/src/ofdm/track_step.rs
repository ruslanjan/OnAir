// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Ofdm {
    pub fn new() -> Self {
        Ofdm {
            dec: FirDecimator::new(4, 0.9),
            tmp: Vec::new(),
            lane_d: Lane::default(),
            lane_e: Lane::default(),
            e_active: false,
            done_search_d: 0,
            done_search_e: 0,
            planner: FftPlanner::new(),
            tr: None,
            be: Backend::new(),
            last_rho: [0.0; 5],
            log: Vec::new(),
            restarts: 0,
        }
    }

    pub fn reset(&mut self) {
        let restarts = self.restarts;
        *self = Ofdm::new();
        self.restarts = restarts;
    }

    pub fn status(&self) -> OfdmStatus {
        match &self.tr {
            Some(t) => OfdmStatus {
                mode: Some(t.mode),
                frame_sync: t.frame_sync,
                cfo_hz: t.f_hz,
                snr_db: t.snr_db,
                rho: t.cp_rho,
            },
            None => OfdmStatus {
                rho: self.last_rho.iter().copied().fold(0.0, f64::max),
                ..Default::default()
            },
        }
    }

    /// Feed 192 kHz samples; logical frames that complete go to `out`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<LogicalFrame>) {
        if x.is_empty() {
            return;
        }
        // the input is fed in pieces so that the buffers stay bounded
        for chunk in x.chunks(19_200) {
            let clean: Vec<Complex32> = chunk
                .iter()
                .map(|v| {
                    if v.re.is_finite() && v.im.is_finite() && v.norm_sqr() < 1e12 {
                        *v
                    } else {
                        Complex32::default()
                    }
                })
                .collect();
            let mut tmp = std::mem::take(&mut self.tmp);
            self.dec.process(&clean, &mut tmp);
            if !self.e_active {
                self.lane_d.push(&tmp);
            }
            self.tmp = tmp;
            if self.tr.is_none() || self.e_active {
                self.lane_e.push(&clean);
            } else {
                self.lane_e.clear();
            }
            self.run(out);
            self.trim();
        }
    }

    pub(super) fn trim(&mut self) {
        let need = self
            .tr
            .as_ref()
            .map(|t| t.n_s + t.dacc - 2 * t.ts as i64)
            .unwrap_or(i64::MAX);
        for (lane, active, win) in [
            (&mut self.lane_d, !self.e_active, WIN_D),
            (&mut self.lane_e, self.e_active, WIN_E),
        ] {
            let mut from = lane.total.saturating_sub(2 * win as u64);
            if active && need != i64::MAX {
                from = from.min(need.max(0) as u64);
                from = from.max(lane.total.saturating_sub(8 * win as u64));
            }
            if from > lane.base + 32_768 {
                lane.keep_from(from);
            }
        }
    }

    pub(super) fn run(&mut self, out: &mut Vec<LogicalFrame>) {
        // the searches look at windows on a fixed grid of the input, so that the result does not depend on how the input is cut
        if self.tr.is_none() {
            let ld = &self.lane_d;
            let end = ld.total - ld.total % 19_200;
            if end > self.done_search_d && end >= ld.base + WIN_D as u64 {
                self.done_search_d = end;
                let abs = end - WIN_D as u64;
                let z = &ld.buf[(abs - ld.base) as usize..(end - ld.base) as usize];
                if let Some(a) = acquire_d(z, abs, &mut self.planner, &mut self.last_rho) {
                    self.start(a, false);
                }
            }
        }
        if self.tr.is_none() {
            let le = &self.lane_e;
            let end = le.total - le.total % 76_800;
            if end > self.done_search_e && end >= le.base + WIN_E as u64 {
                self.done_search_e = end;
                let abs = end - WIN_E as u64;
                let z = &le.buf[(abs - le.base) as usize..(end - le.base) as usize];
                if let Some(a) = acquire_e(z, abs, &mut self.planner, &mut self.last_rho) {
                    self.start(a, true);
                }
            }
        }
        let mut guard = 0;
        while self.tr.is_some() && guard < 4000 && self.track_step(out) {
            guard += 1;
        }
    }

    pub(super) fn start(&mut self, a: Acq, e: bool) {
        self.e_active = e;
        if e {
            self.lane_d.clear();
        }
        self.be.set_mode(a.mode);
        self.be.frame_lost();
        let fs = if e { FS_E } else { FS_D };
        self.tr = Some(Tracker::new(&a, fs, &mut self.planner, &self.be));
        self.log.push(format!(
            "signal found: mode {}{}, carrier offset {:+.1} Hz, guard correlation {:.2}",
            mode_params(a.mode).name,
            if e { " (DRM+)" } else { "" },
            a.f_total,
            a.rho
        ));
    }

    pub(super) fn restart(&mut self, why: &str) {
        self.log.push(format!("signal lost ({why})"));
        self.restarts += 1;
        self.tr = None;
        self.be.frame_lost();
        let e = self.e_active;
        self.e_active = false;
        if e {
            self.lane_e.clear();
        }
        self.done_search_d = self.lane_d.total - self.lane_d.total % 19_200;
        self.done_search_e = self.lane_e.total - self.lane_e.total % 76_800;
    }

    /// One symbol; false when its samples have not all arrived.
    pub(super) fn track_step(&mut self, out: &mut Vec<LogicalFrame>) -> bool {
        let Some(t) = &mut self.tr else { return false };
        let lane = if self.e_active {
            &self.lane_e
        } else {
            &self.lane_d
        };
        let (n, g) = (t.n as i64, t.g as i64);
        let c0 = t.n_s + t.dacc;
        let ws = c0 + g - t.back as i64;
        if ws + n + 4 > lane.total as i64 || c0 + g + n > lane.total as i64 {
            return false;
        }
        if ws < lane.base as i64 || c0 < lane.base as i64 {
            self.restart("the samples of a symbol were already discarded");
            return false;
        }
        {
            let c = &lane.buf[(c0 - lane.base as i64) as usize..];
            let (mut acc, mut e1, mut e2) = (Complex64::default(), 0f64, 0f64);
            for i in 0..t.g {
                let (a, b) = (c[i], c[i + t.n]);
                acc += Complex64::new((a * b.conj()).re as f64, (a * b.conj()).im as f64);
                e1 += a.norm_sqr() as f64;
                e2 += b.norm_sqr() as f64;
            }
            let rho = acc.norm() / ((e1 * e2).sqrt() + 1e-30);
            t.cp_rho += (rho - t.cp_rho) * 0.2;
            t.cp_bad_run = if rho < 0.10 { t.cp_bad_run + 1 } else { 0 };
        }
        let x = &lane.buf[(ws - lane.base as i64) as usize..];
        let ph0 = t.ph_ref + 2.0 * PI * t.f_hz * (ws as f64 - t.n_ref) / t.fs;
        let st = -2.0 * PI * t.f_hz / t.fs;
        let ph0 = -(ph0 % (2.0 * PI));
        for i in 0..t.n {
            t.work[i] = x[i] * Complex32::from_polar(1.0, (ph0 + st * i as f64) as f32);
        }
        let mut work = std::mem::take(&mut t.work);
        t.fft.process(&mut work);
        let si = t.si;
        let slot = (si as usize) % RING;
        let ramp = -2.0 * PI * t.dacc as f64 / n as f64;
        {
            let (klo, khi, dacc) = (t.k_lo_w, t.k_hi_w, t.dacc);
            let r = &mut t.ring[slot];
            r.idx = si;
            r.have_hr = false;
            r.y.clear();
            for k in klo..=khi {
                let v = work[pos_mod(k, t.n as i32) as usize];
                r.y.push(if dacc != 0 {
                    v * Complex32::from_polar(1.0, (ramp * k as f64) as f32)
                } else {
                    v
                });
            }
        }
        t.work = work;
        t.si += 1;
        t.n_s += t.ts as i64;
        if t.cp_bad_run >= 6 && t.fac_ok_since == 0 {
            self.restart("the signal lost its OFDM structure");
            return true;
        }
        if !t.frame_sync {
            self.frame_sync_step(si, out);
        } else {
            t.lattice(si);
            self.freq_loop(si);
            self.drain_equalize(si, out);
        }
        true
    }

    pub(super) fn drain_equalize(&mut self, t: i64, out: &mut Vec<LogicalFrame>) {
        loop {
            let Some(tr) = &mut self.tr else { return };
            if tr.eq_next < 0 || tr.eq_next + tr.lag > t {
                return;
            }
            let e = tr.eq_next;
            tr.eq_next += 1;
            self.equalize(e, out);
        }
    }

    pub(super) fn frame_sync_step(&mut self, t: i64, out: &mut Vec<LogicalFrame>) {
        let Some(tr) = &mut self.tr else { return };
        let r = &tr.ring[(t as usize) % RING];
        let (mut acc, mut nrm) = (Complex32::default(), 0f64);
        for p in &tr.pairs {
            let (ya, yb) = (
                r.y[(p.a - tr.k_lo_w) as usize],
                r.y[(p.b - tr.k_lo_w) as usize],
            );
            acc += yb * ya.conj() * p.rb.conj() * p.ra * p.comp;
            nrm += (ya.norm() * yb.norm()) as f64;
        }
        let h = (t as usize) % tr.ns;
        tr.sync_acc[h] += acc / (nrm as f32 + 1e-30);
        tr.sync_cnt[h] += 1;
        if t < 2 * tr.ns as i64 {
            return;
        }
        let mut b = 0;
        let mut bv = -1f32;
        for i in 0..tr.ns {
            let v = tr.sync_acc[i].norm();
            if v > bv {
                bv = v;
                b = i;
            }
        }
        let sv = (0..tr.ns)
            .filter(|&i| i != b)
            .map(|i| tr.sync_acc[i].norm())
            .fold(-1f32, f32::max);
        let mean = bv / tr.sync_cnt[b].max(1) as f32;
        if bv > 2.4 * sv && mean > 0.12 && tr.sync_cnt[b] >= 2 {
            tr.h0 = b as i64;
            tr.frame_sync = true;
            let oldest = (t - RING as i64 + 8).max(0);
            for i in oldest..=t {
                tr.lattice(i);
            }
            let mut first = oldest;
            while tr.s_of(first) != 0 {
                first += 1;
            }
            tr.eq_next = first;
            tr.frames_sync = 0;
            self.log.push(format!(
                "frame start found (time reference correlation {mean:.2})"
            ));
            self.drain_equalize(t, out);
        } else if t > 10 * tr.ns as i64 {
            self.restart("no frame start");
        }
    }

    pub(super) fn freq_loop(&mut self, t: i64) {
        let Some(tr) = &mut self.tr else { return };
        let eps = if tr.mode == MODE_E {
            let (Some(a), Some(b)) = (tr.rec(t - tr.gy as i64), tr.rec(t)) else {
                return;
            };
            let mut acc = Complex32::default();
            for (x, y) in a.hr.iter().zip(&b.hr) {
                if *x != Complex32::default() && *y != Complex32::default() {
                    acc += y * x.conj();
                }
            }
            if acc.norm() < 1e-12 {
                return;
            }
            acc.arg() as f64 / (2.0 * PI * tr.gy as f64 * tr.ts as f64 / tr.fs)
        } else {
            if t < 1 {
                return;
            }
            let (ra, rb) = (
                &tr.ring[((t - 1) as usize) % RING],
                &tr.ring[(t as usize) % RING],
            );
            if ra.idx != t - 1 || rb.idx != t {
                return;
            }
            let (sa, sb) = (tr.s_of(t - 1) as i32, tr.s_of(t) as i32);
            let mut acc = Complex32::default();
            for e in freq_refs(tr.mode) {
                let k = e[0];
                if let (Some((pa, _)), Some((pb, _))) =
                    (pilot_ref(tr.mode, -1, sa, k), pilot_ref(tr.mode, -1, sb, k))
                {
                    let ya = ra.y[(k - tr.k_lo_w) as usize] * pa.conj();
                    let yb = rb.y[(k - tr.k_lo_w) as usize] * pb.conj();
                    acc += yb * ya.conj();
                }
            }
            if acc.norm() < 1e-12 {
                return;
            }
            acc.arg() as f64 / (2.0 * PI * tr.ts as f64 / tr.fs)
        };
        tr.freq_err += (eps - tr.freq_err) * 0.15;
        if t % 4 == 0 && tr.freq_err.abs() > 0.005 {
            let now = tr.n_s as f64;
            tr.ph_ref += 2.0 * PI * tr.f_hz * (now - tr.n_ref) / tr.fs;
            tr.ph_ref %= 2.0 * PI;
            tr.n_ref = now;
            tr.f_hz += 0.5 * tr.freq_err;
            tr.freq_err *= 0.5;
        }
    }
}
