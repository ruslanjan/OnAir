// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Analyzer {
    pub(super) fn eval_slot(&mut self, mi: usize, slot_start: f64) {
        let slot_end = slot_start + NCDXF_SLOT_SEC;
        let m = &self.meas[mi];
        if self.t_of(m.first_fi) > slot_start {
            return;
        }
        let mut t4 = slot_start + 4.4;
        let mut found100 = false;
        let mut call_runs = 0;
        for r in m.runs.iter().filter(|r| r.on) {
            if r.t0 >= slot_start + 0.05
                && r.t0 < slot_start + 3.6
                && r.t0 + r.dur < slot_start + 4.6
            {
                call_runs += 1;
            }
            if !found100
                && r.t0 >= slot_start + 2.8
                && r.t0 < slot_start + 7.0
                && (0.75..=4.6).contains(&r.dur)
            {
                found100 = true;
                t4 = r.t0;
            }
        }
        if found100 {
            // the dash edge: the first frame near the dash's own level, not the threshold crossing
            let lv = self.mean_x(m, t4 + 0.15, t4 + 0.5);
            let i0 = ((t4 - 0.25 - self.t_start) / self.dt).floor() as i64 - 1;
            let i1 = ((t4 + 0.3 - self.t_start) / self.dt).floor() as i64 - 1;
            let mut sm = 0f32;
            let mut i = i0.max(m.first_fi as i64);
            while i <= i1 && i < self.fi as i64 {
                let v = m.xr[i as usize % RING_CAP];
                let w = (v + sm) * 0.5;
                sm = v;
                if lv > 0.0 && w >= 0.5 * lv {
                    t4 = self.t_of(i as u64) - 0.5 * self.dt;
                    break;
                }
                i += 1;
            }
        } else {
            // too weak for a run: the 1 s stretch of highest level after the callsign (the plateau of windows at its top, centred)
            let mut best = -1e9f32;
            let (mut sum, mut n) = (0.0, 0);
            for pass in 0..2 {
                sum = 0.0;
                n = 0;
                let mut tau = slot_start + 2.8;
                while tau <= slot_start + 6.0 {
                    let v = self.mean_x(m, tau + 0.1, tau + 0.9);
                    if !v.is_nan() {
                        if pass == 0 {
                            best = best.max(v);
                        } else if v >= 0.9 * best {
                            sum += tau;
                            n += 1;
                        }
                    }
                    tau += 0.05;
                }
            }
            if n > 0 && best > 0.0 {
                t4 = sum / n as f64;
            }
        }
        let mut mk = [0f32; 4];
        let mut steps = 0;
        let mut contiguous = true;
        for (k, v) in mk.iter_mut().enumerate() {
            *v = self.mean_x(m, t4 + k as f64 + 0.15, t4 + k as f64 + 0.85);
            if contiguous && *v as f64 >= SNR_DASH {
                steps += 1;
            } else {
                contiguous = false;
            }
        }
        let call_ok = call_runs >= 4;
        // too weak to key the on / off detector: the shape of the slot instead (the first dash well above the noise, the
        // callsign before it carrying energy, the quiet after the last dash: a steady carrier fails the last)
        let call_mean = self.mean_x(m, slot_start + 0.1, t4 - 0.3);
        let tail = self.mean_x(m, t4 + 4.3, t4 + 5.7);
        let weak_shape = mk[0] >= 1.4
            && !call_mean.is_nan()
            && !tail.is_nan()
            && call_mean >= 0.3 * mk[0]
            && tail <= 0.4 * mk[0];
        let heard = steps >= 1 && (found100 || call_ok || weak_shape);
        let who = ncdxf_beacon_at(m.band, self.true_of(slot_start) + 1.0);
        let gain = m.gain;
        let r1 = self.r1;
        for bi in m.bs.clone() {
            if self.list[bi].ncdxf_idx != who {
                continue;
            }
            let s = &mut self.stat[bi];
            let mut p = HistPt {
                t: slot_start + 5.0,
                snr: f32::NAN,
                heard: false,
            };
            if heard {
                p.snr = snr_from_excess(mk[0] as f64, r1, gain) as f32;
                p.heard = true;
                s.last_heard = slot_end;
                s.snr = p.snr;
                s.conf = if found100 && call_ok { 2 } else { 1 };
                s.steps = steps;
                for (o, &v) in s.step_snr.iter_mut().zip(&mk) {
                    *o = if v as f64 >= SNR_DASH {
                        snr_from_excess(v as f64, r1, gain) as f32
                    } else {
                        f32::NAN
                    };
                }
                let what = match steps {
                    4.. => "100 W to 0.1 W",
                    3 => "to 1 W",
                    2 => "to 10 W",
                    _ => "100 W only",
                };
                s.note = format!(
                    "{steps} of 4 power steps ({what}){}",
                    if call_ok { ", callsign keyed" } else { "" }
                );
            } else {
                s.steps = 0;
                s.step_snr = [f32::NAN; 4];
                s.note = "slot listened, nothing heard".into();
            }
            s.hist.push_back(p);
            while s.hist.front().is_some_and(|f| f.t < p.t - DAY) {
                s.hist.pop_front();
            }
        }
    }

    pub(super) fn end_run(&mut self, mi: usize, r0: Run) {
        let mut r = r0;
        if r.on {
            // the level of the run: the middle half (the edges are ramps of the window and the smoothing)
            let c = if r.dur > 0.06 {
                self.mean_x(&self.meas[mi], r.t0 + 0.25 * r.dur, r.t0 + 0.75 * r.dur)
            } else {
                f32::NAN
            };
            if !c.is_nan() {
                r.mean = c;
            }
            self.false_runs += 1;
        }
        let m = &mut self.meas[mi];
        m.runs.push_back(r);
        while m.runs.len() > 90 {
            m.runs.pop_front();
        }
        let kind = m.kind;
        if kind == Kind::Dashes && r.on {
            self.eval_dash(mi, r);
        }
        if kind == Kind::Letter {
            self.eval_letter(mi, r.t0 + r.dur);
        }
    }

    pub(super) fn spectrum(&mut self, gi: usize) {
        let mut p = [0f64; KM];
        {
            let g = &self.groups[gi];
            for i in 0..KM {
                self.tmp2[i] = g.y[(g.wr + i) % KM] * self.w2[i];
            }
        }
        self.fft2.run(&mut self.tmp2);
        for (j, v) in p.iter_mut().enumerate() {
            *v = self.tmp2[j].norm_sqr() as f64;
        }
        let i = self.fi;
        let t = self.t_of(i);
        let half = 0.5 * self.dt;
        let dt = self.dt;
        for mi in self.groups[gi].meas.clone() {
            let x = {
                let m = &mut self.meas[mi];
                let mut jc = m.j0;
                let s3 = if !m.wide {
                    p[(m.j0 + KM - 1) % KM] + p[m.j0] + p[(m.j0 + 1) % KM]
                } else {
                    let locked = m.on && m.jlock >= 0;
                    let (lo, hi, base) = if locked {
                        (-1, 1, m.jlock)
                    } else {
                        (-m.w, m.w, m.j0 as i32)
                    };
                    let mut s3 = 0.0;
                    for d in lo..=hi {
                        let j = (base + d).rem_euclid(KM as i32) as usize;
                        let sj = p[(j + KM - 1) % KM] + p[j] + p[(j + 1) % KM];
                        if sj > s3 {
                            s3 = sj;
                            jc = j;
                        }
                    }
                    m.jlock = jc as i32;
                    m.gain = gain_at(((jc + KM / 2) % KM) as f64 / KM as f64 - 0.5);
                    s3
                };
                // the noise floor: the 25 % point of the other bins, scaled to a mean
                let mut v: Vec<f64> = (0..KM)
                    .filter(|&j| {
                        let dj = (j as i32 - jc as i32).unsigned_abs() as usize;
                        dj.min(KM - dj) > 2
                    })
                    .map(|j| p[j])
                    .collect();
                let nv = v.len();
                let rk = ((nv + 2) / 4).max(1);
                v.select_nth_unstable_by(rk - 1, f64::total_cmp);
                let nb_inst = v[rk - 1] * rank_to_mean(nv, rk);
                let a = (1.0 - (-dt / 3.0).exp()).max(1.0 / (m.nb_count + 1) as f64);
                m.nb = if m.nb_count == 0 {
                    nb_inst
                } else {
                    m.nb + a * (nb_inst - m.nb)
                };
                m.nb_count += 1;
                let x = if m.nb > 0.0 {
                    ((s3 - 3.0 * m.nb) / m.nb) as f32
                } else {
                    0.0
                };
                let x = if x.is_finite() { x } else { 0.0 };
                m.xr[(i % RING_CAP as u64) as usize] = x;
                x
            };
            let (xs, settled) = {
                let m = &mut self.meas[mi];
                let xs = (x + m.x1 + m.x2) / 3.0;
                m.x2 = m.x1;
                m.x1 = x;
                (xs, m.nb_count >= 20)
            };
            if !settled {
                continue;
            }
            let te = t - dt;
            // on / off runs
            let mut ended: Vec<Run> = Vec::new();
            {
                let m = &mut self.meas[mi];
                if !m.on {
                    if xs > m.on_thr {
                        m.streak += 1;
                        if m.streak == 1 {
                            m.streak_t = te;
                        }
                        if m.streak >= 2 {
                            m.on = true;
                            m.streak = 0;
                            m.on_t0 = m.streak_t - half;
                            m.on_sum = 0.0;
                            m.on_cnt = 0;
                            if m.last_end > 0.0 && m.on_t0 > m.last_end {
                                ended.push(Run {
                                    t0: m.last_end,
                                    dur: m.on_t0 - m.last_end,
                                    on: false,
                                    mean: 0.0,
                                });
                            }
                        }
                    } else {
                        m.streak = 0;
                    }
                }
            }
            for r in ended.drain(..) {
                self.end_run(mi, r);
            }
            {
                let m = &mut self.meas[mi];
                if m.on {
                    m.on_sum += x as f64;
                    m.on_cnt += 1;
                    if xs < m.off_thr {
                        m.streak += 1;
                        if m.streak == 1 {
                            m.streak_t = te;
                        }
                        if m.streak >= 3 {
                            let r = Run {
                                t0: m.on_t0,
                                dur: m.streak_t - half - m.on_t0,
                                on: true,
                                mean: if m.on_cnt > 0 {
                                    (m.on_sum / m.on_cnt as f64) as f32
                                } else {
                                    0.0
                                },
                            };
                            m.on = false;
                            m.streak = 0;
                            m.last_end = r.t0 + r.dur;
                            ended.push(r);
                        }
                    } else {
                        m.streak = 0;
                    }
                }
            }
            for r in ended.drain(..) {
                self.end_run(mi, r);
            }
            // per kind
            let kind = self.meas[mi].kind;
            if kind == Kind::Ncdxf && self.clock_valid {
                // the latest slot that ended 0.5 s ago
                let tt = self.true_of(t) - 0.5;
                let slot_true = (tt / NCDXF_SLOT_SEC).floor() * NCDXF_SLOT_SEC - NCDXF_SLOT_SEC;
                let slot_stream = slot_true + self.clock_off;
                if slot_stream > self.meas[mi].slot_done {
                    self.meas[mi].slot_done = slot_stream;
                    self.eval_slot(mi, slot_stream);
                }
            } else if kind == Kind::Carrier {
                self.eval_carrier(mi, t);
            }
        }
    }

    pub(super) fn frame(&mut self) {
        let Some(fft) = self.fft1.as_mut() else {
            return;
        };
        for (v, w) in self.fbuf.iter_mut().zip(&self.w1) {
            *v *= *w;
        }
        fft.run(&mut self.fbuf);
        for g in &mut self.groups {
            g.y[g.wr] = self.fbuf[g.k];
            g.wr = (g.wr + 1) % KM;
            if g.count < KM {
                g.count += 1;
            }
            g.since += 1;
        }
        let any = self.groups.iter().any(|g| g.count >= KM && g.since >= KHOP);
        if any {
            for gi in 0..self.groups.len() {
                if self.groups[gi].count >= KM {
                    self.spectrum(gi);
                    self.groups[gi].since = 0;
                }
            }
            self.fi += 1;
            self.frames += 1;
        }
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        if x.is_empty() {
            return;
        }
        if !self.configured || self.groups.is_empty() {
            let mut s = 0.0;
            let mut c = 0usize;
            for v in x.iter().step_by(7) {
                s += clean(*v).norm_sqr() as f64;
                c += 1;
            }
            self.power_db = 10.0 * (s / c.max(1) as f64).max(1e-20).log10();
            return;
        }
        let mut e = 0.0;
        let mut ne = 0usize;
        let mut i = 0;
        while i < x.len() {
            let take = (x.len() - i).min(self.n - self.fpos);
            for k in 0..take {
                let v = clean(x[i + k]);
                self.fbuf[self.fpos + k] = v;
                if k % 5 == 0 {
                    e += v.norm_sqr() as f64;
                    ne += 1;
                }
            }
            self.fpos += take;
            i += take;
            if self.fpos == self.n {
                self.frame();
                self.fpos = 0;
            }
        }
        self.power_db =
            0.9 * self.power_db + 0.1 * 10.0 * (e / ne.max(1) as f64).max(1e-20).log10();
    }
}
