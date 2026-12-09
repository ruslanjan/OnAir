// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Reports: the pulse statistics, the beam width and the scan period.

use super::*;

impl RadarDec {
    pub(super) fn report(&mut self, t: f64, out: &mut Sink) {
        self.have = true;
        while self.pul.front().is_some_and(|p| p.t < t - SCAN_WINDOW) {
            self.pul.pop_front();
        }
        let w: Vec<Pulse> = self
            .pul
            .iter()
            .copied()
            .filter(|p| p.t > t - PRI_WINDOW)
            .collect();
        let mut cls = String::new();
        let (mut pri, mut spread, mut stag) = (0f64, 0f64, 0usize);
        if w.len() >= 12 {
            let mut d: Vec<f64> = w.windows(2).map(|p| p[1].t - p[0].t).collect();
            let md0 = median(d.clone());
            d.retain(|v| *v < 3.0 * md0);
            if d.len() < 10 {
                self.cnt = 0;
                self.cand.clear();
                return;
            }
            let md = median(d.clone());
            let within = d.iter().filter(|v| (*v - md).abs() < 0.006 * md).count();
            if within as f64 >= 0.85 * d.len() as f64 {
                cls = "constant PRI".into();
                pri = md;
            } else {
                for nn in 2..=8 {
                    let (mut ok, mut tot) = (0, 0);
                    for i in 0..d.len().saturating_sub(nn) {
                        tot += 1;
                        if (d[i] - d[i + nn]).abs() < 0.006 * d[i] {
                            ok += 1;
                        }
                    }
                    if tot >= 8 && ok as f64 >= 0.85 * tot as f64 {
                        stag = nn;
                        break;
                    }
                }
                if stag > 0 {
                    pri = d.iter().sum::<f64>() / d.len() as f64;
                    cls = format!("staggered PRI, {stag} positions");
                    let mut sorted: Vec<f64> = d[..d.len().min(stag)].to_vec();
                    sorted.sort_by(|a, b| a.total_cmp(b));
                    spread = (sorted[sorted.len() - 1] - sorted[0]) / pri;
                } else {
                    let (mut s, mut s2, mut k) = (0f64, 0f64, 0usize);
                    for &v in &d {
                        if v > 0.5 * md && v < 1.5 * md {
                            s += v;
                            s2 += v * v;
                            k += 1;
                        }
                    }
                    if k as f64 >= 0.7 * d.len() as f64 {
                        let m = s / k as f64;
                        let sd = (s2 / k as f64 - m * m).max(0.0).sqrt();
                        pri = m;
                        spread = sd / m;
                        cls = if sd / m < 0.12 {
                            "jittered PRI"
                        } else {
                            "irregular PRI"
                        }
                        .into();
                    }
                }
            }
            if cls == "constant PRI" {
                spread = 0.0;
            }
            if !cls.is_empty() {
                self.stag_us = if stag > 0 {
                    stagger_means(&d, stag)
                } else {
                    Vec::new()
                };
                self.spacings = d;
            } else {
                self.stag_us.clear();
            }
        }
        if cls.is_empty() {
            self.cnt = 0;
            self.cand.clear();
            if !self.cls.is_empty() && t - self.last_pulse_t > 3.0 {
                self.cls.clear();
                out.row("Emitter", "gone", "no pulses for 3 s", self.level_db);
            }
            return;
        }
        let ws: Vec<f64> = w.iter().map(|p| p.w).collect();
        let fs: Vec<f64> = w.iter().filter(|p| !p.f.is_nan()).map(|p| p.f).collect();
        let amp = w.iter().map(|p| p.amp).sum::<f64>() / w.len() as f64;
        self.pw = median(ws);
        self.if_hz = if fs.len() >= 5 { median(fs) } else { f64::NAN };
        self.level_db = 20.0 * ((amp.max(1e-12)) as f32 / self.mean.max(1e-12)).log10();
        self.pri = pri;
        self.prf_hz = 1.0 / pri;
        self.spread = spread;
        self.scan = self.scan_period();
        self.beam_deg = if self.scan > 0.0 {
            self.beamwidth_deg()
        } else {
            0.0
        };
        let fq = if self.if_hz.is_nan() { 0.0 } else { self.if_hz };
        let same = !self.cls.is_empty()
            && cls == self.cls
            && (pri - self.last_pri).abs() < 0.02 * self.last_pri;
        if same {
            self.last_pri += 0.2 * (pri - self.last_pri);
            self.cnt = 0;
            self.cand.clear();
            out.good(self.level_db, fq);
        } else {
            if self.cand == cls && (pri - self.cand_pri).abs() < 0.02 * self.cand_pri {
                self.cnt += 1;
            } else {
                self.cand = cls.clone();
                self.cand_pri = pri;
                self.cnt = 1;
            }
            if self.cnt >= 2 {
                self.cls = cls.clone();
                self.last_pri = pri;
                self.cnt = 0;
                self.cand.clear();
                out.good(self.level_db, fq);
                let inside = if self.if_hz.is_nan() {
                    "carrier inside the pulse not measurable".to_owned()
                } else {
                    format!("{:+.0} kHz from the tuned frequency", self.if_hz / 1000.0)
                };
                let sc = if self.scan > 0.0 {
                    format!(", antenna turn {:.2} s", self.scan)
                } else {
                    String::new()
                };
                out.row(
                    "Emitter",
                    format!("{:.0} Hz", self.prf_hz),
                    format!(
                        "{}, PRI {:.2} us (PRF {:.1} Hz), pulse width {:.3} us, {}{}",
                        cls,
                        pri * 1e6,
                        self.prf_hz,
                        self.pw * 1e6,
                        inside,
                        sc
                    ),
                    self.level_db,
                );
            }
        }
    }

    pub(super) fn beamwidth_deg(&self) -> f64 {
        let p = &self.pul;
        if p.len() < 3 || self.scan <= 0.0 {
            return 0.0;
        }
        let peak = p.iter().map(|q| q.amp).fold(0.0, f64::max);
        let half = peak * std::f64::consts::FRAC_1_SQRT_2;
        let cross = |a: usize, b: usize| {
            let d = p[b].amp - p[a].amp;
            let f = if d.abs() > 1e-12 {
                ((half - p[a].amp) / d).clamp(0.0, 1.0)
            } else {
                0.5
            };
            p[a].t + f * (p[b].t - p[a].t)
        };
        let mut runs = Vec::new();
        let (mut inr, mut t_start, mut cnt) = (false, 0f64, 0usize);
        for k in 0..p.len() {
            let above = p[k].amp >= half;
            if above && !inr {
                inr = true;
                cnt = 0;
                t_start = if k > 0 { cross(k - 1, k) } else { p[k].t };
            }
            if above {
                cnt += 1;
            } else if inr {
                inr = false;
                if cnt >= 3 {
                    runs.push(cross(k - 1, k) - t_start);
                }
            }
        }
        if runs.is_empty() {
            return 0.0;
        }
        let dwell = median(runs);
        if dwell > 0.5 * self.scan {
            return 0.0;
        }
        dwell * 360.0 / self.scan
    }

    pub(super) fn scan_period(&self) -> f64 {
        let p = &self.pul;
        if p.len() < 100 {
            return 0.0;
        }
        let t0 = p[0].t;
        let t1 = p[p.len() - 1].t;
        if t1 - t0 < 6.0 {
            return 0.0;
        }
        let dt = 0.02;
        let m = ((t1 - t0) / dt) as usize;
        if m < 200 {
            return 0.0;
        }
        let mut s = vec![0f64; m];
        let mut c = vec![0u32; m];
        for q in p {
            let i = ((q.t - t0) / dt) as usize;
            if i < m {
                s[i] = s[i].max(q.amp);
                c[i] += 1;
            }
        }
        let mut floor_amp = f64::MAX;
        for i in 0..m {
            if c[i] > 0 {
                floor_amp = floor_amp.min(s[i]);
            }
        }
        if floor_amp == f64::MAX {
            return 0.0;
        }
        for i in 0..m {
            s[i] = (if c[i] > 0 { s[i] } else { floor_amp }).max(1e-9).ln();
        }
        let mu = s.iter().sum::<f64>() / m as f64;
        for v in s.iter_mut() {
            *v -= mu;
        }
        let e0: f64 = s.iter().map(|v| v * v).sum();
        if e0 < 1e-9 {
            return 0.0;
        }
        let lmin = (0.8 / dt) as usize;
        let lmax = (m / 2).min((12.0 / dt) as usize);
        if lmax <= lmin {
            return 0.0;
        }
        let mut r = vec![0f64; lmax + 1];
        let (mut best, mut bl) = (0f64, 0usize);
        for l in lmin - 1..=lmax {
            let mut a = 0.0;
            for i in 0..m - l {
                a += s[i] * s[i + l];
            }
            r[l] = a / e0 * m as f64 / (m - l) as f64;
            if l >= lmin && r[l] > best {
                best = r[l];
                bl = l;
            }
        }
        let mn = s.iter().copied().fold(f64::MAX, f64::min);
        let mx = s.iter().copied().fold(f64::MIN, f64::max);
        if best < 0.5 || (mx - mn) * 8.686 < 4.0 {
            return 0.0;
        }
        for l in lmin..=bl {
            if r[l] >= 0.85 * best && r[l] >= r[l - 1] && r[l] >= r[lmax.min(l + 1)] {
                bl = l;
                break;
            }
        }
        bl as f64 * dt
    }
}
