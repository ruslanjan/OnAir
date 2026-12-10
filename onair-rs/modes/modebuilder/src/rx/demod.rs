// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The sample path: interpolation, demodulation, burst acquisition and the symbol clock.

use super::*;

impl Core {
    pub(super) fn interp(&self, t: f64) -> Cf {
        let i = t.floor() as i64;
        let m = t - i as f64;
        let at = |k: i64| -> Cf {
            let j = k - self.buf_base;
            if j >= 0 && (j as usize) < self.buf.len() {
                self.buf[j as usize]
            } else {
                Cf::default()
            }
        };
        let h0 = (-m * (m - 1.0) * (m - 2.0) / 6.0) as f32;
        let h1 = ((m + 1.0) * (m - 1.0) * (m - 2.0) / 2.0) as f32;
        let h2 = (-(m + 1.0) * m * (m - 2.0) / 2.0) as f32;
        let h3 = ((m + 1.0) * m * (m - 1.0) / 6.0) as f32;
        at(i - 1) * h0 + at(i) * h1 + at(i + 1) * h2 + at(i + 2) * h3
    }

    pub(super) fn sample1(&mut self, z: Cf) {
        let sps = self.sps;
        let nz = f64::from(z.norm_sqr());
        self.pw += (nz - self.pw) * self.apw;
        self.pw_s += (nz - self.pw_s) * self.apw_s;
        if (self.n1 as f64) < self.warmup {
            self.noise = self.pw_s.max(1e-12);
        } else {
            // the noise floor: falls quickly, follows the level slowly while nothing is there,
            // creeps up under a signal that never stops
            if self.pw_s < self.noise {
                self.noise += (self.pw_s - self.noise) * 4.0 * self.apw_s;
            } else if self.pw_s < self.noise * self.thr_lin {
                self.noise += (self.pw_s - self.noise) * self.apw_s / 8.0;
            } else {
                self.noise *= self.rise_s;
            }
            self.noise = self.noise.max(1e-12);
            if self.d.squelch_db <= 0.0 {
                self.open = true;
            } else if self.pw_s > self.noise * self.thr_lin {
                self.open = true;
                self.hang_left = self.hang_s;
            } else if self.hang_left > 0.0 {
                self.hang_left -= 1.0;
            } else {
                self.open = false;
            }
            let jump = self.open && self.was_open && self.pw > self.acq_pw * 8.0;
            self.acq_pw += (self.pw - self.acq_pw) * self.peak_decay;
            if !self.acquiring && ((self.open && !self.was_open) || jump) {
                self.acquiring = true;
                self.acq_start = self.n1 + self.mf_delay - sps as i64;
                self.acq_pw = self.pw;
            }
            self.was_open = self.open;
        }
        let v = if self.fsk {
            let p = z * self.prev_z.conj();
            self.prev_z = z;
            let f = if p.re == 0.0 && p.im == 0.0 {
                0.0
            } else {
                f64::from(p.im).atan2(f64::from(p.re)) * self.fs1 / (2.0 * PI)
            };
            Cf::new((f / self.dev) as f32, 0.0)
        } else if self.envelope {
            Cf::new(z.norm(), 0.0)
        } else {
            z
        };
        // matched filter
        let y = if !self.rrc.is_empty() {
            let l = self.rrc.len();
            self.rrc_hist[self.rrc_pos] = v;
            self.rrc_hist[self.rrc_pos + l] = v;
            self.rrc_pos = (self.rrc_pos + 1) % l;
            let h = &self.rrc_hist[self.rrc_pos..self.rrc_pos + l];
            h.iter()
                .zip(&self.rrc)
                .fold(Cf::default(), |a, (x, t)| a + x * t)
        } else {
            let old = self.mf_ring[self.mf_pos];
            self.mf_sum += Complex64::new(f64::from(v.re - old.re), f64::from(v.im - old.im));
            self.mf_ring[self.mf_pos] = v;
            self.mf_pos = (self.mf_pos + 1) % self.mf_len;
            if self.mf_pos == 0 {
                // no drift of the running sum
                self.mf_sum = self.mf_ring.iter().fold(Complex64::default(), |a, x| {
                    a + Complex64::new(f64::from(x.re), f64::from(x.im))
                });
            }
            let s = self.mf_sum / self.mf_len as f64;
            Cf::new(s.re as f32, s.im as f32)
        };
        self.buf.push_back(y);
        self.n1 += 1;
        if self.acquiring {
            if ((self.n1 - self.acq_start) as f64) < self.acq_len {
                return;
            }
            self.acquire();
            self.acquiring = false;
        }
        while self.t_next.floor() + 2.0 < self.n1 as f64 {
            self.strobe();
        }
        let keep = (self.t_next - sps).floor() as i64 - 4;
        while self.buf_base < keep && !self.buf.is_empty() {
            self.buf.pop_front();
            self.buf_base += 1;
        }
    }

    /// The start of a burst: symbol timing from the energy at the symbol rate (Oerder & Meyr),
    /// the levels, the PSK frequency.
    pub(super) fn acquire(&mut self) {
        let a = self.acq_start.max(self.buf_base);
        let b = self.n1;
        if b - a < 8 {
            return;
        }
        let sps = self.sps;
        let fsk = self.fsk;
        let at = |s: &Self, k: i64| s.buf[(k - s.buf_base) as usize];
        let mut c = 0.0;
        if !self.psk {
            let (mut mn, mut mx) = (1e300f64, -1e300f64);
            for k in a + (b - a) / 4..b {
                let r = f64::from(at(self, k).re);
                if fsk && r.abs() > 1.4 {
                    continue;
                }
                mn = mn.min(r);
                mx = mx.max(r);
            }
            if mn > mx {
                mn = 0.0;
                mx = 0.0;
            }
            c = (mn + mx) / 2.0;
        }
        let mut x = Complex64::default();
        for k in a..b {
            let y = at(self, k);
            if fsk && y.re.abs() > 1.4 {
                continue;
            }
            let w = if self.psk {
                f64::from(y.norm_sqr())
            } else {
                (f64::from(y.re).clamp(-1.6, 1.6) - c).powi(2)
            };
            let ph = -2.0 * PI * (k as f64).rem_euclid(sps) / sps;
            x += Complex64::new(ph.cos(), ph.sin()) * w;
        }
        if x.norm() > 0.0 {
            let mut phase = -x.arg() / (2.0 * PI) * sps;
            if phase < 0.0 {
                phase += sps;
            }
            let lowest = (a as f64 + 1.0).max(self.buf_base as f64 + sps / 2.0 + 2.0);
            let from = lowest.max(self.t_next - sps);
            let mut t = (from / sps).floor() * sps + phase;
            while t < from {
                t += sps;
            }
            self.t_next = t;
        }
        self.loop_int = 0.0;
        self.since_open = 0;
        let m = self.m;
        if !self.psk {
            let mut v: Vec<f64> = Vec::new();
            let mut t = self.t_next;
            while t + 2.0 < b as f64 {
                let r = f64::from(self.interp(t).re);
                if !fsk || r.abs() < 1.4 {
                    v.push(r);
                }
                t += sps;
            }
            if v.len() < 4 {
                v = vec![if fsk { -1.0 } else { 0.0 }, 1.0];
            }
            if v.len() > 7 {
                v.drain(..2);
            }
            v.sort_by(f64::total_cmp);
            if self.d.modulation == Mod::Ask {
                // ASK's lowest level is a quarter of the highest, never off: a value far below
                // it is the edge of the burst (the C++ took it as the lowest level)
                let top = v[v.len() - 1];
                v.retain(|x| *x >= 0.15 * top);
            }
            let p5 = v[0];
            let p95 = v[v.len() - 1];
            if fsk && m == 2 {
                self.lo = p5.clamp(-1.6, 1.6);
                self.hi = p95.clamp(-1.6, 1.6);
                if self.hi - self.lo < 0.35 {
                    let mid = (self.hi + self.lo) / 2.0;
                    if mid.abs() < 0.25 {
                        self.lo = -1.0;
                        self.hi = 1.0;
                    } else if mid > 0.0 {
                        self.hi = mid;
                        self.lo = mid - 2.0;
                    } else {
                        self.lo = mid;
                        self.hi = mid + 2.0;
                    }
                }
            } else if fsk {
                // more levels: the nominal deviation, shifted to fit the symbols of the burst
                // start, sampled at the widest eye near the timing estimate
                let mut sv: Vec<f64> = Vec::new();
                let mut best_var = -1.0;
                for k in -8..=8 {
                    let mut cand = Vec::new();
                    let mut t = self.t_next + f64::from(k) * sps / 32.0;
                    while t + 2.0 < b as f64 {
                        if t >= self.buf_base as f64 + 2.0 {
                            let r = f64::from(self.interp(t).re);
                            if r.abs() < 1.4 {
                                cand.push(r);
                            }
                        }
                        t += sps;
                    }
                    if cand.len() > 7 {
                        cand.drain(..2);
                    }
                    if cand.len() < 2 {
                        continue;
                    }
                    let mean = cand.iter().sum::<f64>() / cand.len() as f64;
                    let var =
                        cand.iter().map(|r| (r - mean).powi(2)).sum::<f64>() / cand.len() as f64;
                    if var > best_var * (1.0 + 1e-9) || (k == 0 && var >= best_var) {
                        best_var = var;
                        sv = cand;
                    }
                }
                let sp = 2.0 / (m - 1) as f64;
                let (mut best_c, mut best_cost) = (0.0, 1e300);
                let mn = sv.iter().copied().fold(f64::INFINITY, f64::min);
                let mx = sv.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                let outer = !sv.is_empty() && mx - mn > 2.0 - sp && mx - mn < 2.0 + sp;
                for i in -20..=20 {
                    let cc = sp / 2.0 * f64::from(i) / 20.0;
                    let mut cost = 0.0;
                    for &r in &sv {
                        let q = ((r - cc + 1.0) / sp).round().clamp(0.0, (m - 1) as f64);
                        let dd = r - cc - (-1.0 + q * sp);
                        cost += (dd * dd).min(sp * sp / 4.0);
                    }
                    if cost < best_cost {
                        best_cost = cost;
                        best_c = cc;
                    }
                }
                self.lo = if outer { mn } else { -1.0 + best_c };
                self.hi = if outer { mx } else { 1.0 + best_c };
            } else {
                self.lo = if self.d.modulation == Mod::Ook {
                    p5.min(self.noise.sqrt())
                } else {
                    p5
                };
                self.hi = p95.max(self.lo * 2.0 + 1e-9);
            }
        } else {
            // the level, and the frequency from the M-th power of the symbols of the block
            let (mut s, mut wsum) = (0.0, 0.0);
            let mut n = 0;
            let mut f = Complex64::default();
            let mut prev = Complex64::default();
            let mut t = self.t_next;
            while t + 2.0 < b as f64 {
                let c = self.interp(t);
                let y = Complex64::new(f64::from(c.re), f64::from(c.im));
                s += y.norm();
                let p = y.powu(m as u32);
                if n > 0 {
                    f += p * prev.conj();
                    wsum += p.norm() * prev.norm();
                }
                prev = p;
                n += 1;
                t += sps;
            }
            self.agc = if n > 0 { s / f64::from(n) } else { 1.0 }.max(1e-9);
            self.cfreq = if n > 3 && f.norm() > 0.5 * wsum {
                f.arg() / m as f64
            } else {
                0.0
            };
            self.cph = 0.0;
        }
    }

    pub(super) fn strobe(&mut self) {
        let sps = self.sps;
        let m = self.m;
        let y = self.interp(self.t_next);
        let ym = self.interp(self.t_next - sps / 2.0);
        self.since_open = self.since_open.saturating_add(1);
        let level;
        let mut e;
        if !self.psk {
            let fsk = self.fsk;
            let r = f64::from(y.re);
            let c = (self.hi + self.lo) / 2.0;
            let sc = ((self.hi - self.lo) / 2.0).max(1e-9);
            let q = (r - self.lo) / (self.hi - self.lo).max(1e-9) * (m - 1) as f64;
            level = (q.round().clamp(0.0, (m - 1) as f64)) as usize;
            if self.open && (!fsk || r.abs() < 1.4) {
                let a = if self.since_open < 24 { 0.1 } else { 0.03 };
                let x = level as f64 / (m - 1) as f64;
                let err = r - (self.lo + x * (self.hi - self.lo));
                self.lo += a * err * (1.0 - x);
                self.hi += a * err * x;
                if fsk && self.hi - self.lo < 0.3 {
                    let mid = (self.hi + self.lo) / 2.0;
                    self.hi = mid + 0.15;
                    self.lo = mid - 0.15;
                }
                if !fsk && self.hi - self.lo < 1e-9 {
                    self.hi = self.lo + 1e-9;
                }
            }
            let aa = (f64::from(self.y_prev.re) - c) / sc;
            let bb = (r - c) / sc;
            let mi = (f64::from(ym.re) - c) / sc;
            e = (bb - aa) * mi * 0.5;
            if fsk && (r.abs() > 1.4 || ym.re.abs() > 1.4 || self.y_prev.re.abs() > 1.4) {
                e = 0.0;
            }
            self.y_prev = y;
            if self.present() && (!fsk || r.abs() < 1.4) {
                self.sig.push_level(r, level, self.lo, self.hi);
            }
        } else {
            let a = f64::from(y.norm());
            if self.open {
                self.agc += 0.05 * (a - self.agc);
            }
            let g = (1.0 / self.agc.max(1e-12)) as f32;
            let rotc = Cf::new((-self.cph).cos() as f32, (-self.cph).sin() as f32);
            let z = y * g * rotc;
            let zm = ym * g * rotc;
            let zp = self.y_prev * g * rotc;
            let ang = f64::from(z.im).atan2(f64::from(z.re));
            let step = 2.0 * PI / m as f64;
            let idx = ((ang / step).round() as i64).rem_euclid(m as i64) as usize;
            let pe = wrap(ang - step * idx as f64);
            if self.open {
                let (kp, kf) = if self.since_open < 32 {
                    (0.25, 0.02)
                } else {
                    (0.1, 0.004)
                };
                self.cfreq += kf * pe;
                self.cph = wrap(self.cph + self.cfreq + kp * pe);
            }
            let dz = z - zp;
            e = f64::from(dz.re * zm.re + dz.im * zm.im) * 0.5;
            self.y_prev = y;
            if self.present() {
                self.sig.push_point(z, idx, self.cfreq);
            }
            level = if self.d.differential {
                let dv = (idx + m - self.prev_idx) % m;
                self.prev_idx = idx;
                dv
            } else {
                idx
            };
        }
        let e = if e.is_finite() {
            e.clamp(-1.0, 1.0)
        } else {
            0.0
        };
        if self.open {
            let (kp, ki) = if self.since_open < 16 {
                (0.12, 0.0004)
            } else {
                (0.06, 0.0001)
            };
            self.loop_int = (self.loop_int + ki * e * sps).clamp(-0.003 * sps, 0.003 * sps);
            self.t_next += sps - kp * e * sps - self.loop_int;
        } else {
            self.t_next += sps - self.loop_int;
        }
        self.s.push(level as u8);
        self.s_open.push(self.open);
        self.s_snr
            .push((10.0 * (self.pw / self.noise).max(1e-12).log10()) as f32);
        self.t_pos.push((self.t_next - sps) * self.dec as f64);
        let pending = self.s.len() as i64 - (self.search_from - self.sym_base);
        if pending >= self.need_syms + self.sync_syms + self.chunk || self.s.len() > MAX_SYMBOLS {
            self.process(false);
        }
    }
}
