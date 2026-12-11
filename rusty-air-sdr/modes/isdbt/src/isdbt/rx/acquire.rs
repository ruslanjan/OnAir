// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl IsdbtRx {
    // ---- acquisition: mode and guard from the cyclic prefix
    pub(super) fn acquire(&mut self) -> bool {
        struct Best {
            score: f64,
            m: u8,
            g: u8,
            pos: i64,
            corr: Cd,
        }
        let mut best = Best {
            score: 0.0,
            m: 0,
            g: 0,
            pos: 0,
            corr: (0.0, 0.0),
        };
        let dec = self.dec();
        let avail = self.buf.len();
        for m in 1..=3u8 {
            let n = fft_n(m) / dec;
            if (avail as f64) < 6.0 * (n + n / 4) as f64 + (n + n / 4) as f64 {
                continue;
            }
            let b = avail.min((if self.tsb != 0 { 32 } else { 8 }) * (n + n / 4) + n);
            let dn = b - n;
            let off = 0;
            let mut cum = vec![(0.0f64, 0.0f64); dn + 1];
            let mut en = vec![0.0f64; dn + 1];
            let (mut ar, mut ai, mut ea) = (0.0, 0.0, 0.0);
            for i in 0..dn {
                let a = self.buf[off + i];
                let c = self.buf[off + i + n];
                let (r, im) = cmul_conj(a, c);
                ar += r;
                ai += im;
                ea += 0.5 * (a.norm_sqr() + c.norm_sqr()) as f64;
                cum[i + 1] = (ar, ai);
                en[i + 1] = ea;
            }
            for g in 0..4u8 {
                let gg = guard_samples(m, g) / dec;
                let p = n + gg;
                if dn < gg || dn - gg < 3 * p {
                    continue;
                }
                let d = dn - gg;
                let mut f = vec![0.0f64; p];
                let mut fc = vec![(0.0f64, 0.0f64); p];
                let mut fe = vec![0.0f64; p];
                let mut cnt = vec![0u32; p];
                for i in 0..d {
                    let c = (cum[i + gg].0 - cum[i].0, cum[i + gg].1 - cum[i].1);
                    let e = en[i + gg] - en[i];
                    let r = if e > 1e-12 {
                        (c.0 * c.0 + c.1 * c.1).sqrt() / e
                    } else {
                        0.0
                    };
                    let j = i % p;
                    f[j] += r;
                    fc[j].0 += c.0;
                    fc[j].1 += c.1;
                    fe[j] += e;
                    cnt[j] += 1;
                }
                if self.tsb != 0 {
                    for j in 0..p {
                        f[j] = if fe[j] > 1e-12 {
                            (fc[j].0 * fc[j].0 + fc[j].1 * fc[j].1).sqrt() / fe[j] * cnt[j] as f64
                        } else {
                            0.0
                        };
                    }
                }
                let (mut mx, mut mean, mut arg) = (0.0, 0.0, 0);
                for j in 0..p {
                    if cnt[j] > 0 {
                        f[j] /= cnt[j] as f64;
                    }
                    mean += f[j];
                    if f[j] > mx {
                        mx = f[j];
                        arg = j;
                    }
                }
                mean /= p as f64;
                let ratio = if mean > 0.0 { mx / mean } else { 0.0 };
                let score = mx * ratio.min(12.0) / 12.0;
                if mx > 0.12 && ratio > 3.0 && score > best.score {
                    let c = cnt[arg].max(1) as f64;
                    best = Best {
                        score,
                        m,
                        g,
                        pos: self.base + off as i64 + arg as i64,
                        corr: (fc[arg].0 / c, fc[arg].1 / c),
                    };
                }
            }
        }
        if best.m == 0 {
            self.agree.0 = 0;
            return false;
        }
        self.detect = self.detect.max(1);
        if (best.m, best.g) == (self.agree.1, self.agree.2) {
            self.agree.0 += 1;
        } else {
            self.agree = (1, best.m, best.g);
        }
        if self.agree.0 < 2 {
            return false;
        }
        self.mode = best.m;
        self.gi = best.g;
        self.n = fft_n(self.mode) / dec;
        self.g = guard_samples(self.mode, self.gi) / dec;
        self.k = total_carriers(self.mode);
        self.kc = center_carrier(self.mode);
        let p = (self.n + self.g) as i64;
        let mut s = best.pos;
        while s < self.end() - 6 * p {
            s += p;
        }
        while s - p >= self.base + 16 {
            s -= p;
        }
        self.sym_start = s as f64;
        self.timing_acc = 0.0;
        self.cum_step = 0;
        self.clock_mark_sym = 0;
        self.cfo_phase = 0.0;
        self.cfo_phase_valid = false;
        self.eps_frac = -best.corr.1.atan2(best.corr.0) / (2.0 * PI);
        self.int_shift = 0;
        self.back = (self.g / 4).min(24);
        let fft = FftPlanner::new().plan_fft_forward(self.n);
        self.scratch = vec![Complex32::new(0.0, 0.0); fft.get_inplace_scratch_len()];
        self.fft = Some(fft);
        self.fbuf = vec![Complex32::new(0.0, 0.0); self.n];
        let spacing = self.fs / self.n as f64;
        self.r = ((60e3 / spacing).ceil() as i64).clamp(8, 80);
        self.spec.clear();
        self.spec_base = 0;
        self.hunt_fails = 0;
        self.since_hunt = 0;
        self.tmcc_ok = false;
        self.prev_tmcc.clear();
        self.tmcc_soft.clear();
        self.tmcc_failures = 0;
        self.abs_sym = 0;
        self.state = State::Hunting;
        true
    }

    pub(super) fn transform(&mut self, s: i64) {
        let w = s + self.g as i64 - self.back as i64;
        let n = self.n;
        let eps = self.eps_frac
            + if self.state == State::Locked {
                self.int_shift as f64
            } else {
                0.0
            };
        if self.cfo_phase_valid {
            self.cfo_phase -= 2.0 * PI * eps * (w - self.cfo_phase_w) as f64 / n as f64;
        }
        self.cfo_phase_w = w;
        self.cfo_phase_valid = true;
        self.cfo_phase %= 2.0 * PI;
        let k = w - self.base;
        for i in 0..n {
            let j = k + i as i64;
            self.fbuf[i] = if j >= 0 && (j as usize) < self.buf.len() {
                self.buf[j as usize]
            } else {
                Complex32::new(0.0, 0.0)
            };
        }
        super::super::ofdm::rotate(&mut self.fbuf, self.cfo_phase, -2.0 * PI * eps / n as f64);
        if let Some(f) = &self.fft {
            f.process_with_scratch(&mut self.fbuf, &mut self.scratch);
        }
        // take the timing loop's whole-sample steps back out (a phase ramp across the carriers)
        if self.cum_step != 0 {
            let st = -2.0 * PI * (self.cum_step.rem_euclid(n as i64)) as f64 / n as f64;
            super::super::ofdm::rotate(&mut self.fbuf[..n / 2], 0.0, st);
            super::super::ofdm::rotate(&mut self.fbuf[n / 2..], -st * (n / 2) as f64, st);
        }
    }

    pub(super) fn cp_track(&self, s: i64) -> (f64, f64) {
        let mut ms = [0f64; 13];
        let mut best = (-1.0, 0i64, (0.0, 0.0));
        let k0 = s - self.base;
        for d in -6i64..=6 {
            let (mut cr, mut ci) = (0.0, 0.0);
            let a0 = k0 + d;
            if a0 >= 0 && (a0 as usize) + self.g + self.n <= self.buf.len() {
                let a = &self.buf[a0 as usize..a0 as usize + self.g];
                let b = &self.buf[a0 as usize + self.n..a0 as usize + self.n + self.g];
                for (x, y) in a.iter().zip(b.iter()) {
                    cr += (x.re * y.re + x.im * y.im) as f64;
                    ci += (x.im * y.re - x.re * y.im) as f64;
                }
            } else {
                for i in 0..self.g as i64 {
                    let (r, im) = cmul_conj(self.at(s + d + i), self.at(s + d + i + self.n as i64));
                    cr += r;
                    ci += im;
                }
            }
            let m = (cr * cr + ci * ci).sqrt();
            ms[(d + 6) as usize] = m;
            if m > best.0 {
                best = (m, d, (cr, ci));
            }
        }
        let mut frac = 0.0;
        let bd = best.1;
        if bd > -6 && bd < 6 {
            let a = ms[(bd + 5) as usize];
            let b = ms[(bd + 6) as usize];
            let c = ms[(bd + 7) as usize];
            let den = a - 2.0 * b + c;
            if den < 0.0 {
                frac = 0.5 * (a - c) / den;
            }
        }
        (bd as f64 + frac, -best.2.1.atan2(best.2.0) / (2.0 * PI))
    }

    pub(super) fn track_clock(&mut self) {
        let tau = self.cum_step as f64 + self.timing_acc;
        if self.clock_mark_sym == 0 || self.symbols < self.clock_mark_sym {
            self.clock_mark_sym = self.symbols + 1;
            self.clock_mark_tau = tau;
            return;
        }
        let span = self.symbols - (self.clock_mark_sym - 1);
        if span < 200 || (tau - self.clock_mark_tau).abs() < 8.0 {
            return;
        }
        let eps = (tau - self.clock_mark_tau) / (span as f64 * (self.n + self.g) as f64);
        let adj = eps.clamp(-2e-4, 2e-4) * 0.8;
        self.resampler.scale_step(1.0 + adj);
        self.sro_ppm += adj * 1e6;
        self.clock_mark_sym = self.symbols + 1;
        self.clock_mark_tau = tau;
    }

    pub(super) fn step(&mut self) -> bool {
        let p = (self.n + self.g) as i64;
        let s = self.sym_start.round() as i64;
        if s + p + self.n as i64 + 32 > self.end() {
            return false;
        }
        if s - 16 < self.base {
            self.sym_start += p as f64;
            return true;
        }
        let (terr, eraw) = self.cp_track(s);
        self.timing_acc += 0.08 * terr;
        let mut step_now = 0;
        if self.timing_acc.abs() >= 1.0 {
            let st = self.timing_acc.round();
            self.sym_start += st;
            self.timing_acc -= st;
            step_now = st as i64;
        }
        let d = wrap(eraw - self.eps_frac);
        self.eps_frac += 0.15 * d;
        if self.eps_frac > 0.5 || self.eps_frac < -0.5 {
            let st = if self.eps_frac > 0.0 { 1.0 } else { -1.0 };
            self.eps_frac -= st;
            if self.state == State::Locked {
                self.int_shift += st as i64;
            }
        }
        self.transform(s);
        self.cum_step += step_now;
        self.track_clock();
        self.sym_start += p as f64;
        if self.state == State::Hunting {
            self.hunt_store();
        } else {
            self.process_locked();
        }
        self.abs_sym += 1;
        self.symbols += 1;
        true
    }

    pub(super) fn bin_of(&self, k: i64) -> usize {
        (k - self.kc as i64).rem_euclid(self.n as i64) as usize
    }

    // ---- TMCC search
    pub(super) fn hunt_store(&mut self) {
        let r = self.r;
        let w: Vec<Complex32> = (0..self.k as i64 + 2 * r)
            .map(|j| self.fbuf[self.bin_of(j - r)])
            .collect();
        if self.spec.is_empty() {
            self.spec_base = self.abs_sym;
        }
        self.spec.push(w);
        self.since_hunt += 1;
        if self.spec.len() >= 2 * SYMBOLS_PER_FRAME + 16 && self.since_hunt >= 100 {
            self.since_hunt = 0;
            if self.hunt() {
                self.state = State::Locked;
                self.lock_events += 1;
                self.spec = Vec::new();
            } else if self.want_tsb != 0 {
                let w = self.want_tsb;
                self.want_tsb = 0;
                self.tried3 = true;
                self.spec.clear();
                self.set_tsb(w);
            } else {
                self.hunt_fails += 1;
                if self.hunt_fails >= 8 {
                    self.spec.clear();
                    self.detect = 1;
                    self.next_candidate();
                    return;
                }
                self.spec.drain(..100);
                self.spec_base += 100;
            }
        }
    }

    pub(super) fn unturn(&self, s: i64) -> Complex32 {
        let th = 2.0 * PI * s as f64 * self.g as f64 / self.n as f64;
        Complex32::new(th.cos() as f32, -th.sin() as f32)
    }

    pub(super) fn hunt(&mut self) -> bool {
        let h = self.spec.len();
        let r = self.r;
        let mut b = vec![0f32; h];
        for s in -r..=r {
            let un = self.unturn(s);
            for pos in first_position(self.tsb)..=last_position(self.tsb) {
                for diff in [true, false] {
                    let ks = tmcc_carriers(self.mode, pos, diff);
                    b[0] = 0.0;
                    for nn in 1..h {
                        let (mut num, mut den) = (0.0f64, 0.0f64);
                        for &k in &ks {
                            let j = (k as i64 + s + r) as usize;
                            let a = self.spec[nn][j];
                            let c = self.spec[nn - 1][j];
                            num += (a * c.conj() * un).re as f64;
                            den += (a.norm() * c.norm()) as f64;
                        }
                        b[nn] = if den > 0.0 { (-num / den) as f32 } else { 0.0 };
                    }
                    if self.try_decode(&b, s, pos, diff) {
                        return true;
                    }
                    if self.want_tsb != 0 {
                        return false;
                    }
                }
            }
        }
        false
    }

    pub(super) fn all_segments_agree(
        &self,
        s: i64,
        f: usize,
        info: &[u8; TMCC_INFO_BITS],
        even: bool,
        q: &Params,
    ) -> bool {
        let Some(seg) = segment_layout(q) else {
            return false;
        };
        let un = self.unturn(s);
        let exp = [
            tmcc_frame_bits(info, even, true),
            tmcc_frame_bits(info, even, false),
        ];
        let r = self.r;
        let (mut used, mut c, mut mag) = (0, 0.0f64, 0.0f64);
        for pos in 0..SEGMENTS {
            let sn = SEGMENT_AT_POSITION[pos];
            if seg[sn].layer.is_none() {
                continue;
            }
            used += 1;
            let ks = tmcc_carriers(self.mode, pos, seg[sn].diff);
            let e = &exp[if seg[sn].diff { 0 } else { 1 }];
            for i in 1..SYMBOLS_PER_FRAME {
                let nn = f + i;
                if nn >= self.spec.len() {
                    break;
                }
                for &k in &ks {
                    let j = k as i64 + s + r;
                    if j < 0 || j as usize >= self.spec[nn].len() {
                        continue;
                    }
                    let a = self.spec[nn][j as usize];
                    let cc = self.spec[nn - 1][j as usize];
                    let num = (a * cc.conj() * un).re as f64;
                    c += -num * if e[i] != 0 { 1.0 } else { -1.0 };
                    mag += (a.norm() * cc.norm()) as f64;
                }
            }
        }
        used > 0 && mag > 0.0 && c / mag > 0.3
    }

    pub(super) fn base_params(&self) -> Params {
        Params {
            mode: self.mode,
            guard: self.gi,
            bw_mhz: self.bw,
            tsb: self.tsb,
            ..Params::default()
        }
    }
}
