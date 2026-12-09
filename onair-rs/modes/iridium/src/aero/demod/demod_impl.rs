// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Demod {
    /// fs_in: rate of the samples handed to feed(); search_hz: how far from 0 Hz the carrier may be
    pub fn new(rate: u32, fs_in: f64, search_hz: f64) -> Demod {
        let msk = !oqpsk_rate(rate);
        let (decim, fs_d, dfir, mf) = if msk {
            let decim = ((fs_in / (8.0 * rate as f64)).floor() as usize).max(1);
            let fs_d = fs_in / decim as f64;
            let dfir = if decim > 1 {
                Fir::new(lowpass(34 * decim + 1, 0.42 / decim as f64))
            } else {
                Fir::default()
            };
            let sps = fs_d / rate as f64;
            let l = 2 * sps.floor() as usize + 1;
            let h = (0..l)
                .map(|n| {
                    let t = (n as f64 - (l - 1) as f64 / 2.0) / sps;
                    if t.abs() < 1.0 {
                        (PI * t / 2.0).cos() as f32
                    } else {
                        0.0
                    }
                })
                .collect();
            (decim, fs_d, dfir, Fir::new(h))
        } else {
            let sps = 2.0 * fs_in / rate as f64;
            let l = 2 * (4.0 * sps).floor() as usize + 1;
            let h = (0..l)
                .map(|n| rrc((n as f64 - (l - 1) as f64 / 2.0) / sps, rrc_alpha(rate)) as f32)
                .collect();
            (1, fs_in, Fir::default(), Fir::new(h))
        };
        let step = fs_d / rate as f64;
        let dl = if dfir.len() > 0 {
            (dfir.len() - 1) as f64 / 2.0
        } else {
            0.0
        };
        let pipe_bits =
            ((dl / fs_in + (mf.len() - 1) as f64 / 2.0 / fs_d) * rate as f64).round() as i32;
        let bin_wanted = if msk { 2.5 } else { 6.0 };
        let mut acq_n = 1usize;
        while acq_n < 1 << 16 && fs_d / acq_n as f64 > bin_wanted {
            acq_n <<= 1;
        }
        let total_bits = frame_format(rate)
            .map(|f| f.total_bits() as u64)
            .unwrap_or(4200);
        Demod {
            rate,
            msk,
            fs_in,
            fs_d,
            search_hz,
            decim,
            dfir,
            dec_phase: 0,
            mf,
            mix_hz: 0.0,
            mix_phase: 0.0,
            mix_moved: false,
            acq_n,
            acq_fill: 0,
            acq_done: 0,
            acq_buf: vec![C::new(0.0, 0.0); acq_n],
            acq_pow: vec![0.0; acq_n],
            fft: FftF::new(acq_n),
            acq: false,
            every_block: true,
            acq_metric: 0.0,
            bits_since_acq: 0,
            mf_ring: [C::new(0.0, 0.0); MF_RING],
            mf_idx: -1,
            t_next: 0.0,
            step,
            t_rate: 0.0,
            theta: 0.0,
            omega: 0.0,
            pend_omega: 0.0,
            pend_bits: 0,
            pipe_bits,
            r1: C::new(0.0, 0.0),
            r2: C::new(0.0, 0.0),
            prev_v: 0.0,
            k: 0,
            amp: 0.0,
            mu: 0.0,
            m2: 0.0,
            total_bits,
            framer: Framer::new(rate),
        }
    }

    pub fn bit_rate(&self) -> u32 {
        self.rate
    }
    pub fn acquired(&self) -> bool {
        self.acq
    }
    pub fn synced(&self) -> bool {
        self.acq && self.framer.synced()
    }
    pub fn data_lock(&self) -> bool {
        self.acq && self.framer.data_lock()
    }
    pub fn acq_metric(&self) -> f32 {
        self.acq_metric
    }
    pub fn freq_hz(&self) -> f64 {
        self.mix_hz + self.omega * self.rate as f64 / (2.0 * PI)
    }
    pub fn ebn0_db(&self) -> f32 {
        if !self.acq {
            return 0.0;
        }
        let var = self.m2 - self.mu * self.mu;
        if self.mu <= 0.0 || var <= 1e-20 {
            return 0.0;
        }
        (10.0 * (self.mu * self.mu / (2.0 * var)).log10()) as f32
    }

    pub(super) fn start_acq(&mut self) {
        self.acq = false;
        self.mix_hz = 0.0;
        self.mix_moved = true;
        self.acq_fill = 0;
        self.acq_done = 0;
        self.acq_pow.iter_mut().for_each(|v| *v = 0.0);
    }

    pub fn reset(&mut self) {
        self.mix_phase = 0.0;
        self.dfir.clear();
        self.mf.clear();
        self.dec_phase = 0;
        self.start_acq();
        self.acq_metric = 0.0;
        self.framer.reset();
        self.reset_loops();
    }

    pub(super) fn reset_loops(&mut self) {
        self.mf_idx = -1;
        self.t_next = 0.0;
        self.t_rate = 0.0;
        self.theta = 0.0;
        self.omega = 0.0;
        self.pend_omega = 0.0;
        self.pend_bits = 0;
        self.r1 = C::new(0.0, 0.0);
        self.r2 = C::new(0.0, 0.0);
        self.prev_v = 0.0;
        self.k = 0;
        self.amp = 0.0;
        self.mu = 0.0;
        self.m2 = 0.0;
        self.bits_since_acq = 0;
        self.mf_ring = [C::new(0.0, 0.0); MF_RING];
    }

    pub(super) fn acq_evaluate(&mut self) {
        let n = self.acq_n as i64;
        let bin = self.fs_d / n as f64;
        let mut s = self.acq_pow.clone();
        let mid = s.len() / 2;
        s.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let med = s[mid].max(1e-30) as f64;
        let l = self.rate as f64 / 2.0 / bin;
        let cmax = ((2.0 * self.search_hz / bin) as i64).min((n as f64 / 2.0 - l - 2.0) as i64);
        let pw = &self.acq_pow;
        let p = |i: i64| pw[(((i % n) + n) % n) as usize] as f64;
        let line = |x: f64| p(x.floor() as i64).max(p(x.ceil() as i64));
        let mut best = 0.0;
        let mut bc = 0i64;
        for c in -cmax..=cmax {
            let m = line(c as f64 + l) + line(c as f64 - l);
            if m > best {
                best = m;
                bc = c;
            }
        }
        let metric = (best / (2.0 * med)) as f32;
        let thr = 2.2 + 9.8 * (ACQ_MIN_BLOCKS as f64 / self.acq_done.max(1) as f64).sqrt();
        if metric.is_nan() || (metric as f64) < thr {
            self.acq_metric = if metric.is_finite() { metric } else { 0.0 };
            if self.acq_done >= ACQ_MAX_BLOCKS {
                self.start_acq();
            }
            return;
        }
        let refine = |x: f64| {
            let mut i0 = x.floor() as i64;
            if p(i0 + 1) > p(i0) {
                i0 += 1;
            }
            let (a, b, c) = (p(i0 - 1), p(i0), p(i0 + 1));
            let d = a - 2.0 * b + c;
            let off = if d.abs() > 1e-30 {
                0.5 * (a - c) / d
            } else {
                0.0
            };
            (i0 as f64 + off.clamp(-0.5, 0.5)) * bin
        };
        let fp = refine(bc as f64 + l);
        let fm = refine(bc as f64 - l);
        let df = (fp + fm) / 4.0;
        self.acq_metric = metric;
        if !df.is_finite() {
            self.start_acq();
            return;
        }
        self.mix_hz += df;
        self.mix_moved = true;
        self.dfir.clear();
        self.mf.clear();
        self.dec_phase = 0;
        self.reset_loops();
        self.acq = true;
    }

    /// Feed samples; decoded frames are appended to `out`.
    pub fn feed(&mut self, x: &[C], out: &mut Vec<FrameEvent>) {
        let mut inc = -2.0 * PI * self.mix_hz / self.fs_in;
        for &v in x {
            let osc = C::new(self.mix_phase.cos() as f32, self.mix_phase.sin() as f32);
            self.mix_phase += inc;
            if self.mix_phase > PI {
                self.mix_phase -= 2.0 * PI;
            } else if self.mix_phase < -PI {
                self.mix_phase += 2.0 * PI;
            }
            let y = v * osc;
            if self.decim > 1 {
                self.dfir.push(y);
                self.dec_phase += 1;
                if self.dec_phase < self.decim {
                    continue;
                }
                self.dec_phase = 0;
                let z = self.dfir.out();
                self.sample_d(z, out);
            } else {
                self.sample_d(y, out);
            }
            if self.mix_moved {
                self.mix_moved = false;
                inc = -2.0 * PI * self.mix_hz / self.fs_in;
            }
        }
    }

    pub(super) fn sample_d(&mut self, z: C, out: &mut Vec<FrameEvent>) {
        if !self.acq {
            self.acq_buf[self.acq_fill] = z * z;
            self.acq_fill += 1;
            if self.acq_fill == self.acq_n {
                self.fft.forward(&mut self.acq_buf);
                for i in 0..self.acq_n {
                    self.acq_pow[i] += self.acq_buf[i].norm_sqr();
                }
                self.acq_fill = 0;
                self.acq_done += 1;
                let d = self.acq_done;
                if d >= ACQ_MIN_BLOCKS && (self.every_block || d & (d - 1) == 0) {
                    self.acq_evaluate();
                }
            }
            return;
        }
        self.mf.push(z);
        let m = self.mf.out();
        self.mf_idx += 1;
        self.mf_ring[(self.mf_idx as usize) & (MF_RING - 1)] = m;
        if self.mf_idx < self.mf.len() as i64 {
            self.t_next = self.mf_idx as f64 + 1.0;
            return;
        }
        while self.t_next + 2.0 <= self.mf_idx as f64 {
            let i0 = self.t_next.floor() as i64;
            let u = (self.t_next - i0 as f64) as f32;
            let r = |i: i64| self.mf_ring[(i as usize) & (MF_RING - 1)];
            let (p0, p1, p2, p3) = (r(i0 - 1), r(i0), r(i0 + 1), r(i0 + 2));
            let c1 = -p0 / 3.0 - p1 / 2.0 + p2 - p3 / 6.0;
            let c2 = p0 / 2.0 - p1 + p2 / 2.0;
            let c3 = -p0 / 6.0 + p1 / 2.0 - p2 / 2.0 + p3 / 6.0;
            let y = ((c3 * u + c2) * u + c1) * u + p1;
            let adv = self.bit(y, out);
            self.t_next += if adv.is_finite() { adv } else { self.step };
            let lo = self.mf_idx as f64 - (MF_RING - 8) as f64;
            if self.t_next < lo {
                self.t_next = lo;
            }
            if !self.acq {
                return;
            }
        }
    }

    pub(super) fn bit(&mut self, y: C, out: &mut Vec<FrameEvent>) -> f64 {
        let rot = C::new(self.theta.cos() as f32, -self.theta.sin() as f32);
        let r = y * rot;
        let q = self.k & 1 == 0;
        let v = if q { r.im } else { r.re };
        let av = v.abs();
        if self.k == 0 {
            self.amp = if av > 0.0 { av as f64 } else { 1e-6 };
        }
        self.amp += 0.01 * (av as f64 - self.amp);
        let amp_f = self.amp.max(1e-12);
        let sgn = |x: f32| if x >= 0.0 { 1.0 } else { -1.0 };
        let mut eps = if q {
            -(r.re as f64) * sgn(r.im)
        } else {
            r.im as f64 * sgn(r.re)
        };
        eps = (eps / amp_f).clamp(-1.0, 1.0);
        if !eps.is_finite() {
            eps = 0.0;
        }
        let bn = if self.bits_since_acq < 400 {
            0.03
        } else {
            0.012
        };
        let zeta = 0.707;
        let th = bn / (zeta + 0.25 / zeta);
        let den = 1.0 + 2.0 * zeta * th + th * th;
        let (kp, ki) = (4.0 * zeta * th / den, 4.0 * th * th / den);
        self.theta += self.omega + kp * eps;
        self.omega += ki * eps;
        if self.theta > PI {
            self.theta -= 2.0 * PI;
        } else if self.theta < -PI {
            self.theta += 2.0 * PI;
        }
        let mut adv = self.step;
        if self.k >= 2 {
            let m = if q { self.r1.im } else { self.r1.re };
            let pv = if q { self.r2.im } else { self.r2.re };
            let mut e = (m * (pv - v)) as f64 / (amp_f * amp_f);
            e = if e.is_finite() {
                e.clamp(-1.0, 1.0)
            } else {
                0.0
            };
            let g1 = if self.bits_since_acq < 400 {
                0.04
            } else {
                0.015
            };
            let g2 = g1 * g1 / 8.0;
            self.t_rate = (self.t_rate + g2 * e).clamp(-0.002, 0.002);
            adv = self.step * (1.0 + self.t_rate) + g1 * e * self.step / 4.0;
        }
        self.r2 = self.r1;
        self.r1 = r;
        let qa = (1.0 / (self.k + 1) as f64).max(0.002);
        self.mu += qa * (av as f64 - self.mu);
        self.m2 += qa * ((av as f64) * (av as f64) - self.m2);
        let soft = if self.msk {
            let s = if self.k == 0 {
                0.0
            } else {
                (if ((self.prev_v * v) < 0.0) == q {
                    1.0
                } else {
                    -1.0
                }) * av.min(self.prev_v.abs())
            };
            self.prev_v = v;
            s
        } else {
            v
        };
        self.k += 1;
        self.bits_since_acq += 1;
        if let Some(mut e) = self.framer.push(soft / amp_f as f32) {
            e.ebn0_db = self.ebn0_db();
            e.freq_hz = self.freq_hz();
            out.push(e);
        }
        if self.pend_bits > 0 {
            self.pend_bits -= 1;
            if self.pend_bits == 0 {
                self.omega -= self.pend_omega;
                self.pend_omega = 0.0;
            }
        } else if self.omega.abs() > 2.0 * PI * 0.004 {
            self.pend_omega = self.omega;
            self.pend_bits = self.pipe_bits.max(1);
            self.mix_hz += self.omega * self.rate as f64 / (2.0 * PI);
            self.mix_moved = true;
        }
        if !self.framer.synced() && self.bits_since_acq > 4 * self.total_bits {
            self.start_acq();
        }
        adv
    }
}
