// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl MskRefTimer {
    pub fn new(rate: f64, offset_hz: f64, baud: f64, ref_id: i32, block_s: f64) -> MskRefTimer {
        let baud = if baud > 0.0 && baud.is_finite() {
            baud
        } else {
            200.0
        };
        let d = ((rate / (8.0 * baud)).floor().max(1.0)) as usize;
        let fs2 = rate / d as f64;
        let block_s = block_s.max(0.2);
        let sub_n = ((0.05 * fs2).round() as usize).max(8);
        let mut t = MskRefTimer {
            rate,
            off: offset_hz,
            baud,
            block_s,
            id: ref_id,
            d,
            sub_n,
            subs_per_block: ((block_s * fs2 / sub_n as f64).round() as usize).max(2),
            fs2,
            ..Default::default()
        };
        t.reset();
        t
    }
    pub fn reset(&mut self) {
        self.ph = 0.0;
        self.f_err = 0.0;
        self.dph = if self.rate > 0.0 {
            -2.0 * PI * self.off / self.rate
        } else {
            0.0
        };
        self.acc = Cd::default();
        self.acc_n = 0;
        self.n_dec = 0;
        self.ap = Cd::default();
        self.am = Cd::default();
        self.pz = 0.0;
        self.sub_fill = 0;
        self.sub_d.clear();
        self.sub_p.clear();
        self.sub_t.clear();
        self.yb.clear();
        self.tb.clear();
        self.hist.clear();
        self.eps = 0.0;
        self.n_obs = 0;
        self.n_blocks = 0;
        self.locked = false;
        self.last_sigma = 0.0;
        self.last_snr = 0.0;
    }
    pub fn locked(&self) -> bool {
        self.locked
    }
    pub fn last_sigma_s(&self) -> f64 {
        self.last_sigma
    }
    pub fn last_snr_db(&self) -> f32 {
        self.last_snr
    }
    pub fn freq_err_hz(&self) -> f64 {
        self.f_err
    }
    pub fn block_s(&self) -> f64 {
        self.block_s
    }

    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<RefObs>) {
        if self.rate <= 0.0 {
            return;
        }
        for &v in x {
            let v = crate::util::clean(v);
            self.acc += Cd::new(v.re as f64, v.im as f64) * Cd::new(self.ph.cos(), self.ph.sin());
            self.ph += self.dph;
            if self.ph > PI {
                self.ph -= 2.0 * PI;
            } else if self.ph < -PI {
                self.ph += 2.0 * PI;
            }
            self.acc_n += 1;
            if self.acc_n < self.d {
                continue;
            }
            let y = self.acc / self.d as f64;
            self.acc = Cd::default();
            self.acc_n = 0;
            let tk = (self.n_dec as f64 * self.d as f64 + 0.5 * (self.d - 1) as f64) / self.rate;
            self.n_dec += 1;
            self.yb.push(y);
            self.tb.push(tk);
            let z = y * y;
            let mut fr = 0.5 * self.baud * tk;
            fr -= fr.floor();
            let e = Cd::new((2.0 * PI * fr).cos(), (2.0 * PI * fr).sin());
            self.ap += z * e.conj();
            self.am += z * e;
            self.pz += z.norm_sqr();
            if self.sub_t.len() == self.sub_d.len() {
                self.sub_t.push(tk);
            }
            self.sub_fill += 1;
            if self.sub_fill >= self.sub_n {
                self.sub_block();
                if self.sub_d.len() >= self.subs_per_block {
                    self.block(out);
                }
            }
        }
    }

    pub(super) fn sub_block(&mut self) {
        self.sub_d.push(self.am * self.ap.conj());
        self.sub_p.push(self.ap * self.am);
        self.ap = Cd::default();
        self.am = Cd::default();
        self.pz = 0.0;
        self.sub_fill = 0;
    }

    pub(super) fn block(&mut self, out: &mut Vec<RefObs>) {
        let m_sub = self.sub_d.len();
        let mut sd = Cd::default();
        let mut sa = 0.0;
        for d in &self.sub_d {
            sd += d;
            sa += d.norm();
        }
        let t = 1.0 / self.baud;
        let mut tau = sd.arg() / (2.0 * PI) * t;
        if tau < 0.0 {
            tau += t;
        }
        let r = if sa > 0.0 { sd.norm() / sa } else { 0.0 };
        let mut pp = Cd::default();
        for j in 1..m_sub {
            pp += self.sub_p[j] * self.sub_p[j - 1].conj();
        }
        let dt = self.sub_n as f64 / self.fs2;
        if pp.norm() > 0.0 {
            let df = pp.arg() / (2.0 * PI * 4.0 * dt);
            self.f_err += if self.n_blocks < 2 { 1.0 } else { 0.5 } * df;
            self.n_blocks += 1;
            self.dph = -2.0 * PI * (self.off + self.f_err) / self.rate;
        }
        let tc = 0.5
            * (self.sub_t.first().copied().unwrap_or(0.0)
                + self.sub_t.last().copied().unwrap_or(0.0)
                + dt);
        let tau_c = tau + t * ((tc - tau) / t).round();
        let n = self.yb.len();
        let ts = t * (1.0 + self.eps);
        let t0 = self.tb.first().copied().unwrap_or(0.0);
        let dts = self.d as f64 / self.rate;
        let k_lo = ((t0 - tau_c) / ts).floor() as i64 - 1;
        let k_hi = ((self.tb.last().copied().unwrap_or(0.0) - tau_c) / ts).ceil() as i64 + 1;
        let mut bits: Vec<i32> = Vec::new();
        if n > 16 && k_hi > k_lo && k_hi - k_lo < 1_000_000 {
            bits = vec![0; (k_hi - k_lo + 1) as usize];
            for k in k_lo..=k_hi {
                let b0 = tau_c + k as f64 * ts;
                let i1 = ((b0 + 0.15 * ts - t0) / dts).round() as i64;
                let i2 = ((b0 + 0.85 * ts - t0) / dts).round() as i64;
                if i1 < 0 || i2 >= n as i64 || i2 <= i1 {
                    continue;
                }
                bits[(k - k_lo) as usize] =
                    if (self.yb[i2 as usize] * self.yb[i1 as usize].conj()).arg() >= 0.0 {
                        1
                    } else {
                        -1
                    };
            }
        }
        let mut theta = vec![0.0; bits.len() + 1];
        for k in 0..bits.len() {
            theta[k + 1] = theta[k] + bits[k] as f64 * PI / 2.0;
        }
        let w_box = self.d as f64 / self.rate;
        // the boxcar average of the MSK phasor over one decimated sample; (value, sign of its first bit)
        let model = |tt: f64, tc0: f64| -> (Cd, i32) {
            let mut acc = Cd::default();
            let mut a = tt - 0.5 * w_box;
            let end = tt + 0.5 * w_box;
            let mut sign = 0;
            let mut guard = 0;
            while a < end - 1e-15 {
                guard += 1;
                if guard > 64 {
                    return (Cd::default(), 0);
                }
                let mut k = ((a - tc0) / ts).floor() as i64;
                if tc0 + (k + 1) as f64 * ts <= a + 1e-15 {
                    k += 1;
                }
                let kk = k - k_lo;
                let bnd = tc0 + k as f64 * ts;
                let b_end = end.min(bnd + ts).max(a + 1e-12);
                if kk < 0 || kk >= bits.len() as i64 {
                    return (Cd::default(), 0);
                }
                let bt = bits[kk as usize];
                if bt == 0 {
                    return (Cd::default(), 0);
                }
                if sign == 0 {
                    sign = bt;
                }
                let w = bt as f64 * PI / (2.0 * ts);
                let pa = theta[kk as usize] + w * (a - bnd);
                let l = b_end - a;
                acc += Cd::from_polar(1.0, pa) * Cd::new((w * l).sin(), 1.0 - (w * l).cos()) / w;
                a = b_end;
            }
            (acc / w_box, sign)
        };
        let mut used = vec![false; n];
        if !bits.is_empty() {
            for i in 0..n {
                let (_, s1) = model(self.tb[i], tau_c - t / 4.0);
                let (_, s2) = model(self.tb[i], tau_c + t / 4.0);
                used[i] = s1 != 0 && s2 != 0;
            }
        }
        let sub_n = self.sub_n;
        // (fitted energy, summed amplitude, residual, count of + bits)
        let jfun = |yb: &[Cd], tb: &[f64], tc0: f64| -> (f64, f64, f64, f64) {
            let (mut sum, mut p, mut np, mut fitted, mut mm) = (0.0, 0.0, 0.0, 0.0, 0.0);
            let mut c = Cd::default();
            let mut in_sub = 0;
            for i in 0..yb.len() {
                if !used[i] {
                    continue;
                }
                let (m, sign) = model(tb[i], tc0);
                if sign == 0 {
                    continue;
                }
                c += yb[i] * m.conj();
                mm += m.norm_sqr();
                p += yb[i].norm_sqr();
                if sign > 0 {
                    np += 1.0;
                }
                in_sub += 1;
                if in_sub >= sub_n {
                    sum += c.norm();
                    if mm > 0.0 {
                        fitted += c.norm_sqr() / mm;
                    }
                    c = Cd::default();
                    mm = 0.0;
                    in_sub = 0;
                }
            }
            sum += c.norm();
            if mm > 0.0 {
                fitted += c.norm_sqr() / mm;
            }
            (fitted, sum, (p - fitted).max(0.0), np)
        };
        let mut refined = tau_c;
        let mut sigma = 0.0;
        let mut fine_hz = 0.0;
        let mut good = false;
        if !bits.is_empty() {
            let search = |yb: &[Cd], tb: &[f64], refined: &mut f64, mut h: f64| {
                let mut it = 0;
                while it < 40 && h > t / 20000.0 {
                    let jm = jfun(yb, tb, *refined - h).0;
                    let j0 = jfun(yb, tb, *refined).0;
                    let jp = jfun(yb, tb, *refined + h).0;
                    let den = jm - 2.0 * j0 + jp;
                    let x = if den < 0.0 {
                        (0.5 * h * (jm - jp) / den).clamp(-h, h)
                    } else if jp > jm {
                        h
                    } else if jm > jp {
                        -h
                    } else {
                        0.0
                    };
                    *refined += x;
                    if x.abs() < 0.75 * h {
                        h /= 4.0;
                    }
                    it += 1;
                }
            };
            search(&self.yb, &self.tb, &mut refined, t / 16.0);
            for _pass in 0..2 {
                let (mut tj, mut pj) = (Vec::new(), Vec::new());
                let mut c = Cd::default();
                let mut tsum = 0.0;
                let mut in_sub = 0usize;
                let mut prev = 0.0;
                for i in 0..n {
                    if !used[i] {
                        continue;
                    }
                    let (m, sign) = model(self.tb[i], refined);
                    if sign == 0 {
                        continue;
                    }
                    c += self.yb[i] * m.conj();
                    tsum += self.tb[i];
                    in_sub += 1;
                    if in_sub >= sub_n {
                        let mut a = c.arg();
                        if !pj.is_empty() {
                            while a - prev > PI {
                                a -= 2.0 * PI;
                            }
                            while a - prev < -PI {
                                a += 2.0 * PI;
                            }
                        }
                        prev = a;
                        tj.push(tsum / in_sub as f64);
                        pj.push(a);
                        c = Cd::default();
                        tsum = 0.0;
                        in_sub = 0;
                    }
                }
                if pj.len() < 3 {
                    break;
                }
                let k = pj.len() as f64;
                let mt = tj.iter().sum::<f64>() / k;
                let mp = pj.iter().sum::<f64>() / k;
                let (mut sxx, mut sxy) = (0.0, 0.0);
                for j in 0..pj.len() {
                    sxx += (tj[j] - mt) * (tj[j] - mt);
                    sxy += (tj[j] - mt) * (pj[j] - mp);
                }
                let w = if sxx > 0.0 { sxy / sxx } else { 0.0 };
                for i in 0..n {
                    self.yb[i] *= Cd::from_polar(1.0, -w * (self.tb[i] - mt));
                }
                fine_hz += w / (2.0 * PI);
                search(&self.yb, &self.tb, &mut refined, t / 64.0);
            }
            let (_, amp, res, np) = jfun(&self.yb, &self.tb, refined);
            let nu = used.iter().filter(|&&u| u).count().max(1) as f64;
            let a = amp / nu;
            let nv = (res / nu).max(1e-30);
            let snr = a * a / nv;
            let nm = nu - np;
            let balance = 4.0 * np * nm / (nu * nu);
            let wq = PI / (2.0 * ts);
            let info = 2.0 * snr * nu * wq * wq * balance.max(1e-3);
            sigma = 1.0 / info.sqrt();
            good = (refined - tau_c).abs() < t / 8.0 && snr > 1.0;
            self.last_snr = (10.0 * (snr * self.fs2 / self.baud).max(1e-30).log10()) as f32;
        }
        if good && fine_hz.abs() < 2.0 {
            self.f_err += fine_hz;
            self.dph = -2.0 * PI * (self.off + self.f_err) / self.rate;
        }
        if !good {
            refined = tau_c;
            sigma = t / 50.0;
            self.last_snr = (10.0 * ((r * r).max(1e-9) / (1.0 - r * r).max(1e-9)).log10()) as f32;
        }
        let o = RefObs {
            ref_id: self.id,
            sample_s: refined,
            sigma_s: if sigma.is_finite() {
                sigma.max(1e-9)
            } else {
                t
            },
            snr_db: self.last_snr,
            freq_err_hz: self.f_err,
        };
        self.last_sigma = o.sigma_s;
        self.locked = good && r > 0.3 && o.sigma_s < t / 200.0;
        if self.locked {
            self.hist.push_back(o.sample_s);
            if self.hist.len() > 30 {
                self.hist.pop_front();
            }
            if self.hist.len() >= 2 {
                let dlt = self.hist.back().unwrap_or(&0.0) - self.hist.front().unwrap_or(&0.0);
                let m = (dlt / t).round();
                if m > 0.0 {
                    self.eps = (dlt / (m * t) - 1.0).clamp(-200e-6, 200e-6);
                }
            }
            self.n_obs += 1;
            if self.n_obs > WARM_BLOCKS {
                out.push(o);
            }
        } else {
            self.hist.clear();
            self.n_obs = 0;
        }
        self.sub_d.clear();
        self.sub_p.clear();
        self.sub_t.clear();
        self.yb.clear();
        self.tb.clear();
    }
}

/// Into (-T/2, T/2].
pub fn wrap_period(x: f64, t: f64) -> f64 {
    if !(t > 0.0) {
        return x;
    }
    let mut r = x % t;
    if r > t / 2.0 {
        r -= t;
    } else if r <= -t / 2.0 {
        r += t;
    }
    r
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct CvSt {
    pub(super) anchor_ns: i64,
    pub(super) sigma_ns: f64,
    pub(super) delay_ns: f64,
    pub(super) absolute: bool,
}

/// The server's view of one reference: each station's symbol-boundary reading turned into a clock correction.
#[derive(Clone, Debug, Default)]
pub struct CommonViewAligner {
    pub(super) reference: RefTx,
    pub(super) st: BTreeMap<u32, CvSt>,
}
