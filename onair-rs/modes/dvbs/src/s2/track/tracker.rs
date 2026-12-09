// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Tracker {
    /// Starts at the header `h` found at index `h.pos` of `win` (the hunt window; its symbols are kept).
    pub fn new(h: &HuntResult, win: &[Complex32], pl_code: u32) -> Self {
        let sg2 = if h.snr_db > -5.0 && h.snr_db < 40.0 {
            0.5 * 10f32.powf(-h.snr_db / 10.0)
        } else {
            0.1
        };
        Tracker {
            buf: win[h.pos.min(win.len())..]
                .iter()
                .map(|v| if h.inverted { v.conj() } else { *v })
                .collect(),
            pos: 0,
            inverted: h.inverted,
            ph: Complex32::from_polar(1.0, -(h.theta as f32)),
            omega: h.phi,
            gain: if h.amp > 0.2 && h.amp < 5.0 {
                h.amp
            } else {
                1.0
            },
            sg2: sg2.clamp(1e-3, 2.0),
            code: None,
            last_l: 0,
            hdr_fail: 0,
            rn: phy::scrambling_rn(pl_code),
            kd_ema: 1.0,
            kd_gain: 1.0,
            seq: 0,
            cells: vec![Complex32::new(0.0, 0.0); 1024],
            cell_pos: 0,
            mer_acc: 0.0,
            lost: false,
            stats: TrackStats::default(),
            vcm: false,
        }
    }

    pub fn inverted(&self) -> bool {
        self.inverted
    }

    /// Noise variance per real dimension of the known symbols.
    pub fn sigma2(&self) -> f32 {
        self.sg2
    }

    /// Recent data symbols after carrier recovery.
    pub fn cells(&self) -> &[Complex32] {
        &self.cells
    }

    /// Es/N0 from the known symbols, dB.
    pub fn snr_db(&self) -> f32 {
        10.0 * (1.0 / (2.0 * self.sg2.max(1e-6))).log10()
    }

    /// The MODCOD of the frame being followed.
    pub fn code(&self) -> Option<u8> {
        self.code
    }

    /// Takes symbols (conjugated when the spectrum is inverted) and makes the jobs of every complete frame.
    pub fn push(&mut self, z: &[Complex32], jobs: &mut Vec<Job>) {
        if self.lost {
            return;
        }
        if self.inverted {
            self.buf.extend(z.iter().map(|v| v.conj()));
        } else {
            self.buf.extend_from_slice(z);
        }
        while !self.lost && self.try_frame(jobs) {}
        if self.pos > 1 << 16 {
            let d = self.pos - TAIL;
            self.buf.drain(..d);
            self.pos -= d;
        }
        // bounded memory: a frame never needs more than this
        if self.buf.len() > 1 << 22 {
            self.lost = true;
        }
    }

    pub(super) fn rot(&self, k: f64) -> Complex32 {
        Complex32::from_polar(1.0, -((self.omega * k) as f32))
    }

    pub(super) fn find_header(&self) -> Option<Header> {
        let need = self.pos + TAIL + 90;
        if self.buf.len() < need {
            return None;
        }
        let ig = 1.0 / self.gain;
        let sof = phy::sof_symbols();
        let prev = self.code.map(|c| phy::headers()[c as usize]);
        let (cnt, rf): (usize, &[Complex32]) = match &prev {
            Some(h) => (90, &h[..]),
            None => (26, &sof[..]),
        };
        let mut best = (-1f32, 0i64);
        let mut m0 = 0f32;
        let st = self.rot(1.0);
        for d in -(TAIL as i64)..=TAIL as i64 {
            let q = self.pos as i64 + d;
            if q < 0 {
                continue;
            }
            let q = q as usize;
            let mut r = self.ph * self.rot(d as f64);
            let mut acc = Complex32::new(0.0, 0.0);
            for k in 0..cnt {
                acc += self.buf[q + k] * r * rf[k].conj();
                r *= st;
            }
            let m = acc.norm() * ig;
            if d == 0 {
                m0 = m;
            }
            if m > best.0 {
                best = (m, d);
            }
        }
        let mut d = best.1;
        if d != 0 && !(best.0 > 1.5 * m0 && best.0 > cnt as f32 * 0.25) {
            d = 0;
        }
        let q = (self.pos as i64 + d) as usize;
        let mut u = [Complex32::new(0.0, 0.0); 90];
        let mut r = self.ph * self.rot(d as f64);
        for k in 0..90 {
            u[k] = self.buf[q + k] * r * ig;
            r *= st;
        }
        let mut acc = Complex32::new(0.0, 0.0);
        for k in 0..26 {
            acc += u[k] * sof[k].conj();
        }
        let psi = if acc.norm() > 1e-3 { acc.arg() } else { 0.0 };
        let der = Complex32::from_polar(1.0, -psi);
        for v in u.iter_mut() {
            *v *= der;
        }
        let sof_score = acc.norm() / 26.0;
        let pr = phy::pls_decode(&u[26..]);
        let mut good = sof_score > 0.25
            && pr.score > 0.30
            && pr.score - pr.second > 0.12
            && phy::pls_kind(pr.code).is_some();
        let mut code = pr.code;
        let mut flywheel = false;
        if !good
            && sof_score > 0.25
            && let Some(c) = self.code
        {
            let sp = phy::pls_score(&u[26..], c);
            if sp > 0.30 && sp >= pr.score - 0.10 {
                code = c;
                good = true;
            }
        }
        if !good {
            let c = self.code?;
            code = c;
            flywheel = true;
        }
        let known = &phy::headers()[code as usize];
        let mut a2 = Complex32::new(0.0, 0.0);
        for k in 0..90 {
            a2 += u[k] * known[k].conj();
        }
        let g = a2.norm() / 90.0;
        let rot = if a2.norm() > 1e-6 {
            a2 / a2.norm()
        } else {
            Complex32::new(1.0, 0.0)
        };
        let mut e2 = 0f32;
        for k in 0..90 {
            e2 += (u[k] * rot.conj() / g.max(0.2) - known[k]).norm_sqr();
        }
        let mut psi_full = psi + if flywheel { 0.0 } else { a2.arg() };
        if psi_full > std::f32::consts::PI {
            psi_full -= 2.0 * std::f32::consts::PI;
        }
        if psi_full < -std::f32::consts::PI {
            psi_full += 2.0 * std::f32::consts::PI;
        }
        Some(Header {
            q,
            code,
            psi: psi_full,
            amp: g,
            err2: e2 / 90.0,
            flywheel,
        })
    }

    pub(super) fn data_bn(&self, m: usize, rate: usize, short: bool, dummy: bool) -> f64 {
        let esdb = 10.0 * (1.0 / (2.0 * self.sg2 as f64)).log10();
        let margin = if dummy {
            0.0
        } else {
            esdb - phy::qef_esn0(m, rate, short)
        };
        let (base, cap) = match m {
            0 => (0.0015, 0.008),
            1 => (0.001, 0.006),
            _ => (0.001, 0.005),
        };
        (base * (1.0 + 0.7 * (margin - 2.0).max(0.0))).min(cap)
    }

    /// One frame when it is all in the buffer. False: wait for more symbols (or lost).
    pub(super) fn try_frame(&mut self, jobs: &mut Vec<Job>) -> bool {
        let Some(h) = self.find_header() else {
            if self.buf.len() >= self.pos + TAIL + 90 {
                // no header and nothing to fall back on
                self.lost = true;
            }
            return false;
        };
        let l = phy::pls_frame_symbols(h.code);
        if l < 90 {
            self.lost = true;
            return false;
        }
        if self.buf.len() < h.q + l + TAIL {
            return false;
        }
        // commit the header
        if h.flywheel {
            self.hdr_fail += 1;
            self.stats.header_bad += 1;
            if self.hdr_fail > 3 {
                self.lost = true;
                return false;
            }
        } else {
            self.hdr_fail = 0;
        }
        let d = h.q as i64 - self.pos as i64;
        if d != 0 {
            self.stats.timing_slips += 1;
        }
        self.ph *= self.rot(d as f64);
        if !h.flywheel {
            if h.psi.abs() > 0.35 {
                self.stats.phase_jumps += 1;
            } else if self.last_l > 0 {
                self.omega += 0.6 * h.psi as f64 / self.last_l as f64;
            }
            self.ph *= Complex32::from_polar(1.0, -h.psi);
            if h.amp > 0.2 && h.amp < 5.0 {
                self.gain *= h.amp.powf(0.7);
            }
            let s = (h.err2 * 0.5).clamp(1e-4, 2.0);
            self.sg2 = if self.stats.frames == 0 {
                s
            } else {
                self.sg2 + 0.15 * (s - self.sg2)
            };
        }
        if let Some(c) = self.code
            && c != h.code
            && phy::pls_kind(h.code) == Some(true)
            && phy::pls_kind(c) == Some(true)
        {
            self.vcm = true;
        }
        if phy::pls_kind(h.code) == Some(true) {
            self.code = Some(h.code);
        } else if self.code.is_none() {
            // a dummy frame first: keep its code as the fallback until a data frame comes
            self.code = Some(h.code);
        }
        self.last_l = l;
        // the header symbols advance the phase
        self.ph *= self.rot(90.0);
        let (mc, short, pilots) = phy::pls_split(h.code);
        let dims = phy::modcod_split(mc).and_then(|(m, r)| Dims::new(m, r, short));
        let dummy = dims.is_none();
        let (m, rate) = dims.map_or((0, 0), |d| (d.modulation, d.rate));
        let bn = self.data_bn(m, rate, short, dummy);
        let zeta = 2.0;
        let th = bn / (zeta + 1.0 / (4.0 * zeta));
        let den = 1.0 + 2.0 * zeta * th + th * th;
        let kp = (4.0 * zeta * th / den) as f32;
        let ki = (4.0 * th * th / den) as f32;
        let kpi = kp + ki;
        let near = dims.map(|d| nearest_for(d.modulation, d.rate));
        let mut syms = Vec::with_capacity(dims.map_or(0, |d| d.xfec_symbols));
        let ig = 1.0 / self.gain;
        let inv_sg2 = 1.0 / self.sg2.max(1e-3);
        let tanh_s = FRAC_1_SQRT_2 * inv_sg2;
        let mut pilot_acc = Complex32::new(0.0, 0.0);
        let mut da_err = 0f64;
        let mut da_n = 0usize;
        let mut ph = self.ph;
        let mut omega = self.omega;
        let pil_ref = phy::PILOT;
        for i in 90..l {
            let k = i - 90;
            let z = phy::rotate(self.buf[h.q + i] * ig, (4 - self.rn[k]) & 3);
            let x = z * ph;
            let is_pilot = dummy || (pilots && k % 1476 >= 1440);
            let err: f32 = if is_pilot {
                da_err += (x - pil_ref).norm_sqr() as f64;
                da_n += 1;
                if !dummy {
                    pilot_acc += x * pil_ref.conj();
                }
                x.im * pil_ref.re - x.re * pil_ref.im
            } else {
                syms.push(x);
                if syms.len() & 7 == 0 {
                    self.cells[self.cell_pos] = x;
                    self.cell_pos = (self.cell_pos + 1) % self.cells.len();
                }
                let (er, ei) = if m == 0 {
                    let a = FRAC_1_SQRT_2;
                    (
                        (a * fast_tanh(x.re.abs() * tanh_s)).copysign(x.re),
                        (a * fast_tanh(x.im.abs() * tanh_s)).copysign(x.im),
                    )
                } else if let Some(nr) = &near {
                    let (c1, c2) = nr.two(x);
                    let d1 = (x - c1).norm_sqr();
                    let d2 = (x - c2).norm_sqr();
                    let e = (-(d2 - d1) * 0.5 * inv_sg2).max(-30.0).exp();
                    let iw = 1.0 / (1.0 + e);
                    ((c1.re + e * c2.re) * iw, (c1.im + e * c2.im) * iw)
                } else {
                    (0.0, 0.0)
                };
                self.kd_ema += (x.re * er + x.im * ei - self.kd_ema) * (1.0 / 512.0);
                if syms.len() & 15 == 0 {
                    self.kd_gain = 1.0 / self.kd_ema.clamp(0.3, 1.0);
                }
                (x.im * er - x.re * ei) * self.kd_gain
            };
            let de = if err.is_finite() {
                err.clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let kap = kpi * de;
            ph *= rot_small(-(omega as f32 + kap));
            omega += (ki * de) as f64;
            if pilots && !dummy && k % 1476 == 1475 {
                let a = pilot_acc.norm();
                if a > 36.0 * 0.3 {
                    let psi = pilot_acc.arg();
                    if psi.abs() > 0.6 {
                        ph *= Complex32::from_polar(1.0, -psi);
                        self.stats.phase_jumps += 1;
                    } else {
                        ph *= Complex32::from_polar(1.0, -0.5 * psi);
                    }
                }
                pilot_acc = Complex32::new(0.0, 0.0);
            }
            if k & 63 == 63 {
                ph /= ph.norm().max(1e-6);
            }
        }
        if !ph.re.is_finite() || !ph.im.is_finite() || !omega.is_finite() {
            self.lost = true;
            return false;
        }
        self.ph = ph / ph.norm().max(1e-6);
        self.omega = omega;
        self.stats.omega = omega;
        let known_err = (h.err2 as f64 * 90.0 + da_err) / (90 + da_n) as f64;
        self.mer_acc = if self.stats.frames == 0 {
            known_err
        } else {
            self.mer_acc + 0.1 * (known_err - self.mer_acc)
        };
        self.stats.mer_db = (-10.0 * self.mer_acc.max(1e-6).log10()) as f32;
        self.pos = h.q + l;
        self.stats.frames += 1;
        match dims {
            Some(d) if syms.len() == d.xfec_symbols => {
                jobs.push(Job {
                    seq: self.seq,
                    code: h.code,
                    dims: d,
                    pilots,
                    syms,
                    sigma2: self.sg2,
                    frame_symbols: l,
                });
                self.seq += 1;
            }
            _ => self.stats.dummy += 1,
        }
        true
    }
}
