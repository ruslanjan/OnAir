// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// VOR and ILS (port of `core/src/vor/vor_rx.cpp` and `vor_gen.cpp`, ICAO Annex 10 Volume I 3.1 and 3.3).
//
// The channel arrives at 50 kHz with the dial frequency at 0 Hz. The carrier is found (FFT, +-8 kHz) and moved to 0 Hz,
// filtered +-12.5 kHz and envelope detected. From the envelope:
//  - VOR: the 30 Hz AM and the 30 Hz FM of the 9960 Hz subcarrier are measured against the same 30 Hz phasor over 0.5 s
//    blocks (Hann) every 0.25 s; the radial is phase(FM 30 Hz) - phase(AM 30 Hz). A Doppler VOR gives the same answer.
//  - ILS: the depths of the 90 and 150 Hz AM; DDM = m90 - m150 (localizer, glide slope); marker beacons (400 / 1300 /
//    3000 Hz keyed AM) with their keying.
//  - The 1020 Hz identification read as Morse ([`IdentReader`]); the voice (ATIS) played 300 - 3000 Hz.

use super::*;

impl VorRx {
    pub(super) fn carrier_search(&mut self) {
        let n = self.fft_n;
        let mut a = std::mem::take(&mut self.fft_buf);
        let mut sw2 = 0.0;
        for (i, v) in a.iter_mut().enumerate() {
            let w = 0.5 - 0.5 * (TWO_PI * i as f64 / n as f64).cos();
            *v *= w;
            sw2 += w * w;
        }
        fft(&mut a);
        let p: Vec<f64> = a.iter().map(|v| v.norm_sqr()).collect();
        let bin = RATE / n as f64;
        let kmax = ((n as f64 / 2.0 - 3.0).min(8000.0 / bin)) as i64;
        let at = |k: i64| p[(k.rem_euclid(n as i64)) as usize];
        let (mut best, mut bp) = (0i64, -1.0);
        for k in -kmax..=kmax {
            if at(k) > bp {
                bp = at(k);
                best = k;
            }
        }
        let (y0, y1, y2) = (at(best - 1), at(best), at(best + 1));
        let den = y0 - 2.0 * y1 + y2;
        let frac = if den != 0.0 {
            0.5 * (y0 - y2) / den
        } else {
            0.0
        };
        let f = (best as f64 + frac.clamp(-0.5, 0.5)) * bin;
        let pc: f64 = (best - 2..=best + 2).map(at).sum();
        let a2 = pc / (n as f64 * sw2);
        let sigma2 = median(&p) / 2f64.ln() / sw2;
        let n25 = sigma2 * 25e3 / RATE;
        self.st.cnr_db = db(a2 / n25.max(1e-30)) as f32;
        a.clear();
        self.fft_buf = a;
        if self.st.cnr_db < 6.0 {
            if self.st.acquired && self.st.cnr_db < 0.0 {
                self.st.acquired = false;
            }
            return;
        }
        if !self.st.acquired {
            self.st.cfo_hz = f;
            self.st.acquired = true;
            self.far = 0;
            self.rot = C64::new(1.0, 0.0);
            return;
        }
        if (f - self.st.cfo_hz).abs() < 150.0 {
            self.st.cfo_hz += 0.3 * (f - self.st.cfo_hz);
            self.far = 0;
        } else {
            self.far += 1;
            if self.far >= 3 {
                self.st.cfo_hz = f;
                self.far = 0;
            }
        }
    }

    pub(super) fn at_fs1(&mut self, y: C64) {
        self.n1 += 1;
        self.fft_buf.push(y);
        if self.fft_buf.len() >= self.fft_n {
            self.carrier_search();
        }
        if !self.st.acquired {
            return;
        }
        let w = -TWO_PI * self.st.cfo_hz / RATE;
        let z = y * self.rot;
        self.rot *= C64::new(w.cos(), w.sin());
        if self.n1 & 1023 == 0 {
            self.rot /= self.rot.norm().max(1e-30);
        }
        let Some(acc) = self.h2.push(z) else { return };
        let e = acc.norm();
        self.carrier = if self.carrier <= 0.0 {
            e
        } else {
            self.carrier + (e - self.carrier) * (1.0 / (0.2 * RATE))
        };
        let tn = self.n1 as f64 / RATE;
        let ph = |f: f64| {
            let a = -TWO_PI * (f * tn).fract();
            C64::new(a.cos(), a.sin())
        };
        if let Some(o) = self.lp_id.push(ph(1020.0) * e) {
            self.at_fs3(o);
        }
        let oa = self.lp_a.push(C64::new(e, 0.0));
        let ob = self.lp_b.push(ph(9960.0) * e);
        if let (Some(oa), Some(ob)) = (oa, ob) {
            self.at_fs2(oa.re, ob);
        }
        if self.func() != NavFunction::Vor {
            for k in 0..3 {
                self.mk_acc[k] += ph(MARKER_HZ[k]) * (e - self.carrier);
            }
            self.mk_n += 1;
            if self.mk_n >= self.mk_len {
                for k in 0..3 {
                    self.mk_depth[k] = (2.0 * self.mk_acc[k].norm()
                        / self.mk_n as f64
                        / self.carrier.max(1e-9)) as f32;
                    self.mk_hold[k] = (self.mk_hold[k] * 0.97).max(self.mk_depth[k]);
                    self.mk_acc[k] = C64::new(0.0, 0.0);
                    let on = if self.mk_on[k] {
                        self.mk_depth[k] > 0.2
                    } else {
                        self.mk_depth[k] > 0.35
                    };
                    if on != self.mk_on[k] {
                        if self.mk_on[k] {
                            self.mk_on_len[k].push_back(self.mk_run[k]);
                            if self.mk_on_len[k].len() > 8 {
                                self.mk_on_len[k].pop_front();
                            }
                        }
                        self.mk_on[k] = on;
                        self.mk_run[k] = 0;
                    }
                    if self.mk_run[k] < 1000 {
                        self.mk_run[k] += 1;
                    }
                }
                self.mk_n = 0;
            }
        }
        let mut x = e / self.carrier.max(1e-9) - 1.0;
        x = self.hp2.run(self.hp1.run(x));
        x = self.lp3.run(self.lp2.run(self.lp1.run(x)));
        if self.ident_filter {
            x = self.notch.run(x);
        }
        self.aud.push((1.5 * x) as f32);
    }

    pub(super) fn at_fs3(&mut self, z: C64) {
        let m = (2.0 * z.norm() / self.carrier.max(1e-9)) as f32;
        if let IdentEvent::Confirmed(w) = self.idr.push(m) {
            self.st.ident = w.clone();
            let f = self.func();
            let mut d = Decode::new(self.id, format!("{} ident {}", f.name(), w))
                .field("ident", &w)
                .field("function", f.name())
                .field("wpm", format!("{:.1}", self.idr.wpm()));
            if self.dial > 0.0 {
                d = d.field("frequency_mhz", format!("{:.3}", self.dial / 1e6));
            }
            if self.st.vor_valid {
                d = d.field("radial_deg", format!("{:.1}", self.st.radial_deg));
                d.summary
                    .push_str(&format!(", radial {:.1}", self.st.radial_deg));
            }
            if self.st.ils_valid {
                d = d.field("ddm", format!("{:.4}", self.st.ddm));
                d.summary.push_str(&format!(", DDM {:+.3}", self.st.ddm));
            }
            self.pending.push(d);
        }
    }

    pub(super) fn at_fs2(&mut self, a: f64, b: C64) {
        self.n2 += 1;
        let fm = (b * self.prev_b.conj()).arg() * self.fs2 / TWO_PI;
        let a_avg = 0.5 * (a + self.prev_a);
        self.prev_b = b;
        self.prev_a = a;
        if self.n2 < 3 {
            return;
        }
        if self.buf_a.is_empty() {
            self.block_start = self.n2;
        }
        self.buf_a.push_back(a);
        self.buf_aavg.push_back(a_avg);
        self.buf_fm.push_back(fm);
        self.mag_b.push_back(b.norm());
        if self.buf_a.len() < self.block_len {
            return;
        }
        self.measure();
        for _ in 0..self.hop {
            self.buf_a.pop_front();
            self.buf_aavg.pop_front();
            self.buf_fm.pop_front();
            self.mag_b.pop_front();
        }
        self.block_start += self.hop as u64;
    }

    pub(super) fn tone(&self, v: &VecDeque<f64>, f: f64, mean: f64) -> (C64, f64) {
        let l = v.len();
        let mut q = C64::new(0.0, 0.0);
        let mut sw = 0.0;
        for (i, &x) in v.iter().enumerate() {
            let w = 0.5 - 0.5 * (TWO_PI * (i as f64 + 0.5) / l as f64).cos();
            let a = -TWO_PI * (f * (self.block_start + i as u64) as f64 / self.fs2).fract();
            q += C64::new(a.cos(), a.sin()) * (w * (x - mean));
            sw += w;
        }
        (q, sw)
    }

    pub(super) fn marker_keying(&mut self, k: Option<usize>) {
        self.st.marker_keying = 0;
        self.st.marker_keying_ok = false;
        let Some(k) = k else { return };
        if self.mk_on_len[k].len() < 4 {
            return;
        }
        let (mut dots, mut dashes) = (0, 0);
        for &b in &self.mk_on_len[k] {
            let sec = b as f64 * 0.025;
            if sec < 0.18 {
                dots += 1;
            } else if sec > 0.25 && sec < 0.6 {
                dashes += 1;
            }
        }
        if dots + dashes + 1 < self.mk_on_len[k].len() {
            return;
        }
        self.st.marker_keying = if dashes > 0 && dots > 0 {
            2
        } else if dashes > 0 {
            1
        } else {
            3
        };
        self.st.marker_keying_ok = self.st.marker_keying as usize == k + 1;
    }

    pub(super) fn markers(&mut self) -> bool {
        let mut best: Option<usize> = None;
        for k in 0..3 {
            if self.mk_hold[k] > 0.3 && best.is_none_or(|b| self.mk_hold[k] > self.mk_hold[b]) {
                best = Some(k);
            }
        }
        self.st.marker = best.map_or(0, |b| b + 1);
        self.st.marker_depth = best.map_or(0.0, |b| self.mk_hold[b]);
        self.marker_keying(best);
        let now = (self.st.marker, self.st.marker_keying_ok);
        if now.0 > 0 && now != self.last_marker && (now.1 || self.last_marker.0 != now.0) {
            let name = MARKER_NAMES[now.0 - 1];
            let mut d = Decode::new(
                self.id,
                format!(
                    "{} marker ({:.0} Hz){}",
                    name,
                    MARKER_HZ[now.0 - 1],
                    if now.1 { "" } else { ", keying not confirmed" }
                ),
            )
            .field("marker", name)
            .field("tone_hz", MARKER_HZ[now.0 - 1])
            .field("depth", format!("{:.2}", self.st.marker_depth))
            .field("keying_ok", now.1);
            if self.dial > 0.0 {
                d = d.field("frequency_mhz", format!("{:.3}", self.dial / 1e6));
            }
            self.pending.push(d);
        }
        if now.0 > 0 {
            self.last_marker = now;
        }
        best.is_some()
    }

    pub(super) fn measure(&mut self) {
        let f = self.func();
        self.st.function = Some(f);
        let l = self.buf_a.len() as f64;
        let m_a = self.buf_a.iter().sum::<f64>() / l;
        let m_avg = self.buf_aavg.iter().sum::<f64>() / l;
        let m_f = self.buf_fm.iter().sum::<f64>() / l;
        let m_b = self.mag_b.iter().sum::<f64>() / l;
        let c = m_a.max(1e-12);
        let valid;
        match f {
            NavFunction::Vor => {
                let (qa, sw) = self.tone(&self.buf_aavg, 30.0, m_avg);
                let (qb, _) = self.tone(&self.buf_fm, 30.0, m_f);
                let am = 2.0 * qa.norm() / sw / c;
                let dev = 2.0 * qb.norm() / sw;
                let sub = 2.0 * m_b / c;
                self.st.am30 = am;
                self.st.fm_dev_hz = dev;
                self.st.sub9960 = sub;
                valid = am > 0.05 && sub > 0.05 && dev > 150.0;
                if valid {
                    let r = wrap360((qb * qa.conj()).arg() * 180.0 / PI);
                    self.radials.push_back(r);
                    if self.radials.len() > HIST {
                        self.radials.pop_front();
                    }
                    let u = C64::from_polar(1.0, r * PI / 180.0);
                    self.rad_smooth = if self.rad_smooth.norm() < 1e-9 {
                        u
                    } else {
                        self.rad_smooth + (u - self.rad_smooth) * 0.12
                    };
                    self.st.radial_raw_deg = r;
                    self.st.radial_deg = wrap360(self.rad_smooth.arg() * 180.0 / PI);
                    self.st.radial_std_deg = circ_std_deg(&self.radials);
                }
                self.st.vor_valid = valid;
                self.st.ils_valid = false;
            }
            NavFunction::Marker => {
                valid = self.markers();
                self.st.vor_valid = false;
                self.st.ils_valid = false;
            }
            _ => {
                let (q90, sw) = self.tone(&self.buf_a, 90.0, m_a);
                let (q150, _) = self.tone(&self.buf_a, 150.0, m_a);
                let m90 = 2.0 * q90.norm() / sw / c;
                let m150 = 2.0 * q150.norm() / sw / c;
                self.st.m90 = m90;
                self.st.m150 = m150;
                valid = m90 + m150 > 0.1;
                if valid {
                    let d = m90 - m150;
                    self.ddms.push_back(d);
                    if self.ddms.len() > HIST {
                        self.ddms.pop_front();
                    }
                    self.st.ddm = if self.have_ddm {
                        self.st.ddm + 0.25 * (d - self.st.ddm)
                    } else {
                        d
                    };
                    self.have_ddm = true;
                    let n = self.ddms.len() as f64;
                    let s: f64 = self.ddms.iter().sum();
                    let s2: f64 = self.ddms.iter().map(|v| v * v).sum();
                    self.st.ddm_std = if n > 1.0 {
                        (s2 / n - (s / n) * (s / n)).max(0.0).sqrt()
                    } else {
                        0.0
                    };
                }
                self.st.ils_valid = valid;
                self.st.vor_valid = false;
                self.markers();
            }
        }
        if valid {
            self.st.blocks_ok += 1;
        } else {
            self.st.blocks_bad += 1;
        }
        if self.n_power > 0 {
            self.level_db = db(self.power / self.n_power as f64) as f32;
        }
        self.power = 0.0;
        self.n_power = 0;
        self.table_due = true;
    }
}
