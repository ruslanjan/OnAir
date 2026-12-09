// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl DwRx {
    pub(super) fn analyse(&mut self, ev: &mut Events) {
        if self.nl == 2 {
            return; // 2FSK: the HXV decoder knows the format
        }
        let n = self.bits.len();
        if n < 1500 || !self.locked {
            return;
        }
        let w = n.min(WIN_BITS);
        let win: Vec<u8> = self.bits[n - w..].to_vec();
        let win_abs = self.abs_base + (n - w) as i64;
        let p = frames::find_period(&win, 32, 2048);
        if p.lag == 0 || p.z < 9.0 {
            return;
        }
        if p.lag != self.period {
            self.period = p.lag;
            self.sync = Sync::default();
            self.origin_mod = -1;
            self.next_frame = -1;
            self.hit = CrcHit::default();
        }
        self.period_z = p.z;
        let period = self.period as i64;
        let s = frames::find_sync(&win, self.period);
        if !s.found {
            return;
        }
        let org = (win_abs + s.start as i64).rem_euclid(period);
        let slen = s.len;
        self.sync = s;
        if org != self.origin_mod {
            self.origin_mod = org;
            self.next_frame = -1;
            self.hit = CrcHit::default();
        }
        let fr = Self::cut_frames(&win, win_abs, org, self.period, 14);
        let mut h = frames::best_crc(&fr, slen);
        if h.spec.is_none() && self.hit.spec.is_some() {
            let ok = fr
                .iter()
                .filter(|f| frames::frame_crc_ok(f, &self.hit))
                .count();
            if ok >= 3 && ok * 2 >= fr.len() {
                h = self.hit.clone();
                h.pass = ok;
                h.total = fr.len();
            }
        }
        self.hit = h;
        // the frames that completed
        let end_abs = self.abs_base + n as i64;
        if self.next_frame < 0 {
            let base = win_abs.max(end_abs - 6 * period);
            self.next_frame = base + (org - base).rem_euclid(period);
        }
        while self.next_frame < self.abs_base {
            self.next_frame += period;
        }
        while self.next_frame + period <= end_abs {
            let o = (self.next_frame - self.abs_base) as usize;
            let f = &self.bits[o..o + self.period];
            let have = self.hit.spec.is_some();
            let d = DwFrame {
                hex: frames::bits_to_hex(f, have && self.hit.lsb_first, have && self.hit.inverted),
                crc_ok: have && frames::frame_crc_ok(f, &self.hit),
            };
            if have {
                if d.crc_ok {
                    self.frames_ok += 1;
                } else {
                    self.frames_bad += 1;
                }
            }
            ev.frames.push(d.clone());
            self.frames.push_front(d);
            self.frames.truncate(FRAMES_MAX);
            self.next_frame += period;
        }
    }

    pub(super) fn report(&mut self, ev: &mut Events) {
        self.detect();
        if self.sig_sec() >= self.next_analysis {
            self.next_analysis = self.sig_sec() + 1.5;
            self.analyse(ev);
        }
        self.level_db = if self.n_power > 0 {
            (10.0 * (self.power / self.n_power as f64 + 1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
    }

    pub fn process(&mut self, x: &[Complex32], ev: &mut Events) {
        for &s in x {
            let s = clean(s);
            self.mix_ph *= self.mix_rot;
            self.mix_n = self.mix_n.wrapping_add(1);
            if self.mix_n & 4095 == 0 {
                let a = self.mix_ph.norm();
                self.mix_ph = if a > 0.0 && a.is_finite() {
                    self.mix_ph / a
                } else {
                    Cd::new(1.0, 0.0)
                };
            }
            let y = Cd::new(s.re as f64, s.im as f64) * self.mix_ph;
            self.power += (s.re as f64).powi(2) + (s.im as f64).powi(2);
            self.n_power += 1;
            self.acc1 += y;
            self.c1 += 1;
            if self.c1 >= self.d_a1 {
                self.c1 = 0;
                self.acc2 += self.acc1 / self.d_a1 as f64;
                self.acc1 = Cd::default();
                self.c2 += 1;
                if self.c2 >= self.d_a2 {
                    self.c2 = 0;
                    let o = self.acc2 / self.d_a2 as f64;
                    self.acc2 = Cd::default();
                    self.wide(Complex32::new(o.re as f32, o.im as f32));
                }
            }
            self.n_in += 1;
            if self.n_in >= self.next_report {
                self.next_report = self.n_in + (0.25 * self.rate) as u64;
                self.report(ev);
            }
        }
        ev.blocks.extend(self.hxv.take_done());
    }
}
