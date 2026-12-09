// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One wireless microphone candidate at 192 kHz.

use super::*;

pub const MIC_RATE: f64 = 192_000.0;

/// One wireless microphone candidate: wide FM at 192 kHz; measures the deviation and whether it is analog FM.
pub struct MicRx {
    pub(super) lp: Bq,
    pub(super) lp2: Bq,
    pub(super) narrow: Option<[Bq; 4]>,
    pub(super) prev: (f64, f64),
    pub(super) sum_m: f64,
    pub(super) sum_m2: f64,
    pub(super) dev_acc: f64,
    pub mean_hz: f64,
    pub(super) max_pw: f64,
    pub(super) win: u32,
    pub(super) cnt: u32,
    pub(super) dec: u32,
    pub dev_khz: f64,
    pub fm_like: bool,
    pub active: bool,
    pub snr_db: f64,
    /// 48 kHz audio of the last feed.
    pub audio: Vec<f32>,
}

impl MicRx {
    pub fn new(narrow: bool) -> MicRx {
        let n = Bq::new(false, 24000.0, MIC_RATE, std::f64::consts::FRAC_1_SQRT_2);
        MicRx {
            lp: Bq::new(false, 15000.0, MIC_RATE, std::f64::consts::FRAC_1_SQRT_2),
            lp2: Bq::new(false, 15000.0, MIC_RATE, std::f64::consts::FRAC_1_SQRT_2),
            narrow: narrow.then_some([n; 4]),
            prev: (1.0, 0.0),
            sum_m: 0.0,
            sum_m2: 0.0,
            dev_acc: 0.0,
            mean_hz: 0.0,
            max_pw: 0.0,
            win: 0,
            cnt: 0,
            dec: 0,
            dev_khz: 0.0,
            fm_like: false,
            active: false,
            snr_db: 0.0,
            audio: Vec::new(),
        }
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        self.audio.clear();
        for s in x {
            let (mut i, mut q) = (s.re as f64, s.im as f64);
            if let Some(n) = &mut self.narrow {
                let a = n[0].run(i);
                i = n[1].run(a);
                let b = n[2].run(q);
                q = n[3].run(b);
            }
            let mag = (i * i + q * q).sqrt();
            let (pi_, pq) = self.prev;
            let (dr, di) = (i * pi_ + q * pq, q * pi_ - i * pq);
            self.prev = (i, q);
            let f = di.atan2(dr) * (MIC_RATE / (2.0 * PI));
            self.sum_m += mag;
            self.sum_m2 += mag * mag;
            self.cnt += 1;
            self.mean_hz += (f - self.mean_hz) * 2e-5;
            let a = self.lp2.run(self.lp.run(f)) / 75000.0;
            self.dev_acc = self.dev_acc.max(a.abs() * 75000.0);
            self.dec += 1;
            if self.dec == 4 {
                self.dec = 0;
                self.audio.push((a * 3.0).clamp(-1.0, 1.0) as f32);
            }
            if self.cnt == 19200 {
                let m1 = self.sum_m / self.cnt as f64;
                let m2 = self.sum_m2 / self.cnt as f64;
                let cv = if m1 > 1e-9 {
                    (m2 - m1 * m1).max(0.0).sqrt() / m1
                } else {
                    1.0
                };
                self.max_pw = m2.max(self.max_pw * 0.97);
                self.win += 1;
                let sig =
                    self.active && self.snr_db > 6.0 && self.win > 2 && m2 > 0.7 * self.max_pw;
                if sig {
                    self.fm_like = cv < 0.35 && self.dev_acc > 3000.0;
                    let d = self.dev_acc / 1000.0;
                    self.dev_khz = if self.dev_khz == 0.0 {
                        d
                    } else {
                        0.7 * self.dev_khz + 0.3 * d
                    };
                }
                self.sum_m = 0.0;
                self.sum_m2 = 0.0;
                self.cnt = 0;
                self.dev_acc = 0.0;
            }
        }
    }
}
