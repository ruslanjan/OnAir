// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decoder interface.

use super::*;

impl Decoder for DarcRx {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.r1 = self.dec.out_rate();
        self.d2 = ((self.r1 / 64000.0).floor() as usize).max(1);
        let rs = self.r1 / self.d2 as f64;
        self.spb = rs / BIT_RATE;
        // 127-tap Blackman low-pass at 15 kHz (MSK at 16 kbit/s fills +-12 kHz; RDS starts 21.6 kHz away)
        let fc = 15000.0 / self.r1;
        let mut s = 0.0;
        self.h = (0..TAPS)
            .map(|i| {
                let m = i as f64 - (TAPS - 1) as f64 / 2.0;
                let sinc = if m == 0.0 {
                    2.0 * fc
                } else {
                    (2.0 * PI * fc * m).sin() / (PI * m)
                };
                let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (TAPS - 1) as f64).cos()
                    + 0.08 * (4.0 * PI * i as f64 / (TAPS - 1) as f64).cos();
                s += sinc * w;
                (sinc * w) as f32
            })
            .collect();
        for v in self.h.iter_mut() {
            *v /= s as f32;
        }
        self.winc = 2.0 * PI * SUB / self.r1;
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.prev = C32::new(1.0, 0.0);
        self.ph = 0.0;
        self.buf = vec![C32::default(); 2 * TAPS];
        self.pos = 0;
        self.cnt_d = 0;
        self.zprev = C32::new(1.0, 0.0);
        self.mean = 0.0;
        self.cum = 0.0;
        self.n_samp = 0;
        for (i, p) in self.p.iter_mut().enumerate() {
            *p = Phase::default();
            p.next = (i + 1) as f64 / PHASES as f64 * self.spb + 4.0;
        }
        self.locked = false;
        self.lock_p = 0;
        self.lock_pol = 0;
        self.end = 0;
        self.miss = 0;
        self.n_bic = 0;
        self.n_good = 0;
        self.n_fix = 0;
        self.n_bad = 0;
        self.n_lost = 0;
        self.variant = 0;
        self.lvl = 0.0;
        self.have_prev = false;
        self.recent.clear();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            let dd = a * self.prev.conj();
            self.prev = a;
            let f = (dd.im.atan2(dd.re) as f64 * self.r1 / (2.0 * PI)) as f32;
            let m = C32::new(self.ph.cos() as f32, -self.ph.sin() as f32) * f;
            self.ph += self.winc;
            if self.ph > 2.0 * PI {
                self.ph -= 2.0 * PI;
            }
            self.buf[self.pos] = m;
            self.buf[self.pos + TAPS] = m;
            self.pos += 1;
            if self.pos == TAPS {
                self.pos = 0;
            }
            self.cnt_d += 1;
            if self.cnt_d < self.d2 {
                continue;
            }
            self.cnt_d = 0;
            let b = &self.buf[self.pos..self.pos + TAPS];
            let mut z = C32::default();
            for (i, v) in b.iter().enumerate() {
                z += v * self.h[TAPS - 1 - i];
            }
            self.sample(z, out);
        }
    }
    fn fill(&self, t: &mut Tel) {
        t.headline = if self.locked {
            format!(
                "locked, {} blocks good, {} corrected, {} bad",
                self.n_good, self.n_fix, self.n_bad
            )
        } else if self.n_bic > 0 {
            format!(
                "{} block markers seen, looking for the block timing",
                self.n_bic
            )
        } else {
            "no 76 kHz data subcarrier heard yet".into()
        };
        t.fact(
            "block timing",
            if self.locked {
                format!(
                    "locked, bit clock phase {} of 8, {}",
                    self.lock_p + 1,
                    if self.lock_pol != 0 {
                        "inverted"
                    } else {
                        "normal"
                    }
                )
            } else {
                "not locked".into()
            },
        );
        t.fact("block markers (BIC)", format!("{}", self.n_bic));
        t.fact("blocks good", format!("{}", self.n_good));
        t.fact(
            "blocks corrected",
            format!("{} (one or two bit errors repaired)", self.n_fix),
        );
        t.fact("timing losses", format!("{}", self.n_lost));
        t.fact(
            "blocks bad",
            format!("{} (CRC failed, not shown)", self.n_bad),
        );
        t.fact(
            "subcarrier level",
            format!(
                "{:.1} dB",
                if self.lvl > 0.0 {
                    20.0 * self.lvl.log10()
                } else {
                    -99.0
                }
            ),
        );
        for r in &self.recent {
            t.fact("frame", r.clone());
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Decoder, RATE, Box::new(DarcRx::new())))
}
