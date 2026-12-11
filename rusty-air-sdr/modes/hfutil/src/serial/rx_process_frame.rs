// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl SerialRx {
    pub(super) fn process_frame(&mut self, y: &[C; 176]) {
        let (mut ll1, mut ll2, mut ll3) = (Vec::new(), Vec::new(), Vec::new());
        let s2 = self.eq_sigma2.max(0.01);
        for (k, &v) in y.iter().enumerate() {
            if !is_data4285(k) {
                continue;
            }
            Self::soft_for(1, v, s2, &K3BIT4285, &mut ll1);
            Self::soft_for(2, v, s2, &K3BIT4285, &mut ll2);
            Self::soft_for(3, v, s2, &K3BIT4285, &mut ll3);
        }
        for i in 0..self.hyps.len() {
            if self.locked >= 0 && i as i32 != self.locked {
                continue;
            }
            let ll = match self.hyps[i].p.phy_bits {
                1 => &ll1,
                2 => &ll2,
                _ => &ll3,
            };
            let ll = ll.clone();
            self.push_hyp(i, &ll);
        }
        self.lock_without_som();
    }

    pub(super) fn search4285(&mut self) -> bool {
        const SPAN: usize = 160;
        while self.cursor + 2 * 256 + SPAN + 200 < self.x.len() {
            let (m0, _) = self.corr4285(self.cursor);
            if m0 > 0.6 {
                if self.cursor + 140 + SPAN + 200 >= self.x.len() {
                    return false;
                }
                // the sync sequence has period 31 symbols: take the true peak
                let (mut best_p, mut best_m) = (self.cursor, m0);
                for i in 1..140 {
                    let (mi, _) = self.corr4285(self.cursor + i);
                    if mi > best_m {
                        best_m = mi;
                        best_p = self.cursor + i;
                    }
                }
                if best_p + 512 + SPAN + 200 >= self.x.len() {
                    return false;
                }
                let (c2, _) = self.corr4285(best_p + 512);
                if c2 > 0.5 {
                    let (_, cfo) = self.corr4285(best_p);
                    self.cfo_rad = -cfo;
                    self.cfo_phase = 0.0;
                    self.eq_reset();
                    if best_p < NF / 2 + 1 {
                        // the first frame starts too close to the buffer's start: take the next one
                        self.cursor = best_p + 1;
                        continue;
                    }
                    let known = self.known80.clone();
                    for _ in 0..6 {
                        self.hist = [C::default(); NB];
                        self.ph_eq = 0.0;
                        self.nu = 0.0;
                        if !self.train_known(best_p, &known) {
                            return false;
                        }
                    }
                    self.pos = best_p;
                    self.mode = 3;
                    self.frame_missed = 0;
                    self.som_ever = false;
                    self.locked = -1;
                    self.hyp_start();
                    if self.force < 0 {
                        self.st.state = 1;
                        self.st.mode = "searching for the rate".into();
                    }
                    self.event("4285 frame sync".into());
                    return true;
                }
            }
            self.cursor += 1;
        }
        false
    }

    pub(super) fn trim(&mut self) {
        let keep = self.cursor.min(self.pos).min(self.x.len());
        let keep = if self.mode == 0 {
            self.cursor.min(self.x.len())
        } else {
            keep
        };
        if keep > 96_000 {
            let drop = keep - 48_000;
            self.x.drain(..drop);
            self.cursor = self.cursor.saturating_sub(drop);
            self.pos = self.pos.saturating_sub(drop);
            // the frequency correction's phase goes on from where the samples are now
            self.cfo_phase = (self.cfo_phase + self.cfo_rad * drop as f64) % (2.0 * PI);
        }
        // a buffer that grows without a decoder using it (bounded memory)
        if self.x.len() > 400_000 {
            let drop = self.x.len() - 200_000;
            self.x.drain(..drop);
            self.cursor = self.cursor.saturating_sub(drop);
            self.pos = self.pos.saturating_sub(drop);
            self.cfo_phase = (self.cfo_phase + self.cfo_rad * drop as f64) % (2.0 * PI);
        }
    }

    pub(super) fn pump(&mut self) {
        loop {
            if self.mode == 0 {
                let found = if self.std == SerialStd::Mil110 {
                    self.search110()
                } else {
                    self.search4285()
                };
                if !found {
                    self.trim();
                    return;
                }
            }
            if self.mode == 2 {
                self.data110();
                if self.mode == 2 {
                    self.trim();
                    return;
                }
            }
            if self.mode == 3 {
                self.track4285();
                if self.mode == 3 {
                    self.trim();
                    return;
                }
            }
        }
    }

    pub fn push(&mut self, inp: &[C]) {
        let step = 2.0 * PI * CARRIER / BASE_RATE;
        let nt = self.h.len();
        for &v in inp {
            let mix = C::new(self.ph.cos() as f32, -self.ph.sin() as f32);
            self.ph = (self.ph + step) % (2.0 * PI);
            self.xfir[self.xpos] = clean(v) * mix;
            self.xpos = (self.xpos + 1) % nt;
            self.dcount += 1;
            if self.dcount == DECIM {
                self.dcount = 0;
                let mut acc = C::default();
                let mut p = self.xpos;
                for k in 0..nt {
                    acc += self.xfir[p] * self.h[k];
                    p += 1;
                    if p == nt {
                        p = 0;
                    }
                }
                self.x.push(acc);
                self.since_pump += 1;
                if self.since_pump >= HOP {
                    self.since_pump = 0;
                    self.pump();
                }
            }
        }
        self.total_in += inp.len() as u64;
        self.st.cfo_hz = -self.cfo_rad * 4800.0 / (2.0 * PI);
        self.st.snr_db = 10.0 * (1.0 / self.eq_sigma2.max(1e-6)).log10();
    }
}
