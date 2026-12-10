// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Samples to dibits: symbol timing, frequency hypotheses and burst sync.

use super::*;

impl P25p2Rx {
    pub(super) fn sample(&mut self, z: Complex32) {
        let n = self.n;
        let idx = |k: i64| (k.rem_euclid(RING as i64)) as usize;
        self.zr[idx(n)] = z;
        let mut y = Complex32::new(0.0, 0.0);
        for k in 0..TAPS {
            y += self.zr[idx(n - k as i64)] * self.h[k];
        }
        self.yr[idx(n)] = y;
        if n >= SPS as i64 {
            let d = y * self.yr[idx(n - SPS as i64)].conj();
            let ang = if d.re.is_finite() && d.im.is_finite() {
                d.im.atan2(d.re)
            } else {
                0.0
            };
            self.angr[idx(n)] = ang;
            let dib = decide(wrap(ang - self.cfo_step as f32));
            let ph = (n as usize) & 7;
            self.reg[ph] = ((self.reg[ph] << 2) | u64::from(dib)) & MASK40;
            let dist = (self.reg[ph] ^ SYNC_WORD).count_ones();
            if self.win {
                if self.win_hyp == 0 {
                    self.win_dist[(n - self.win_start) as usize] = dist;
                }
            } else if dist <= SYNC_MAX {
                self.open_win(0, n, dist);
            }
            if !self.locked {
                for hh in -HYP..=HYP {
                    if hh == 0 {
                        continue;
                    }
                    let off = self.cfo_step
                        + f64::from(hh) * 2.0 * std::f64::consts::PI * HYP_HZ / SYMBOL_RATE;
                    let dh_dib = decide(wrap(ang - off as f32));
                    let rg = &mut self.reg_h[(hh + HYP) as usize][ph];
                    *rg = ((*rg << 2) | u64::from(dh_dib)) & MASK40;
                    let dh = (*rg ^ SYNC_WORD).count_ones();
                    if self.win {
                        if self.win_hyp == hh {
                            self.win_dist[(n - self.win_start) as usize] = dh;
                        }
                    } else if dh <= SYNC_MAX_HYP {
                        self.open_win(hh, n, dh);
                    }
                }
            }
            if self.win && n >= self.win_start + SPS as i64 - 1 {
                self.commit_sync();
                self.win = false;
            }
            if self.locked && n == self.next_dibit_n {
                self.next_dibit_n += SPS as i64;
                self.take_dibit(dib);
            }
        }
        self.n += 1;
    }

    pub(super) fn open_win(&mut self, hyp: i32, n: i64, dist: u32) {
        self.win = true;
        self.win_hyp = hyp;
        self.win_start = n;
        self.win_dist = [99; SPS];
        self.win_dist[0] = dist;
    }

    pub(super) fn commit_sync(&mut self) {
        let mut best_n = -1i64;
        let (mut best_var, mut best_mean) = (1e9f64, 0f64);
        for j in 0..SPS {
            if self.win_dist[j] > SYNC_MAX {
                continue;
            }
            let m = self.win_start + j as i64;
            let (mut sx, mut sy) = (0f64, 0f64);
            let mut res = [0f32; ISCH];
            for (k, r) in res.iter_mut().enumerate() {
                let at = m - (SPS * (ISCH - 1 - k)) as i64;
                let d = ((SYNC_WORD >> (38 - 2 * k)) & 3) as u8;
                *r = wrap(
                    self.angr[at.rem_euclid(RING as i64) as usize]
                        - dibit_step(d) as f32 * PI / 4.0,
                );
                sx += f64::from(r.cos());
                sy += f64::from(r.sin());
            }
            let mean = sy.atan2(sx);
            let var = res
                .iter()
                .map(|&r| f64::from(wrap(r - mean as f32)).powi(2))
                .sum::<f64>()
                / ISCH as f64;
            if var < best_var {
                best_var = var;
                best_n = m;
                best_mean = mean;
            }
        }
        if best_n < 0 {
            return;
        }
        if !self.locked && self.win_hyp != 0 {
            let r = self.cfo_step
                + f64::from(self.win_hyp) * 2.0 * std::f64::consts::PI * HYP_HZ / SYMBOL_RATE;
            best_mean = r + f64::from(wrap((best_mean - r) as f32));
        }
        let snr = 10.0 * (1.0 / best_var.max(1e-4)).log10();
        self.snr_avg = if self.snr_avg == 0.0 {
            snr
        } else {
            self.snr_avg + 0.3 * (snr - self.snr_avg)
        };
        let kb = (BURST * SPS) as i64;
        if self.locked {
            let mut shift = (best_n - self.sync_end_pred).rem_euclid(kb);
            if shift > kb / 2 {
                shift -= kb;
            }
            if shift.abs() <= 3 {
                self.pending_shift += shift;
                self.sync_end_pred += shift;
                self.cfo_step += 0.5 * f64::from(wrap((best_mean - self.cfo_step) as f32));
                if self.cfo_step.abs() > 0.2 * std::f64::consts::PI {
                    self.recentre();
                }
                self.dib_since_sync = 0;
                return;
            }
            if self.win_dist[(best_n - self.win_start) as usize] != 0 {
                return;
            }
            self.slot_known = false;
        } else {
            self.cfo_step = best_mean;
            self.recentre();
        }
        self.locked = true;
        self.dib_since_sync = 0;
        self.slot_pos = ISCH;
        isch_sync(&mut self.buf);
        self.sync_end_pred = best_n;
        self.pending_shift = 0;
        self.next_dibit_n = best_n + SPS as i64;
    }

    pub(super) fn take_dibit(&mut self, d: u8) {
        if self.slot_pos >= BURST {
            self.slot_pos = 0;
        }
        self.buf[self.slot_pos] = d;
        self.slot_pos += 1;
        self.dib_since_sync += 1;
        if self.slot_pos < BURST {
            return;
        }
        self.process_burst();
        self.slot_idx = (self.slot_idx + 1) % SLOTS;
        self.slot_pos = 0;
        self.next_dibit_n += self.pending_shift;
        self.pending_shift = 0;
        if self.dib_since_sync > LOST_DIBITS {
            self.locked = false;
            self.slot_pos = 0;
            self.slot_known = false;
        }
    }
}
