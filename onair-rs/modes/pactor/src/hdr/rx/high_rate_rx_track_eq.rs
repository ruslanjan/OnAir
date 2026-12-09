// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl HighRateRx {
    /// One data frame through the equaliser (once the channel estimates of the next two probes are in).
    pub(super) fn track_eq(&mut self) -> bool {
        while self.probed_frames < self.frame_k {
            if !self.probes_after(self.probed_frames + 1) {
                return false;
            }
            self.probed_frames += 1;
        }
        let k = self.frame_k;
        let s_idx = ((k - 1) / FRAMES_PER_SUPER as i64) as usize;
        let f = (k - 1) % FRAMES_PER_SUPER as i64 + 1;
        let d0 = Self::data_start_of(k);
        if self.probed_frames < self.frame_k + 1 {
            // the channel after the next probe as well, unless the signal ends here
            let nx = Self::data_start_of(k + 1);
            if self.pos_of(nx + 48) + 4.0 >= self.ny as f64 {
                return false;
            }
            let e: f64 = (8..40)
                .map(|i| self.sample_at(nx + i).norm_sqr() as f64)
                .sum();
            let ef: f64 = (0..DATA as i64)
                .step_by(8)
                .map(|i| self.sample_at(d0 + i).norm_sqr() as f64)
                .sum();
            if e / 32.0 > 0.1 * ef / (DATA / 8) as f64 {
                if !self.probes_after(self.probed_frames + 1) {
                    return false;
                }
                self.probed_frames += 1;
            }
        }
        let si = self.supers[s_idx];
        if si.bps != self.bps || si.frames != self.frames {
            if valid(si.bps, si.frames) {
                self.event("the rate changed at a reinserted preamble".into());
                self.bps = si.bps;
                self.frames = si.frames;
                self.soft.clear();
                self.st.mode = mode_name(self.bps, self.frames);
                self.st.bps = self.bps;
                self.st.frames = self.frames;
            } else {
                self.supers[s_idx].bps = self.bps;
                self.supers[s_idx].frames = self.frames;
            }
        }
        let bps = self.bps;
        let bpsym = bits_per_symbol(bps);
        let it = scr_iters(bps);
        let mm = 1usize << bpsym;
        let mut pts = [Cf::default(); DATA];
        let (mut dd_sum, mut seg_dd) = (0.0f64, 0.0f64);
        let mut seg_soft = [0.0f32; EQ_SEG * 6];
        let mut flt = self.mmse(&self.interp_h((d0 + EQ_SEG as i64 / 2) as f64));
        let mut var = 1.0;
        for i in 0..DATA {
            if i % EQ_SEG == 0 {
                flt = self.mmse(&self.interp_h((d0 + (i + EQ_SEG / 2) as i64) as f64));
                let g = flt.g.min(0.9999);
                var = ((1.0 - g) / g).max(1e-4);
            }
            let z = self.eq_symbol(d0 + i as i64, &flt, |j| {
                if i >= j {
                    pts[i - j]
                } else {
                    psk8c(self.sym_known(d0 + i as i64 - j as i64))
                }
            });
            let s = scramble(i, it);
            let mut best0 = [1e30f32; 6];
            let mut best1 = [1e30f32; 6];
            let (mut best_l, mut best_d) = (0usize, 1e30f32);
            for l in 0..mm {
                let dd = (z - data_point(bps, l, s)).norm_sqr();
                if dd < best_d {
                    best_d = dd;
                    best_l = l;
                }
                for q in 0..bpsym {
                    if (l >> (bpsym - 1 - q)) & 1 == 1 {
                        best1[q] = best1[q].min(dd);
                    } else {
                        best0[q] = best0[q].min(dd);
                    }
                }
            }
            for q in 0..bpsym {
                seg_soft[(i % EQ_SEG) * bpsym + q] = best1[q] - best0[q];
            }
            pts[i] = data_point(bps, best_l, s);
            dd_sum += best_d as f64;
            seg_dd += best_d as f64;
            if i % EQ_SEG == EQ_SEG - 1 {
                // the noise the filters expect, or the error the decisions show if larger (a fade the channel missed)
                let v = var.max(1.5 * seg_dd / EQ_SEG as f64) as f32;
                for q in 0..EQ_SEG * bpsym {
                    let x = seg_soft[q] / v;
                    self.soft.push(if x.is_finite() {
                        x.clamp(-50.0, 50.0)
                    } else {
                        0.0
                    });
                }
                seg_dd = 0.0;
            }
        }
        // the probe after the frame: a good estimate, or noise (or the end of the signal)
        let good = self
            .prs
            .iter()
            .filter(|p| p.p0 == d0 + DATA as i64)
            .map(|p| p.ok)
            .next_back()
            .unwrap_or(false);
        self.bad_probes = if good { 0 } else { self.bad_probes + 1 };
        if good {
            self.good_probes += 1;
        } else {
            self.block_bad += 1;
        }
        // a fade of every path can last a second or more in ITU-R Poor conditions: a well established signal is held
        let hold = match self.good_probes {
            0 => 3,
            1..=3 => 6,
            _ => 24,
        };
        if self.bad_probes >= hold || self.supers.len() > SUPERS_MAX {
            if self.good_probes == 0 {
                self.st.messages = self.st.messages.saturating_sub(1);
                self.unlock(Some("false start dropped"), self.lock_scan as f64, false);
            } else {
                let p = self.pos_of(d0);
                self.unlock(Some("signal lost"), p, true);
            }
            return true;
        }
        let dd = dd_sum / DATA as f64;
        self.dd_noise = if self.dd_noise < 0.0 {
            dd
        } else {
            0.7 * self.dd_noise + 0.3 * dd
        };
        self.eq_noise = self.dd_noise.min(self.cv_noise).clamp(1e-5, 0.5);
        self.st.snr_db = 10.0 * (1.0 / self.eq_noise.max(1e-6)).log10();
        self.h_prev_pos = self.pos_of(d0 + DATA as i64 + 15);
        self.st.frames_rx += 1;
        let frames = self.frames as i64;
        if f % frames == 0 || (frames == 72 && f == FRAMES_PER_SUPER as i64) {
            let need = interleaver_bits(bps, self.frames);
            if self.soft.len() == need {
                let bits = decode_block(&self.soft, bps, self.frames);
                self.st.blocks += 1;
                self.soft.clear();
                let mostly_lost = 2 * self.block_bad as i64 > frames;
                self.block_bad = 0;
                if !mostly_lost && self.deliver(&bits) {
                    let p = self.pos_of(d0 + DATA as i64);
                    self.unlock(Some("end of message"), p, false);
                    return true;
                }
            } else if self.soft.len() > need {
                self.soft.clear();
                self.block_bad = 0;
            }
        }
        if f == FRAMES_PER_SUPER as i64 {
            self.st.superframes += 1;
        }
        self.frame_k += 1;
        self.st.cfo_hz = self.cfo;
        true
    }

    pub(super) fn unlock(&mut self, why: Option<&'static str>, resume_at: f64, lost: bool) {
        if let Some(w) = why {
            self.event(w.into());
        }
        self.state = 0;
        self.st.state = 0;
        self.scan = (self.y0 + SPS as i64).max(resume_at as i64);
        // whatever is held back (the last 32 bits) belongs to the message
        while let Some(b) = self.pending_bits.pop_front() {
            self.out_bit(b);
        }
        if lost {
            self.ended.push("signal lost");
        }
    }

    pub(super) fn out_bit(&mut self, b: u8) {
        self.parser.push_bit(b, &mut self.pdus);
        self.cur_byte |= b << self.cur_bits;
        self.cur_bits += 1;
        if self.cur_bits == 8 {
            self.bytes.push(self.cur_byte);
            self.st.bytes_out += 1;
            self.cur_byte = 0;
            self.cur_bits = 0;
        }
    }

    /// True when it stopped at an end-of-message.
    pub(super) fn deliver(&mut self, bits: &[u8]) -> bool {
        for &b in bits {
            self.eom_win = (self.eom_win << 1) | b as u32;
            self.pending_bits.push_back(b);
            if self.pending_bits.len() >= 32 && self.eom_win == EOM {
                let n = self.pending_bits.len() - 32;
                self.pending_bits.truncate(n);
                while let Some(q) = self.pending_bits.pop_front() {
                    self.out_bit(q);
                }
                self.st.eoms += 1;
                self.ended.push("end of message");
                return true;
            }
            if self.pending_bits.len() > 32
                && let Some(q) = self.pending_bits.pop_front()
            {
                self.out_bit(q);
            }
        }
        false
    }
}
