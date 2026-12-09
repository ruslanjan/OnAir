// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl TdmReceiver {
    pub(super) fn slot_done(&mut self, d: &[Complex32], erased: bool, out: &mut Vec<TsEvent>) {
        self.st.slots += 1;
        self.st.snr_db = 10.0 * (1.0 / (2.0 * self.sigma2).max(1e-9)).log10();
        let rate = self.front.symbol_rate_now();
        self.st.cfo_hz = self.w / (2.0 * PI) * rate;
        self.st.symbol_rate = rate;
        let mut nominal = if self.fixed_rate > 0.0 {
            self.fixed_rate
        } else {
            self.cands.get(self.cand).map_or(0.0, |c| c.0)
        };
        if self.fixed_rate <= 0.0 {
            for c in &self.cands {
                if (c.0 / rate - 1.0).abs() < (nominal / rate - 1.0).abs() {
                    nominal = c.0;
                }
            }
        }
        self.st.nominal_rate = nominal;
        let secs = (self.samples_in - self.lock_samples) as f64 / self.fs;
        if nominal > 0.0 && secs > 0.05 {
            self.st.clock_ppm =
                ((self.symbols_in - self.lock_symbols) as f64 / secs / nominal - 1.0) * 1e6;
        }
        let at_frame_start = self.frame_lock
            && self.slots_per_frame > 0
            && (self.slot_idx - self.frame_slot) % self.slots_per_frame as i64 == 0;
        if erased && (!self.frame_lock || at_frame_start) {
            if !self.frame_lock {
                return;
            }
            self.frame_slot = self.slot_idx;
            self.frame_bit_pos = 0;
            self.sf_llr.clear();
        } else if !self.frame_lock || at_frame_start {
            let (mut best_m, mut best_s) = (None, 0.0f32);
            for m in 0..3u8 {
                if self.frame_lock && Some(m) != self.modulation {
                    continue;
                }
                let sc = self.sof_score(d, m as usize);
                if sc > best_s {
                    best_s = sc;
                    best_m = Some(m);
                }
            }
            if best_s > 0.6 {
                if !self.frame_lock || best_m != self.modulation {
                    self.modulation = best_m;
                    self.frame_lock = true;
                    self.sf_ok = false;
                    self.slots_per_frame = 0;
                    self.data_on = false;
                }
                self.frame_slot = self.slot_idx;
                self.frame_bit_pos = 0;
                self.missed_sof = 0;
                self.sf_llr.clear();
                self.st.frames += 1;
                self.st.modulation = self.modulation;
                self.st.level = self.st.level.max(2);
            } else if self.frame_lock {
                self.missed_sof += 1;
                if self.missed_sof >= 3 {
                    self.frame_lock = false;
                    self.sf_ok = false;
                    self.data_on = false;
                    return;
                }
                self.frame_slot = self.slot_idx;
                self.frame_bit_pos = 0;
                self.sf_llr.clear();
            } else {
                return;
            }
        }
        let Some(m) = self.modulation.filter(|_| self.frame_lock) else {
            return;
        };
        let mut llr = std::mem::take(&mut self.llr_buf);
        tdm_demap(d, m, self.sigma2 as f32, &mut llr);
        // a slot without its pilots (a blockage) carries no information: erasures
        if erased {
            llr.iter_mut().for_each(|v| *v = 0.0);
        }
        for &l in &llr {
            self.bit_in(l, out);
        }
        self.llr_buf = llr;
    }

    pub(super) fn bit_in(&mut self, l: f32, out: &mut Vec<TsEvent>) {
        let b = self.frame_bit_pos;
        self.frame_bit_pos += 1;
        if b < SOF_BITS as i64 {
            return;
        }
        if b < (HEADER_CU * CU_BITS) as i64 {
            self.sf_llr.push(l);
            if self.sf_llr.len() == SF_BITS {
                self.signalling();
            }
            return;
        }
        if !self.sf_ok || !self.data_on {
            return;
        }
        let db = b - (HEADER_CU * CU_BITS) as i64;
        if db >= (self.ncw * nbil(self.pat)) as i64 {
            return; // padding
        }
        let t = (l * LLR_SCALE).round().clamp(-127.0, 127.0);
        self.iu_acc.push(if t == 0.0 {
            if l >= 0.0 { 1 } else { -1 }
        } else {
            t as i8
        });
        if self.iu_acc.len() == IU_BITS {
            self.push_iu(out);
            self.iu_acc.clear();
        }
    }

    pub(super) fn signalling(&mut self) {
        let r = decode_signalling(&self.sf_llr, &mut self.sig_dec);
        let Some(s) = r else {
            self.st.sf_bad += 1;
            return;
        };
        self.st.sf_ok += 1;
        self.st.sf = Some(s);
        self.st.level = self.st.level.max(3);
        let Some(m) = self.modulation else { return };
        if s.frame_width_cu <= HEADER_CU
            || s.frame_width_cu % tdm_cu_per_slot(m) != 0
            || nbil(s.pat) == 0
        {
            return;
        }
        let changed = !self.sf_ok || s != self.sf;
        self.sf = s;
        self.sf_ok = true;
        self.frame_cu = s.frame_width_cu;
        self.slots_per_frame = self.frame_cu / tdm_cu_per_slot(m);
        if changed || !self.data_on {
            self.start_data();
        }
    }

    pub(super) fn start_data(&mut self) {
        self.pat = self.sf.pat;
        self.ncw = tdm_codewords(self.frame_cu, self.pat);
        self.cw_iu = nbil(self.pat) / IU_BITS;
        self.st.ti_too_large = false;
        let l = if self.ncw > 0 {
            ti_delays(&self.sf.ti, tdm_data_cu(self.frame_cu, self.pat))
        } else {
            None
        };
        let Some(l) = l else {
            self.data_on = false;
            return;
        };
        let bytes = ti_cells(&l);
        self.st.ti_lmax = l.iter().copied().max().unwrap_or(0);
        self.st.ti_bytes = bytes;
        if bytes > self.max_ti_bytes {
            self.st.ti_too_large = true;
            self.data_on = false;
            return;
        }
        self.ti.configure(&l, true);
        self.l = l;
        self.g_in = 0;
        self.iu_acc.clear();
        self.cw_idx = None;
        self.cw_fill = 0;
        self.cw_valid = false;
        self.cw_llr = vec![0.0; nbil(self.pat)];
        self.data_on = true;
    }

    pub(super) fn push_iu(&mut self, out: &mut Vec<TsEvent>) {
        let mut o = [0i8; IU_BITS];
        let branch = (self.g_in % BRANCHES as i64) as usize;
        self.ti.set_branch(branch);
        self.ti.process(&self.iu_acc, &mut o);
        let valid = self.g_in >= 48 * self.l[branch] as i64;
        let g_out = self.g_in - 48 * self.ti.lmax() as i64;
        self.g_in += 1;
        let frame_iu = (self.ncw * self.cw_iu) as i64;
        if frame_iu == 0 {
            return;
        }
        let pos_out = g_out.rem_euclid(frame_iu) as usize;
        let (c, off) = (pos_out / self.cw_iu, pos_out % self.cw_iu);
        if off == 0 {
            self.cw_idx = Some(c);
            self.cw_fill = 0;
            self.cw_valid = true;
        }
        if self.cw_idx != Some(c) || off != self.cw_fill {
            self.cw_idx = None;
            return;
        }
        if !valid {
            self.cw_valid = false;
        }
        for i in 0..IU_BITS {
            self.cw_llr[off * IU_BITS + i] = o[i] as f32 / LLR_SCALE;
        }
        self.cw_fill += 1;
        if self.cw_fill == self.cw_iu {
            if self.cw_valid {
                self.dec
                    .decode(&self.cw_llr, self.pat, &mut self.st.stats, out);
                self.st.level = 4;
            }
            self.cw_idx = None;
        }
    }

    /// Input at the rate given to `new`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<TsEvent>) {
        // in pieces of about half a slot, so that a blockage holds the timing loop before it wanders on the noise
        let piece = ((self.fs / self.front.config().symbol_rate.max(1.0) * SLOT_SYMBOLS as f64
            / 2.0) as usize)
            .max(1024);
        for c in x.chunks(piece) {
            self.feed_piece(c, out);
        }
    }

    pub(super) fn feed_piece(&mut self, x: &[Complex32], out: &mut Vec<TsEvent>) {
        let pw = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len().max(1) as f64;
        let low = self.slot_lock && self.good_power > 0.0 && pw < 0.3 * self.good_power;
        if low && !self.blocked {
            self.blocked = true;
            let sr = self.front.config().symbol_rate;
            let t = self.front.timer();
            t.set_loop(1e-7, 0.707);
            if self.good_rate > 0.0 {
                let ro = t.rate_offset();
                t.shift_integrator(ro - (self.good_rate / sr - 1.0));
            }
        } else if !low && self.blocked && pw > 0.5 * self.good_power {
            self.blocked = false;
            self.front.timer().set_loop(0.002, 0.707);
        }
        if self.slot_lock && self.bad_fields == 0 && !self.blocked {
            self.good_power = if self.good_power > 0.0 {
                0.98 * self.good_power + 0.02 * pw
            } else {
                pw
            };
        }
        if !self.slot_lock {
            self.good_power = 0.0;
        }
        self.tmp.clear();
        self.front.process(x, &mut self.tmp);
        self.samples_in += x.len() as i64;
        self.sy.extend_from_slice(&self.tmp);
        self.symbols_in += self.tmp.len() as i64;
        self.cand_symbols += self.tmp.len() as f64;
        if self.front.timer_ref().symbols() % 4096 < self.tmp.len() as u64 && !self.blocked {
            self.front.recentre();
        }
        loop {
            if !self.slot_lock {
                if !self.search_slot() {
                    break;
                }
                continue;
            }
            if !self.process_slot(out) {
                break;
            }
        }
        // bound the symbol buffer whatever happens
        if self.sy.len() > SLOT_SYMBOLS * 16 {
            let n = self.sy.len() - SLOT_SYMBOLS * 8;
            self.sy.drain(..n);
            self.sy_base += n as i64;
        }
        // automatic symbol rate: the next row of table 5.13 when no PL slot is found in 0.1 s, or no frame in 0.7 s
        let have_frames = self.st.level >= 2;
        let rate = self.front.config().symbol_rate;
        if self.fixed_rate <= 0.0
            && !self.cands.is_empty()
            && !have_frames
            && self.cand_symbols > if self.slot_lock { 0.7 } else { 0.1 } * rate
        {
            self.cand = (self.cand + 1) % self.cands.len();
            self.setup_front();
        }
        if have_frames {
            self.cand_symbols = 0.0;
        }
    }
}
