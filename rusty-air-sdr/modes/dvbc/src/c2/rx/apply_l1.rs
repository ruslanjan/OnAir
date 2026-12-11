// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl C2Demod {
    pub(super) fn set_k_base(&mut self, kb: i64) {
        if !self.have_k_base {
            // the symbol just taken went without the common phase step of clause 10.1 (the window's carrier index
            // was not known yet): the next one needs it (fixed from the C++, where the first data symbols then
            // pulled the frequency loop off by up to a few hundred Hz and the first FEC block failed)
            let r = ((kb + (FFT / 2) as i64) as i128 * self.ns as i128).rem_euclid(FFT as i128);
            self.nco_phase += 2.0 * PI * r as f64 / FFT as f64;
        }
        self.k_base = kb;
        self.have_k_base = true;
        self.wk = vec![0; FFT];
        self.pilot_bit = vec![0; FFT];
        self.cp_mask = vec![false; FFT];
        self.q_of = vec![-1; FFT];
        let mut rb = ReferenceBlock::default();
        for b in 0..FFT {
            let k = kb + b as i64;
            self.wk[b] = data_scramble(k);
            self.cp_mask[b] = is_continual_pilot(k);
            if floor_mod(k, 6) == 0 {
                rb.set(floor_div(k, L1_CARRIERS));
                self.pilot_bit[b] = rb.bit(k);
            } else {
                self.q_of[b] = preamble_cell_index(floor_mod(k, L1_CARRIERS)) as i32;
            }
        }
    }

    // ---------------------------------------------------------------- channel from a pilot grid
    pub(super) fn interpolate_grid(&mut self, s: usize, b0: usize) {
        let m = (FFT - b0).div_ceil(s);
        let mut grid = vec![Complex32::new(0.0, 0.0); m];
        let mut pw = Vec::new();
        for n in 0..m {
            let b = b0 + s * n;
            if self.hvalid[b] {
                grid[n] = self.havg[b];
                pw.push(self.havg[b].norm_sqr());
            }
        }
        if pw.is_empty() {
            self.h = vec![Complex32::new(0.0, 0.0); FFT];
            self.present_mask = vec![false; FFT];
            return;
        }
        pw.sort_by(|a, b| a.total_cmp(b));
        let upper = &pw[pw.len() / 2..];
        let rf = upper.iter().sum::<f32>() / upper.len() as f32;
        self.sig_power = rf;
        let present: Vec<bool> = (0..m)
            .map(|n| self.hvalid[b0 + s * n] && grid[n].norm_sqr() > 0.1 * rf)
            .collect();
        for b in 0..FFT {
            let n = ((b as i64 - b0 as i64 + (s / 2) as i64) / s as i64).clamp(0, m as i64 - 1)
                as usize;
            self.present_mask[b] = present[n];
        }
        let (mut last, mut first) = (None, None);
        for n in 0..m {
            if present[n] {
                last = Some(n);
                if first.is_none() {
                    first = Some(n);
                }
            } else if let Some(l) = last {
                grid[n] = grid[l];
            }
        }
        if let Some(f) = first {
            for n in 0..f {
                grid[n] = grid[f];
            }
        }
        let mut hs = Vec::new();
        self.interp.run(
            &grid,
            s,
            FFT - b0,
            FFT,
            (self.gs - self.gs / 2) as f64,
            &mut hs,
        );
        for b in 0..FFT {
            self.h[b] = if b >= b0 { hs[b - b0] } else { hs[0] };
        }
    }

    pub(super) fn present(&self, b: usize) -> bool {
        self.present_mask[b]
    }

    pub(super) fn n0_of(&self, b: usize) -> f32 {
        let h2 = self.h[b].norm_sqr();
        if h2 > 1e-12 {
            0.5 * self.sigma2 / h2
        } else {
            1e9
        }
    }

    // ---------------------------------------------------------------- preamble symbol lp
    pub(super) fn preamble_symbol(&mut self, mut y: Vec<Complex32>, lp: usize) -> bool {
        let b0 = floor_mod(-self.k_base, 6) as usize;
        let app = preamble_pilot_amp(self.gi);
        if let Some(d) = self.preamble_delay(&y, b0) {
            let delta = (d - (self.gs / 2) as f64).round() as i64;
            if delta != 0
                && delta.unsigned_abs() < 3 * self.gs as u64
                && let Some(y2) = self.retake_symbol(delta)
            {
                y = y2;
                self.slope_acc = 0.0;
                self.data_est = false;
            }
        }
        let mut hp = Vec::new();
        for b in (b0..FFT).step_by(6) {
            self.havg[b] = y[b] / self.pilot_ref(b, app);
            self.hvalid[b] = true;
            hp.push(self.havg[b]);
        }
        self.interpolate_grid(6, b0);
        let (mut acc, mut n) = (0f64, 0);
        let sp = self.sig_power;
        for i in 1..hp.len().saturating_sub(1) {
            if hp[i].norm_sqr() <= 0.1 * sp
                || hp[i - 1].norm_sqr() <= 0.1 * sp
                || hp[i + 1].norm_sqr() <= 0.1 * sp
            {
                continue;
            }
            acc += (hp[i - 1] - hp[i] * 2.0 + hp[i + 1]).norm_sqr() as f64;
            n += 1;
        }
        if !self.data_est && n > 0 {
            self.sigma2 = (acc / n as f64 / 6.0 * (app * app) as f64) as f32;
        }
        // the 2840 cells of the L1 block, both copies combined
        let mut x = vec![Complex32::new(0.0, 0.0); L1_DATA_CELLS];
        let mut w = vec![0f32; L1_DATA_CELLS];
        for b in 0..FFT {
            let q = self.q_of[b];
            if q < 0 || !self.present(b) {
                continue;
            }
            let mut z = y[b] / self.h[b];
            if self.wk[b] != 0 {
                z = -z;
            }
            let wt = 1.0 / self.n0_of(b);
            if !(z.re.is_finite() && z.im.is_finite() && wt.is_finite()) {
                continue;
            }
            x[q as usize] += z * wt;
            w[q as usize] += wt;
        }
        let mut orig = vec![Complex32::new(0.0, 0.0); L1_DATA_CELLS];
        let mut on0 = vec![1e9f32; L1_DATA_CELLS];
        let hs = freq_seq(2, L1_DATA_CELLS, lp & 1 != 0);
        for q in 0..L1_DATA_CELLS {
            if w[q] > 0.0 {
                let d = hs[q] as usize;
                if d < L1_DATA_CELLS {
                    orig[d] = x[q] / w[q];
                    on0[d] = 1.0 / w[q];
                }
            }
        }
        let (hv, metric) = decode_header(&orig[..32], &on0[..32], false);
        if metric < HEADER_OK {
            return false;
        }
        let h = PreambleHeader::unpack(hv);
        let Some((fb, ps, _ks, cpb)) = l1_geometry(&h) else {
            return false;
        };
        if lp == 0 {
            self.hdr = h;
            self.preamble_syms = ps;
            self.l1_width = fb * cpb / ps;
            self.l1_rows = vec![Vec::new(); ps];
            self.l1_n0 = vec![Vec::new(); ps];
        } else if h != self.hdr {
            return false;
        }
        if lp >= self.preamble_syms || self.l1_width == 0 {
            return false;
        }
        let u = PREAMBLE_HEADER_CELLS + self.l1_width;
        let mut row = vec![Complex32::new(0.0, 0.0); self.l1_width];
        let mut rown0 = vec![1e9f32; self.l1_width];
        for c in 0..self.l1_width {
            let (mut s, mut wt) = (Complex32::new(0.0, 0.0), 0f32);
            let mut q = PREAMBLE_HEADER_CELLS + c;
            while q < L1_DATA_CELLS {
                let ww = 1.0 / on0[q];
                s += orig[q] * ww;
                wt += ww;
                q += u;
            }
            if wt > 0.0 {
                row[c] = s / wt;
                rown0[c] = 1.0 / wt;
            }
        }
        self.l1_rows[lp] = row;
        self.l1_n0[lp] = rown0;
        true
    }

    pub(super) fn apply_l1(&mut self, nl: L1Part2, force: bool) {
        let changed = force
            || self.l1.as_ref().is_none_or(|o| {
                nl.start_frequency != o.start_frequency
                    || nl.bandwidth != o.bandwidth
                    || nl.slices.len() != o.slices.len()
                    || nl.guard_interval != o.guard_interval
                    || nl.notches != o.notches
            });
        if changed && !force {
            let m = format!("L1: {}", nl.summary());
            self.log(m);
        }
        self.l1 = Some(nl.clone());
        let l1 = nl;
        if l1.guard_interval != self.gi {
            self.log(
                "the L1 signals another guard interval than the one found: resynchronising".into(),
            );
            self.state = State::Search;
            return;
        }
        let si = l1.slices.iter().position(|s| {
            self.want_slice.is_none_or(|w| s.id == w) && s.offset_right > s.offset_left
        });
        let pi = si.and_then(|si| {
            let s = &l1.slices[si];
            s.plps
                .iter()
                .position(|p| self.want_plp.is_none_or(|w| p.id == w))
                .or((!s.plps.is_empty()).then_some(0))
        });
        let new_sel = si != self.slice_idx || pi != self.plp_idx || changed;
        self.slice_idx = si;
        self.plp_idx = pi;
        let old_rows = std::mem::take(&mut self.rows);
        for s in &l1.slices {
            for p in &s.plps {
                let mut r = PlpRow {
                    slice_id: s.id,
                    plp_id: p.id,
                    payload_type: p.payload_type,
                    fec: Fec::default(),
                };
                if s.slice_type == 0 {
                    r.fec = Fec {
                        fec_type: p.fec_type,
                        modulation: p.modulation,
                        cod: p.cod,
                    };
                } else if let Some(o) = old_rows
                    .iter()
                    .find(|o| o.slice_id == s.id && o.plp_id == p.id)
                {
                    r.fec = o.fec;
                }
                self.rows.push(r);
            }
        }
        let (Some(si), Some(pi)) = (si, pi) else {
            self.slice_ok = false;
            self.stage = "no data slice to decode".into();
            return;
        };
        let s = &l1.slices[si];
        if new_sel {
            let d = dx(self.gi);
            self.geom = SliceCells {
                gi: self.gi,
                sys_k_min: l1.k_min(),
                sys_k_max: l1.k_max(),
                reserved_tones: l1.reserved_tone != 0,
                notches: l1
                    .notches
                    .iter()
                    .filter(|n| n.width > 0)
                    .map(|n| (l1.notch_k_min(n), l1.notch_k_max(n)))
                    .collect(),
                k_min: l1.slice_k_min(s),
                k_max: l1.slice_k_max(s),
            };
            let _ = d;
            self.ti_d = ti_depth(s.ti_depth);
            self.slice_ok = self.geom.k_min - self.k_base >= 0
                && self.geom.k_max - self.k_base < FFT as i64
                && self.geom.width() <= L1_CARRIERS as usize
                && self.geom.width() > 0;
            if !self.slice_ok {
                self.stage = "the data slice is outside the input window".into();
                let m = format!(
                    "data slice {} is not inside the 7.61 MHz window: tune to its tuning position",
                    s.id
                );
                self.log(m);
                return;
            }
            self.stream.clear();
            self.stream_n0.clear();
            self.aligned = false;
            self.header_locked = false;
            self.header_fails = 0;
            self.decode_fails = 0;
            self.unpack = BbUnpacker::new();
            self.ti_rows.clear();
            let m = format!(
                "decoding data slice {} ({} carriers, Type {}, time interleaving {}) PLP {}",
                s.id,
                self.geom.width(),
                s.slice_type + 1,
                self.ti_d,
                s.plps[pi].id
            );
            self.log(m);
            if s.slice_type == 0 {
                let p = &s.plps[pi];
                self.cur_fec = Fec {
                    fec_type: p.fec_type,
                    modulation: p.modulation,
                    cod: p.cod,
                };
            }
        }
        if s.slice_type == 0 {
            self.plp_start = s.plps[pi].start as usize;
            self.plp_start_valid = true;
        }
        self.stage = "decoding".into();
    }
}
