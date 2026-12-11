// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl C2Demod {
    // ---------------------------------------------------------------- data symbol ld
    pub(super) fn data_symbol(&mut self, mut y: Vec<Complex32>, ld: usize, out: &mut Vec<RxOut>) {
        let Some(l1) = self.l1.as_ref() else { return };
        let (kmin, kmax) = (l1.k_min(), l1.k_max());
        let gi = self.gi;
        let mut pil = Vec::new();
        for b in 0..FFT {
            let k = self.k_base + b as i64;
            if k < kmin || k > kmax || floor_mod(k, 6) != 0 {
                continue;
            }
            let p = self.cp_mask[b]
                || k == kmin
                || k == kmax
                || is_scattered_pilot(k, ld, gi)
                || self
                    .geom
                    .notches
                    .iter()
                    .any(|n| k == n.0 - 1 || k == n.1 + 1);
            if p && !self.geom.is_notch(k) {
                pil.push(b);
            }
        }
        // common phase and timing slope against the averaged channel
        let (mut sw, mut sx, mut sy, mut sxx, mut sxy) = (0f64, 0f64, 0f64, 0f64, 0f64);
        for &b in &pil {
            if !self.hvalid[b] || self.havg[b].norm_sqr() < 0.1 * self.sig_power {
                continue;
            }
            let e = y[b] * (self.havg[b] * self.pilot_ref(b, PILOT_AMP)).conj();
            let w = e.norm() as f64;
            if !w.is_finite() {
                continue;
            }
            let ph = (e.im as f64).atan2(e.re as f64);
            let x = b as f64 - (FFT / 2) as f64;
            sw += w;
            sx += w * x;
            sy += w * ph;
            sxx += w * x * x;
            sxy += w * x * ph;
        }
        if sw > 0.0 {
            let det = sw * sxx - sx * sx;
            let beta = if det != 0.0 {
                (sw * sxy - sx * sy) / det
            } else {
                0.0
            };
            let a = (sy - beta * sx) / sw;
            if a.is_finite() && beta.is_finite() {
                for (b, v) in y.iter_mut().enumerate() {
                    let ph = -(a + beta * (b as f64 - (FFT / 2) as f64));
                    *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
                }
                self.nco_phase -= a;
                self.slope_acc += beta;
                let ts = symbol_seconds(gi);
                self.cfo_hz += 0.3 * a / (2.0 * PI * ts);
                let ppm =
                    (-beta * FFT as f64 / (2.0 * PI * self.ns as f64) * 1e6).clamp(-2000.0, 2000.0);
                self.clock_ppm = 0.9 * self.clock_ppm + 0.1 * ppm;
            }
        }
        // noise from the pilots against the averaged channel, then the average
        let (mut acc, mut n) = (0f64, 0);
        for &b in &pil {
            if self.hvalid[b] {
                let r = self.havg[b] * self.pilot_ref(b, PILOT_AMP);
                acc += (y[b] - r).norm_sqr() as f64;
                n += 1;
            }
        }
        if n > 8 && acc.is_finite() {
            self.sigma2 = 0.8 * self.sigma2 + 0.2 * (acc / n as f64) as f32;
        }
        for &b in &pil {
            let h = y[b] / self.pilot_ref(b, PILOT_AMP);
            if self.hvalid[b] {
                self.havg[b] = self.havg[b] * 0.75 + h * 0.25;
            } else {
                self.havg[b] = h;
                self.hvalid[b] = true;
            }
        }
        self.data_est = true;
        let b0 = floor_mod(-self.k_base, self.dxv) as usize;
        self.interpolate_grid(self.dxv as usize, b0);
        if !self.slice_ok {
            return;
        }
        let carriers = self.geom.data_carriers(ld);
        let nc = carriers.len();
        let r = ld % self.ti_d;
        if r == 0 {
            self.ti_rows = vec![Vec::new(); self.ti_d];
            self.ti_n0 = vec![Vec::new(); self.ti_d];
        }
        if self.ti_rows.len() != self.ti_d {
            return; // joined in the middle of a time interleaving block
        }
        let hs = freq_seq(2, nc, ld & 1 != 0);
        let mut orig = vec![Complex32::new(0.0, 0.0); nc];
        let mut on0 = vec![1e9f32; nc];
        for q in 0..nc {
            let b = (carriers[q] - self.k_base) as usize;
            let z = y[b] / self.h[b];
            let d = hs[q] as usize;
            if d < nc {
                orig[d] = if z.re.is_finite() && z.im.is_finite() {
                    z
                } else {
                    Complex32::new(0.0, 0.0)
                };
                on0[d] = self.n0_of(b);
            }
            if q % 7 == 0 && self.cells.len() < 2048 {
                self.cells.push(z);
            }
        }
        self.ti_rows[r] = orig;
        self.ti_n0[r] = on0;
        if r != self.ti_d - 1 {
            return;
        }
        // time de-interleaving of the block
        let ld0 = ld - r;
        let width = self.geom.width();
        let depth = self.ti_d;
        let mut mem = vec![vec![Complex32::new(0.0, 0.0); width]; depth];
        let mut mem_n0 = vec![vec![1e9f32; width]; depth];
        let mut is_data = vec![vec![false; width]; depth];
        for rr in 0..depth {
            let mut i = 0;
            for c in 0..width {
                if !self.geom.is_data(self.geom.k_min + c as i64, ld0 + rr) {
                    continue;
                }
                is_data[rr][c] = true;
                if i < self.ti_rows[rr].len() {
                    mem[rr][c] = self.ti_rows[rr][i];
                    mem_n0[rr][c] = self.ti_n0[rr][i];
                }
                i += 1;
            }
        }
        for (rr, c) in ti_write_order(depth, width) {
            if is_data[rr][c] {
                self.stream.push_back(mem[rr][c]);
                self.stream_n0.push_back(mem_n0[rr][c]);
            }
        }
        // bounded: a slice that never aligns does not grow the stream forever
        if self.stream.len() > 4 * 16200 + 64 * 3408 {
            let n = self.stream.len() - 4 * 16200;
            self.drop_cells(n);
            self.aligned = false;
        }
        self.parse_stream(out);
    }

    // ---------------------------------------------------------------- Data Slice Packets
    pub(super) fn drop_cells(&mut self, n: usize) {
        let n = n.min(self.stream.len());
        self.stream.drain(..n);
        self.stream_n0.drain(..n);
    }

    pub(super) fn head(&self, n: usize) -> (Vec<Complex32>, Vec<f32>) {
        (
            self.stream.iter().take(n).copied().collect(),
            self.stream_n0.iter().take(n).copied().collect(),
        )
    }

    pub(super) fn set_row_fec(&mut self, slice_id: u8, h: &FecFrameHeader) {
        if h.modulation == 0 {
            return;
        }
        if let Some(r) = self
            .rows
            .iter_mut()
            .find(|r| r.slice_id == slice_id && r.plp_id == h.plp_id)
        {
            r.fec = Fec {
                fec_type: h.fec_type,
                modulation: h.modulation,
                cod: h.cod,
            };
        }
    }

    pub(super) fn parse_stream(&mut self, out: &mut Vec<RxOut>) {
        let (Some(l1), Some(si), Some(pi)) = (self.l1.as_ref(), self.slice_idx, self.plp_idx)
        else {
            return;
        };
        let s = l1.slices[si].clone();
        let want_id = s.plps[pi].id;
        if s.slice_type == 0 {
            if !self.aligned {
                if !self.plp_start_valid || self.stream.len() < self.plp_start {
                    return;
                }
                self.drop_cells(self.plp_start);
                self.aligned = true;
                let d = dims(&self.cur_fec);
                self.cur_cells = d.map(|d| d.cells).unwrap_or(0);
                self.cur_wanted = d.is_some();
                if self.cur_cells == 0 {
                    return;
                }
            }
            while self.cur_cells > 0 && self.stream.len() >= self.cur_cells {
                self.decode_one(out);
            }
            return;
        }
        // Type 2: FECFrame headers
        let hem = s.fec_header_type == 1;
        let hc = header_cells(hem);
        loop {
            if !self.header_locked {
                if self.stream.len() < hc + 1 {
                    return;
                }
                let (c, n0) = self.head(hc);
                if header_correlation(&c, hem) < 0.45 {
                    self.drop_cells(1);
                    continue;
                }
                let (v, metric) = decode_header(&c, &n0, hem);
                let h = FecFrameHeader::unpack(v);
                let len = xfec_frame_cells(h.fec_type, h.modulation);
                let f = Fec {
                    fec_type: h.fec_type,
                    modulation: h.modulation,
                    cod: h.cod,
                };
                let valid = len > 0
                    && (h.modulation == 0 || (h.modulation <= 5 && (1..=5).contains(&h.cod)));
                if metric < HEADER_OK || !valid {
                    self.drop_cells(1);
                    continue;
                }
                self.drop_cells(hc);
                self.header_locked = true;
                self.header_fails = 0;
                self.start_frame(f, len, &h, want_id, s.id);
                continue;
            }
            if self.cur_blocks > 0 {
                if self.stream.len() < self.cur_cells {
                    return;
                }
                self.decode_one(out);
                self.cur_blocks -= 1;
                continue;
            }
            if self.stream.len() < hc {
                return;
            }
            let (c, n0) = self.head(hc);
            let (v, metric) = decode_header(&c, &n0, hem);
            let h = FecFrameHeader::unpack(v);
            let len = xfec_frame_cells(h.fec_type, h.modulation);
            if metric < HEADER_OK || len == 0 {
                self.header_fails += 1;
                if self.header_fails >= 2 {
                    self.header_locked = false;
                    self.sync_losses += 1;
                } else {
                    self.drop_cells(hc);
                }
                continue;
            }
            self.header_fails = 0;
            self.drop_cells(hc);
            let f = Fec {
                fec_type: h.fec_type,
                modulation: h.modulation,
                cod: h.cod,
            };
            self.start_frame(f, len, &h, want_id, s.id);
        }
    }

    pub(super) fn start_frame(
        &mut self,
        f: Fec,
        len: usize,
        h: &FecFrameHeader,
        want_id: u8,
        slice_id: u8,
    ) {
        self.cur_fec = f;
        self.cur_cells = len;
        self.cur_blocks = h.counter as usize + 1;
        self.cur_wanted = (1..=5).contains(&h.modulation)
            && h.plp_id == want_id
            && dims(&f).is_some()
            && dims(&f).is_some_and(|d| d.cells == len);
        if self.cur_wanted && !mod_cod_valid(&f) {
            // not in tables 11, but decodable: decode it anyway
        }
        self.set_row_fec(slice_id, h);
    }

    pub(super) fn decode_one(&mut self, out: &mut Vec<RxOut>) {
        let (c, n0) = self.head(self.cur_cells);
        self.drop_cells(self.cur_cells);
        if !self.cur_wanted {
            return;
        }
        let mut bb = Vec::new();
        let r = decode_block(&self.cur_fec, &c, &n0, &mut bb, 50);
        if !r.ok {
            self.blocks_bad += 1;
            self.decode_fails += 1;
            self.unpack.lost(&mut Sink(out, &mut self.packets));
            let type1 = self
                .l1
                .as_ref()
                .zip(self.slice_idx)
                .is_some_and(|(l, si)| l.slices[si].slice_type == 0);
            if type1 && self.decode_fails >= 8 {
                self.aligned = false;
                self.plp_start_valid = false;
                self.stream.clear();
                self.stream_n0.clear();
                self.decode_fails = 0;
                self.sync_losses += 1;
            }
            return;
        }
        self.decode_fails = 0;
        self.blocks_ok += 1;
        self.pre_ber_sum += r.pre_ber;
        self.pre_ber_n += 1;
        {
            let step = (self.cur_cells / 200).max(1);
            let (mut sp, mut ep) = (0f64, 0f64);
            for z in c.iter().step_by(step) {
                sp += 1.0;
                ep += nearest_error(self.cur_fec.modulation, *z) as f64;
            }
            if ep > 0.0 {
                self.mer_sum += 10.0 * (sp / ep).log10();
                self.mer_n += 1;
            }
            if self.mer_n > 256 {
                self.mer_sum /= 2.0;
                self.mer_n /= 2;
                self.pre_ber_sum /= 2.0;
                self.pre_ber_n /= 2;
            }
        }
        let bytes: Vec<u8> = bb
            .chunks_exact(8)
            .map(|c| c.iter().fold(0u8, |a, &b| (a << 1) | (b & 1)))
            .collect();
        match BbHeader::parse(&bytes) {
            Some(h) if h.crc_ok && h.ts_gs == 2 => {
                // GSE (IP) payloads are not taken apart here
                self.gse_frames += 1;
            }
            Some(h) if h.crc_ok => self.unpack.push(&bytes, &mut Sink(out, &mut self.packets)),
            _ => self.unpack.lost(&mut Sink(out, &mut self.packets)),
        }
    }

    // ---------------------------------------------------------------- the symbol loop
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<RxOut>) {
        self.buf.extend(x.iter().map(|v| clean(*v)));
        self.process(out);
        if self.buf_pos > self.ns * 16 {
            self.buf.drain(..self.buf_pos);
            self.sym_start = self.sym_start.saturating_sub(self.buf_pos);
            self.buf_pos = 0;
        }
    }
}
