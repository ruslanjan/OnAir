// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Demod {
    pub fn new() -> Demod {
        let mut d = Demod {
            p: Params::default(),
            mode: 3,
            cps: 0,
            dps: 0,
            k: 0,
            n: 0,
            k_edge: 0,
            pos_edge: 12,
            seg: [SegmentInfo::default(); SEGMENTS],
            layers: Default::default(),
            used: [false; 3],
            tau0: 0.0,
            started: false,
            symbols: 0,
            runs: Vec::new(),
            interp: GridInterp::default(),
            pend: VecDeque::new(),
            prev_out: Vec::new(),
            prev_out_valid: false,
            ce_d1: 0.0,
            ce_d2: 0.0,
            ce_alpha: 1.0,
            ce_stats: 0,
            prev_y: Vec::new(),
            prev_valid: false,
            sigma2: 1e-3,
            snr: 0.0,
            acc_phi: 0.0,
            acc_slope: 0.0,
            cp_k: Vec::new(),
            cp_ref: Vec::new(),
            cp_ref_valid: false,
            yd: Vec::new(),
            have_tmcc: false,
            tmcc_bits: [[0; SYMBOLS_PER_FRAME]; 2],
            tmcc_car: Vec::new(),
            data_idx: Vec::new(),
            ti_v: Vec::new(),
            ti_n: Vec::new(),
            ti_pos: Vec::new(),
            val: Vec::new(),
            nv: Vec::new(),
            dv: Vec::new(),
            dn: Vec::new(),
            cells: Default::default(),
            nn: Default::default(),
            gi: Vec::new(),
            carry_out: Vec::new(),
            rand: &super::super::tables::RANDOMIZING3,
        };
        let mut p = Params::default();
        p.layer[0] = Layer::new(13, QPSK, R12, 0);
        d.configure(&p);
        d
    }

    pub fn params(&self) -> &Params {
        &self.p
    }

    pub(super) fn run_top_pilot(&self, p1: usize) -> usize {
        if p1 == self.pos_edge {
            return self.k_edge;
        }
        if self.p.tsb != 0 && p1 + 1 < SEGMENTS {
            let s = SEGMENT_AT_POSITION[p1 + 1];
            if self.seg[s].layer.is_some() && self.seg[s].diff {
                return (p1 + 1) * self.cps;
            }
        }
        0
    }

    /// The signal parameters (from the TMCC); starts over.
    pub fn configure(&mut self, p: &Params) {
        // what the merge would already have released
        let mut rel = Vec::new();
        self.merge_into(&mut rel);
        self.carry_out.extend(rel);
        for li in 0..3 {
            if self.used[li] {
                // the rest of the old configuration's packets
                let rest: Vec<LayerPacket> = self.layers[li].out.drain(..).map(|x| x.1).collect();
                self.carry_out.extend(rest);
            }
        }
        if self.carry_out.len() > MAX_QUEUE {
            let cut = self.carry_out.len() - MAX_QUEUE;
            self.carry_out.drain(..cut);
        }
        self.p = *p;
        let mode = p.mode;
        self.mode = mode;
        self.cps = carriers_per_segment(mode);
        self.dps = data_per_segment(mode);
        self.k = total_carriers(mode);
        self.n = fft_n(mode) / tsb_decimation(p.tsb);
        self.k_edge = edge_carrier(mode, p.tsb);
        self.pos_edge = last_position(p.tsb);
        self.rand = match mode {
            1 => &super::super::tables::RANDOMIZING1,
            2 => &super::super::tables::RANDOMIZING2,
            _ => &super::super::tables::RANDOMIZING3,
        };
        self.seg = segment_layout(p).unwrap_or([SegmentInfo::default(); SEGMENTS]);
        for i in 0..3 {
            if p.layer[i].used() {
                self.layers[i].configure(i, mode, p.layer[i]);
            } else {
                self.layers[i] = LayerDecoder::default();
            }
            self.used[i] = p.layer[i].used();
        }
        self.have_tmcc = false;
        self.tmcc_car.clear();
        for pos in 0..SEGMENTS {
            let s = SEGMENT_AT_POSITION[pos];
            if self.seg[s].layer.is_none() {
                continue;
            }
            for k in tmcc_carriers(mode, pos, self.seg[s].diff) {
                self.tmcc_car
                    .push((k, if self.seg[s].diff { 0 } else { 1 }));
            }
        }
        self.started = false;
        self.symbols = 0;
        self.prev_valid = false;
        self.sigma2 = 1e-3;
        self.pend.clear();
        self.prev_out_valid = false;
        self.ce_d1 = 0.0;
        self.ce_d2 = 0.0;
        self.ce_alpha = 1.0;
        self.ce_stats = 0;
        self.acc_phi = 0.0;
        self.acc_slope = 0.0;
        self.cp_ref_valid = false;
        self.cp_k.clear();
        for pos in 0..SEGMENTS {
            let s = SEGMENT_AT_POSITION[pos];
            if self.seg[s].layer.is_some() && self.seg[s].diff {
                self.cp_k.push(pos * self.cps);
            }
        }
        self.cp_k.push(self.k_edge);
        self.cp_ref = vec![Complex32::new(1.0, 0.0); self.cp_k.len()];
        self.runs.clear();
        let mut pos = 0;
        while pos < SEGMENTS {
            let s = SEGMENT_AT_POSITION[pos];
            if self.seg[s].layer.is_some() && !self.seg[s].diff {
                let mut q = pos;
                while q + 1 < SEGMENTS {
                    let sn = SEGMENT_AT_POSITION[q + 1];
                    if self.seg[sn].layer.is_some() && !self.seg[sn].diff {
                        q += 1;
                    } else {
                        break;
                    }
                }
                let top = self.run_top_pilot(q);
                let carriers = (q - pos + 1) * self.cps + (top != 0) as usize;
                let ng = carriers.div_ceil(3);
                let z = Complex32::new(0.0, 0.0);
                self.runs.push(Run {
                    p0: pos,
                    p1: q,
                    top,
                    carriers,
                    grid: vec![z; ng],
                    h: Vec::new(),
                    filled: 0,
                    lag: (0.0, 0.0),
                    raw1: vec![z; ng],
                    raw2: vec![z; ng],
                    raw_n: vec![0; ng],
                    cnt: vec![0; ng],
                    hv: vec![z; ng * HIST],
                    ht: vec![-1; ng * HIST],
                    edge: VecDeque::new(),
                });
                pos = q + 1;
            } else {
                pos += 1;
            }
        }
        let dps = self.dps;
        self.ti_v = vec![Vec::new(); SEGMENTS * dps];
        self.ti_n = vec![Vec::new(); SEGMENTS * dps];
        self.ti_pos = vec![0; SEGMENTS * dps];
        self.data_idx = (0..SEGMENTS).map(|_| Default::default()).collect();
        let mut roles = vec![0u8; self.cps];
        for s in 0..SEGMENTS {
            let Some(li) = self.seg[s].layer else {
                continue;
            };
            let ii = interleaving_length(mode, p.layer[li].ti);
            for i in 0..dps {
                let d = ii * (95 - (i * 5) % 96);
                self.ti_v[s * dps + i] = vec![Complex32::new(0.0, 0.0); d];
                self.ti_n[s * dps + i] = vec![ERASURE; d];
            }
            for ph in 0..4 {
                segment_roles(mode, s, self.seg[s].diff, ph, &mut roles);
                self.data_idx[s][ph] = (0..self.cps).filter(|&i| roles[i] == ROLE_DATA).collect();
            }
        }
        self.val = vec![Vec::new(); SEGMENTS];
        self.nv = vec![Vec::new(); SEGMENTS];
        self.dv = vec![Vec::new(); SEGMENTS];
        self.dn = vec![Vec::new(); SEGMENTS];
    }

    /// The TMCC information bits once known: the TMCC carriers then also serve as pilots for the tracking.
    pub fn set_tmcc_info(&mut self, info: &[u8; TMCC_INFO_BITS]) {
        self.tmcc_bits[0] = tmcc_frame_bits(info, true, true);
        self.tmcc_bits[1] = tmcc_frame_bits(info, true, false);
        self.have_tmcc = true;
    }

    pub fn set_delay_centre(&mut self, tau0: f64) {
        self.tau0 = tau0;
    }

    pub fn snr_db(&self) -> f64 {
        self.snr
    }

    pub fn layer_stats(&self, i: usize) -> LayerStats {
        self.layers[i.min(2)].st
    }

    /// The last symbol after the common phase and timing correction (K carriers).
    pub fn corrected(&self) -> &[Complex32] {
        &self.yd
    }

    pub(super) fn cp_pilot(&self, k: usize) -> f32 {
        if k == self.k_edge {
            return edge_carrier_value(self.mode, self.p.tsb);
        }
        let pos = k / self.cps;
        pilot_value(prbs_w(self.mode, SEGMENT_AT_POSITION[pos.min(12)])[0])
    }

    pub(super) fn track(&mut self, yraw: &[Complex32], sym: usize) {
        let kc = (self.k / 2) as f64;
        let sp = sym % 4;
        // (carrier, phase, weight, decided)
        let mut pts: Vec<(usize, f64, f64, bool)> = Vec::new();
        let (aphi, asl) = (self.acc_phi, self.acc_slope);
        let mut collect = |k: usize, z: Complex32, r: Complex32, decided: bool| {
            let a = aphi + asl * (k as f64 - kc);
            let (zr, zi) = c64(z);
            let (rr, ri) = c64(r);
            let (c, s) = (-a).sin_cos();
            let (c, s) = (s, c);
            // z * e^{-ja} * conj(r)
            let (ur, ui) = (zr * c - zi * s, zr * s + zi * c);
            let (vr, vi) = (ur * rr + ui * ri, ui * rr - ur * ri);
            let w = (vr * vr + vi * vi).sqrt();
            if w > 1e-12 {
                pts.push((k, vi.atan2(vr), w, decided));
            }
        };
        let cps = self.cps;
        for r in &self.runs {
            if r.filled < 4 {
                continue;
            }
            let k0 = r.p0 * cps;
            for pos in r.p0..=r.p1 {
                let w = prbs_w(self.mode, SEGMENT_AT_POSITION[pos]);
                let mut i = 3 * sp;
                while i < cps {
                    let k = pos * cps + i;
                    let g = (k - k0) / 3;
                    if r.raw_n[g] > 0 {
                        collect(k, yraw[k] / pilot_value(w[i]), r.raw1[g], false);
                    }
                    i += 12;
                }
            }
        }
        if self.have_tmcc && self.prev_valid && sym >= 17 {
            for &(k, ty) in &self.tmcc_car {
                let f = if self.tmcc_bits[ty][sym] != 0 {
                    -1.0
                } else {
                    1.0
                };
                collect(k, yraw[k], self.prev_y[k] * f, true);
            }
        }
        if self.cp_ref_valid && self.runs.is_empty() {
            for j in 0..self.cp_k.len() {
                let k = self.cp_k[j];
                if k == self.k_edge || self.seg[SEGMENT_AT_POSITION[(k / cps).min(12)]].diff {
                    collect(k, yraw[k] / self.cp_pilot(k), self.cp_ref[j], false);
                }
            }
        }
        if !pts.is_empty() {
            let (mut sr, mut si) = (0.0, 0.0);
            for q in pts.iter().filter(|q| !q.3) {
                sr += q.2 * q.1.cos();
                si += q.2 * q.1.sin();
            }
            if sr != 0.0 || si != 0.0 {
                let rf = si.atan2(sr);
                pts.retain(|q| !(q.3 && (q.1 - rf).cos() < 0.0));
            }
            let (mut sr, mut si) = (0.0, 0.0);
            for q in &pts {
                sr += q.2 * q.1.cos();
                si += q.2 * q.1.sin();
            }
            let phi0 = si.atan2(sr);
            let (mut sw, mut sx, mut sy, mut sxx, mut sxy) = (0.0, 0.0, 0.0, 0.0, 0.0);
            for q in &pts {
                let mut d = q.1 - phi0;
                while d > PI {
                    d -= 2.0 * PI;
                }
                while d < -PI {
                    d += 2.0 * PI;
                }
                let x = q.0 as f64 - kc;
                sw += q.2;
                sx += q.2 * x;
                sy += q.2 * d;
                sxx += q.2 * x * x;
                sxy += q.2 * x * d;
            }
            let mut ds = 0.0;
            let mut dp = phi0;
            let det = sw * sxx - sx * sx;
            if pts.len() >= 6 && det > 1e-12 * sw * sw {
                ds = (sw * sxy - sx * sy) / det;
                dp = phi0 + (sy - ds * sx) / sw;
            }
            if ds.is_finite() && dp.is_finite() {
                self.acc_phi = (self.acc_phi + dp) % (2.0 * PI);
                self.acc_slope += ds;
            }
        }
        self.yd.resize(self.k, Complex32::new(0.0, 0.0));
        let ph0 = -(self.acc_phi - self.acc_slope * kc);
        let dph = -self.acc_slope;
        for (o, &y) in self.yd.iter_mut().zip(yraw.iter()) {
            *o = y;
        }
        super::super::ofdm::rotate(&mut self.yd, ph0, dph);
        for j in 0..self.cp_k.len() {
            let k = self.cp_k[j];
            let v = self.yd[k] / self.cp_pilot(k);
            self.cp_ref[j] = if self.cp_ref_valid {
                self.cp_ref[j] * 0.85 + v * 0.15
            } else {
                v
            };
        }
        self.cp_ref_valid = true;
    }

    pub(super) fn time_interp(r: &Run, g: usize, m: i64) -> Complex32 {
        let hv = &r.hv[g * HIST..g * HIST + HIST];
        let ht = &r.ht[g * HIST..g * HIST + HIST];
        let Some(j1) = (0..HIST).find(|&j| ht[j] >= 0 && ht[j] > m) else {
            return r.grid[g];
        };
        if j1 == 0 || ht[j1 - 1] < 0 {
            return hv[j1];
        }
        if j1 >= 2 && j1 + 1 < HIST && ht[j1 - 2] >= 0 && ht[j1 + 1] >= 0 {
            let t = [
                ht[j1 - 2] as f64,
                ht[j1 - 1] as f64,
                ht[j1] as f64,
                ht[j1 + 1] as f64,
            ];
            let mut acc = Complex32::new(0.0, 0.0);
            for a in 0..4 {
                let mut w = 1.0;
                for b in 0..4 {
                    if b != a {
                        w *= (m as f64 - t[b]) / (t[a] - t[b]);
                    }
                }
                acc += hv[j1 - 2 + a] * w as f32;
            }
            return acc;
        }
        let f = (m - ht[j1 - 1]) as f32 / (ht[j1] - ht[j1 - 1]) as f32;
        hv[j1 - 1] + (hv[j1] - hv[j1 - 1]) * f
    }
}
