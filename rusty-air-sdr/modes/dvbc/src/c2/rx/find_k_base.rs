// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl C2Demod {
    pub fn new() -> Self {
        C2Demod {
            center_hz: 0.0,
            want_slice: None,
            want_plp: None,
            clock_ppm: 0.0,
            cfo_hz: 0.0,
            nco_phase: 0.0,
            slope_acc: 0.0,
            buf: Vec::new(),
            buf_pos: 0,
            fft: Fft::new(FFT),
            state: State::Search,
            gi: 1,
            gs: 64,
            ns: FFT + 64,
            dxv: 12,
            k_base: 0,
            have_k_base: false,
            prev_preamble_like: false,
            sym_index: 0,
            preamble_syms: 1,
            l1_width: 0,
            hdr: PreambleHeader::default(),
            l1: None,
            l1_rows: Vec::new(),
            l1_n0: Vec::new(),
            preamble_miss: 0,
            wk: Vec::new(),
            pilot_bit: Vec::new(),
            cp_mask: Vec::new(),
            q_of: Vec::new(),
            havg: vec![Complex32::new(0.0, 0.0); FFT],
            hvalid: vec![false; FFT],
            data_est: false,
            h: vec![Complex32::new(0.0, 0.0); FFT],
            present_mask: vec![false; FFT],
            interp: GridInterp::default(),
            sigma2: 1.0,
            sig_power: 1.0,
            slice_ok: false,
            slice_idx: None,
            plp_idx: None,
            geom: SliceCells::default(),
            ti_d: 1,
            ti_rows: Vec::new(),
            ti_n0: Vec::new(),
            stream: VecDeque::new(),
            stream_n0: VecDeque::new(),
            aligned: false,
            plp_start_valid: false,
            plp_start: 0,
            header_locked: false,
            header_fails: 0,
            cur_fec: Fec::default(),
            cur_blocks: 0,
            cur_cells: 0,
            cur_wanted: false,
            decode_fails: 0,
            unpack: BbUnpacker::new(),
            packets: 0,
            blocks_ok: 0,
            blocks_bad: 0,
            frames: 0,
            l1_good: 0,
            l1_bad: 0,
            sync_losses: 0,
            gse_frames: 0,
            mer_sum: 0.0,
            mer_n: 0,
            pre_ber_sum: 0.0,
            pre_ber_n: 0,
            rows: Vec::new(),
            stage: "searching for a signal".into(),
            sym_start: 0,
            nco_at_sym: 0.0,
            cells: Vec::new(),
            log: Vec::new(),
        }
    }

    pub fn reset(&mut self) {
        let (c, s, p) = (self.center_hz, self.want_slice, self.want_plp);
        *self = C2Demod::new();
        self.center_hz = c;
        self.want_slice = s;
        self.want_plp = p;
    }

    /// The tuned frequency (0 = unknown: the absolute carrier index is searched).
    pub fn set_center_hz(&mut self, hz: f64) {
        self.center_hz = if hz.is_finite() && hz > 0.0 && hz < 4e10 {
            hz
        } else {
            0.0
        };
    }

    /// None, None: the first data slice and its first PLP.
    pub fn select_plp(&mut self, slice: Option<u8>, plp: Option<u8>) {
        if (slice, plp) != (self.want_slice, self.want_plp) {
            self.want_slice = slice;
            self.want_plp = plp;
            if let Some(l1) = self.l1.clone() {
                self.apply_l1(l1, true);
            }
        }
    }

    pub fn locked(&self) -> bool {
        self.state == State::Data && self.slice_ok && self.blocks_ok > 0
    }

    pub(super) fn log(&mut self, s: String) {
        if self.log.len() < 64 {
            self.log.push(s);
        }
    }

    pub(super) fn advance(&mut self, n: usize) {
        self.buf_pos = (self.buf_pos + n).min(self.buf.len());
    }

    // ---------------------------------------------------------------- symbol timing
    pub(super) fn search(&mut self) -> bool {
        let need = (FFT + 64) * (SEARCH_SYMBOLS + 1);
        if self.buf.len() - self.buf_pos < need {
            return false;
        }
        let x = &self.buf[self.buf_pos..self.buf_pos + need];
        let nc = need - FFT;
        let mut sc = vec![Complex32::new(0.0, 0.0); nc + 1];
        let mut se = vec![0f32; nc + 1];
        for n in 0..nc {
            sc[n + 1] = sc[n] + x[n] * x[n + FFT].conj();
            se[n + 1] = se[n] + 0.5 * (x[n].norm_sqr() + x[n + FFT].norm_sqr());
        }
        let (mut best_v, mut best_gi, mut best_m, mut best_c) =
            (0f32, None, 0usize, Complex32::new(0.0, 0.0));
        for g in 0..2u8 {
            let gl = guard_samples(g);
            let nsym = FFT + gl;
            let mut j = 0;
            while (j + 1) * nsym + gl <= nc {
                j += 1;
            }
            let j = j.min(SEARCH_SYMBOLS);
            if j < 2 {
                continue;
            }
            for m in 0..nsym {
                let mut acc = 0f32;
                let mut cs = Complex32::new(0.0, 0.0);
                for jj in 0..j {
                    let p = m + jj * nsym;
                    let c = sc[p + gl] - sc[p];
                    let e = se[p + gl] - se[p];
                    if e > 0.0 {
                        acc += c.norm() / e;
                    }
                    cs += c;
                }
                acc /= j as f32;
                if acc > best_v && acc.is_finite() {
                    best_v = acc;
                    best_gi = Some(g);
                    best_m = m;
                    best_c = cs;
                }
            }
        }
        let Some(g) = best_gi.filter(|_| best_v >= GI_THRESHOLD) else {
            self.advance(self.ns * 4);
            self.stage = "searching for a signal".into();
            return true;
        };
        self.gi = g;
        self.gs = guard_samples(g);
        self.ns = symbol_samples(g);
        self.dxv = dx(g);
        let eps = -(best_c.im as f64).atan2(best_c.re as f64) / (2.0 * PI);
        self.advance(best_m);
        self.cfo_hz = eps * CARRIER_SPACING;
        self.nco_phase = 0.0;
        self.data_est = false;
        self.state = State::Timing;
        self.prev_preamble_like = false;
        let m = format!(
            "symbol timing found, guard interval 1/{}, correlation {:.2}, carrier offset {:+.0} Hz",
            if g == 1 { 64 } else { 128 },
            best_v,
            self.cfo_hz
        );
        self.log(m);
        self.stage = "looking for the preamble".into();
        true
    }

    // ---------------------------------------------------------------- one OFDM symbol -> window bins
    pub(super) fn take_symbol(&mut self) -> Option<Vec<Complex32>> {
        if self.buf.len() - self.buf_pos < self.ns + 1 {
            return None;
        }
        self.sym_start = self.buf_pos;
        self.nco_at_sym = self.nco_phase;
        Some(self.extract_symbol())
    }

    pub(super) fn retake_symbol(&mut self, delta: i64) -> Option<Vec<Complex32>> {
        let s = self.sym_start as i64 + delta;
        if s < 0 || s as usize + self.ns + 1 > self.buf.len() {
            return None;
        }
        self.buf_pos = s as usize;
        self.nco_phase = self.nco_at_sym;
        self.sym_start = self.buf_pos;
        Some(self.extract_symbol())
    }

    pub(super) fn extract_symbol(&mut self) -> Vec<Complex32> {
        let win_off = self.gs / 2;
        let x0 = self.buf_pos + win_off;
        let mut t: Vec<Complex32> = self.buf[x0..x0 + FFT].to_vec();
        let dph = -2.0 * PI * self.cfo_hz / SAMPLE_RATE;
        let mut ph = self.nco_phase + dph * win_off as f64;
        let (mut c, mut s) = (ph.cos(), ph.sin());
        let (dc, ds) = (dph.cos(), dph.sin());
        for (i, v) in t.iter_mut().enumerate() {
            *v *= Complex32::new(c as f32, s as f32);
            let nc = c * dc - s * ds;
            s = c * ds + s * dc;
            c = nc;
            if i & 255 == 255 {
                ph += dph * 256.0;
                c = ph.cos();
                s = ph.sin();
            }
        }
        self.nco_phase += dph * self.ns as f64;
        if self.have_k_base {
            let r = ((self.k_base + (FFT / 2) as i64) as i128 * self.ns as i128)
                .rem_euclid(FFT as i128);
            self.nco_phase += 2.0 * PI * r as f64 / FFT as f64;
        }
        self.nco_phase = self.nco_phase.rem_euclid(2.0 * PI);
        self.fft.forward(&mut t);
        let mut y = vec![Complex32::new(0.0, 0.0); FFT];
        for i in 0..FFT {
            y[(i + FFT / 2) % FFT] = t[i];
        }
        if self.slope_acc != 0.0 {
            for (b, v) in y.iter_mut().enumerate() {
                let p = -self.slope_acc * (b as f64 - (FFT / 2) as f64);
                *v *= Complex32::new(p.cos() as f32, p.sin() as f32);
            }
        }
        self.advance(self.ns);
        // a whole sample of timing offset moves the window instead
        let one = 2.0 * PI / FFT as f64;
        if self.slope_acc <= -one && self.buf.len() - self.buf_pos > 1 {
            self.advance(1);
            self.slope_acc += one;
        } else if self.slope_acc >= one && self.buf_pos >= 1 {
            self.buf_pos -= 1;
            self.slope_acc -= one;
        }
        y
    }

    pub(super) fn pilot_ref(&self, b: usize, amp: f32) -> f32 {
        amp * (1.0 - 2.0 * self.pilot_bit[b] as f32)
    }

    /// The delay of the useful part against the FFT window, from the phase step between preamble pilots.
    pub(super) fn preamble_delay(&self, y: &[Complex32], b0: usize) -> Option<f64> {
        let app = preamble_pilot_amp(self.gi);
        let mut pw: Vec<f32> = (b0..FFT).step_by(6).map(|b| y[b].norm_sqr()).collect();
        if pw.is_empty() {
            return None;
        }
        pw.sort_by(|a, b| a.total_cmp(b));
        let rf = pw[pw.len() / 2] * 0.2;
        let mut r = Complex32::new(0.0, 0.0);
        let mut n = 0;
        let mut b = b0;
        while b + 6 < FFT {
            if y[b].norm_sqr() >= rf && y[b + 6].norm_sqr() >= rf {
                r += (y[b + 6] / self.pilot_ref(b + 6, app))
                    * (y[b] / self.pilot_ref(b, app)).conj();
                n += 1;
            }
            b += 6;
        }
        (n >= 50).then(|| -(r.im as f64).atan2(r.re as f64) * FFT as f64 / (2.0 * PI * 6.0))
    }

    pub(super) fn pilot_phase_ratio(&self, y: &[Complex32]) -> f32 {
        let m = (self.dxv * DY) as usize;
        let mut p = vec![0f32; m];
        for (b, v) in y.iter().enumerate() {
            p[b % m] += v.norm_sqr();
        }
        p.sort_by(|a, b| a.total_cmp(b));
        let med = p[m / 2];
        if med > 0.0 { p[m - 1] / med } else { 0.0 }
    }

    // ---------------------------------------------------------------- the absolute carrier index
    pub(super) fn k_base_metric(kb: i64, prod: &[Complex32]) -> f32 {
        let (mut num, mut den) = (0f64, 0f64);
        let p = floor_mod(-kb, 6) as usize;
        for b in (p..FFT).step_by(6) {
            if b < 6 {
                continue;
            }
            let k = kb + b as i64;
            if floor_mod(k, L1_CARRIERS) == 0 {
                continue;
            }
            let d = data_scramble(k) ^ pilot_prbs(floor_mod(k, L1_CARRIERS) / 6);
            let v = prod[b].re as f64;
            num += if d != 0 { -v } else { v };
            den += prod[b].norm() as f64;
        }
        if den > 0.0 { (num / den) as f32 } else { 0.0 }
    }

    pub(super) fn products(y: &[Complex32]) -> Vec<Complex32> {
        let mut prod = vec![Complex32::new(0.0, 0.0); FFT];
        for b in 6..FFT {
            prod[b] = y[b] * y[b - 6].conj();
        }
        prod
    }

    pub(super) fn find_k_base(&mut self, y: &[Complex32]) -> bool {
        let prod = Self::products(y);
        let (best, best_k);
        if self.center_hz > 0.0 {
            let nominal = (self.center_hz / CARRIER_SPACING).round() as i64 - (FFT / 2) as i64;
            let mut b = 0f32;
            let mut bk = 0;
            for kb in nominal - KBASE_SEARCH..=nominal + KBASE_SEARCH {
                let m = Self::k_base_metric(kb, &prod);
                if m > b {
                    b = m;
                    bk = kb;
                }
            }
            best = b;
            best_k = bk;
        } else {
            // the pilot phase from the pilot energy, then every (k mod 3408, k mod 2047)
            let mut ph = [0f64; 6];
            for (b, v) in y.iter().enumerate() {
                ph[b % 6] += v.norm_sqr() as f64;
            }
            let mut p = 0;
            for i in 1..6 {
                if ph[i] > ph[p] {
                    p = i;
                }
            }
            let bins: Vec<usize> = (p..FFT).step_by(6).filter(|&b| b >= 6).collect();
            let t: Vec<f32> = bins.iter().map(|&b| prod[b].re).collect();
            let den: f64 = bins.iter().map(|&b| prod[b].norm() as f64).sum();
            if !(den > 0.0) {
                return false;
            }
            let wsign2: Vec<f32> = (0..2 * 2047 + 16)
                .map(|i| {
                    if data_scramble(i as i64 % 2047) != 0 {
                        -1.0
                    } else {
                        1.0
                    }
                })
                .collect();
            let bmod: Vec<usize> = bins.iter().map(|&b| b % 2047).collect();
            let mut u = vec![0f32; bins.len()];
            let (mut best_full, mut best_c, mut best_n) = (0f32, 0i64, 0usize);
            let mut c = floor_mod(-(p as i64), 6);
            while c < L1_CARRIERS {
                for i in 0..bins.len() {
                    let kk = (c + bins[i] as i64) % L1_CARRIERS;
                    u[i] = if kk == 0 {
                        0.0
                    } else if pilot_prbs(kk / 6) != 0 {
                        -t[i]
                    } else {
                        t[i]
                    };
                }
                let mut n0 = 0;
                while n0 < 2047 {
                    let mut acc = [0f32; 8];
                    for i in 0..bins.len() {
                        let w = &wsign2[n0 + bmod[i]..n0 + bmod[i] + 8];
                        for j in 0..8 {
                            acc[j] += u[i] * w[j];
                        }
                    }
                    for j in 0..8 {
                        if n0 + j < 2047 && acc[j] > best_full {
                            best_full = acc[j];
                            best_c = c;
                            best_n = n0 + j;
                        }
                    }
                    n0 += 8;
                }
                c += 6;
            }
            best = (best_full as f64 / den) as f32;
            // kb = c (mod 3408) = n (mod 2047)
            let Some(kb) = (0..2047i64)
                .map(|i| best_c + i * L1_CARRIERS)
                .find(|&cand| floor_mod(cand, 2047) == best_n as i64)
            else {
                return false;
            };
            best_k = kb;
        }
        if best < KBASE_THRESHOLD {
            return false;
        }
        self.set_k_base(best_k);
        let m = format!(
            "preamble found, window centre at carrier {} ({:.4} MHz), pilot correlation {:.2}",
            best_k + (FFT / 2) as i64,
            (best_k + (FFT / 2) as i64) as f64 * CARRIER_SPACING / 1e6,
            best
        );
        self.log(m);
        true
    }
}
