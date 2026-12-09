// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The acquisition, synchronisation and deinterleaving are adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors,
// https://github.com/theori-io/nrsc5): src/acquire.c (cyclic prefix correlation, filter taps, AM carrier tracking), src/sync.c (Costas
// loops on the reference subcarriers, integer offset search, block sync, channel estimate, MER, AM training symbols) and src/decode.c
// (interleavers). The soft demapping and the modulators are OnAir's own. Port of `core/src/hdr/hdr_phy.cpp`.

use super::*;

impl FmRx {
    pub fn new() -> Self {
        let mut side_taps: [Vec<C>; 2] = Default::default();
        for (side, taps) in side_taps.iter_mut().enumerate() {
            *taps = vec![C::new(0.0, 0.0); 32];
            let f0 = (if side == 1 { 1.0 } else { -1.0 }) * 451.0 / FFT_FM as f64;
            let fc = 110.0 / FFT_FM as f64;
            let pi = std::f64::consts::PI;
            let mut sum = 0.0;
            for (k, tap) in taps.iter_mut().enumerate().take(31) {
                let x = k as f64 - FILTER_DELAY as f64;
                let lp = if x == 0.0 {
                    2.0 * fc
                } else {
                    (2.0 * pi * fc * x).sin() / (pi * x)
                };
                let w = 0.54 + 0.46 * (pi * x / 16.0).cos();
                *tap = polar((2.0 * pi * f0 * x) as f32) * (lp * w) as f32;
                sum += lp * w;
            }
            for t in taps.iter_mut() {
                *t /= sum as f32;
            }
        }
        let bw = 0.05f32;
        let damp = std::f32::consts::FRAC_1_SQRT_2;
        let den = 1.0 + 2.0 * damp * bw + bw * bw;
        let mut r = FmRx {
            inp: vec![C::new(0.0, 0.0); SYM_FM * (BLK + 1)],
            side_taps,
            idx: 0,
            shape: window_shape(FFT_FM, CP_FM),
            cps: CpSearch::default(),
            prev_angle: 0.0,
            phase: Complex64::new(1.0, 0.0),
            keep_extra: 0,
            cfo: 0,
            state: 0,
            fft: FftPlanner::new().plan_fft_forward(FFT_FM),
            fft_buf: vec![C::new(0.0, 0.0); FFT_FM],
            sb: vec![C::new(0.0, 0.0); FFT_FM * BLK],
            ph: vec![0.0; FFT_FM * BLK],
            c_freq: vec![0.0; FFT_FM],
            c_phase: vec![0.0; FFT_FM],
            sidx: 0,
            psmi: 1,
            bc: 0,
            cfo_wait: 0,
            alpha: 4.0 * damp * bw / den,
            beta: 4.0 * bw * bw / den,
            samperr: 0,
            angle: 0.0,
            err_l: 0.0,
            err_u: 0.0,
            mer_cnt: 0,
            mer_l: 0.0,
            mer_u: 0.0,
            pm: vec![0.0; 16 * PM_BLOCK],
            started: false,
            vit: Viterbi::default(),
            soft: Vec::new(),
            bits: Vec::new(),
            ber: 0.0,
            syncs: 0,
            p1_frames: 0,
            p1_bad: 0,
            bad_run: 0,
            last_bc: -1,
            constel: Vec::new(),
            px: Default::default(),
        };
        r.reset();
        r
    }

    pub fn reset(&mut self) {
        self.idx = 0;
        self.prev_angle = 0.0;
        self.phase = Complex64::new(1.0, 0.0);
        self.keep_extra = 0;
        self.cfo = 0;
        self.state = 0;
        self.c_freq.fill(0.0);
        self.c_phase.fill(0.0);
        self.sidx = 0;
        self.psmi = 1;
        self.bc = 0;
        self.cfo_wait = 0;
        self.samperr = 0;
        self.angle = 0.0;
        self.err_l = 0.0;
        self.err_u = 0.0;
        self.mer_cnt = 0;
        self.mer_l = 0.0;
        self.mer_u = 0.0;
        self.started = false;
        self.ber = 0.0;
        self.bad_run = 0;
        self.last_bc = -1;
        self.constel.clear();
        for x in &mut self.px {
            x.dei.reset(P3_LEN_MP3);
            x.started = false;
        }
    }

    pub fn state(&self) -> i32 {
        self.state
    }

    pub fn stats(&self) -> L1Stats {
        L1Stats {
            state: self.state,
            cfo_hz: (self.prev_angle - 2.0 * PI * self.cfo as f32) as f64 * RATE_FM
                / (2.0 * std::f64::consts::PI * FFT_FM as f64),
            mer_lower: self.mer_l,
            mer_upper: self.mer_u,
            ber: self.ber,
            mode: if self.state == 2 { self.psmi } else { -1 },
            bc: self.last_bc,
            syncs: self.syncs,
            p1_frames: self.p1_frames,
            p1_bad: self.p1_bad,
            constel: self.constel.clone(),
        }
    }

    /// Samples at 744187.5 Hz, the RF spectrum.
    pub fn feed(&mut self, x: &[C], sink: &mut dyn L1Sink) {
        let size = SYM_FM * (BLK + 1);
        for &v in x {
            self.inp[self.idx] = finite(v).conj();
            self.idx += 1;
            if self.idx >= size {
                self.acquire(sink);
            }
        }
    }

    #[inline]
    pub(super) fn si(k: usize, n: usize) -> usize {
        k * BLK + n
    }

    pub(super) fn acquire(&mut self, sink: &mut dyn L1Sink) {
        let fftcp = SYM_FM as i32;
        let mut ang: f32;
        let mut se: i32;
        if self.state == 2 {
            se = fftcp / 2 + self.samperr;
            self.samperr = 0;
            let diff = -self.angle;
            self.angle = 0.0;
            ang = self.prev_angle + diff;
            self.prev_angle = ang;
        } else {
            let (sl, bl, ql) = self.cps.run(
                &self.inp,
                FFT_FM,
                CP_FM,
                BLK,
                &self.side_taps[0],
                &self.shape,
            );
            let (su, bu, qu) = self.cps.run(
                &self.inp,
                FFT_FM,
                CP_FM,
                BLK,
                &self.side_taps[1],
                &self.shape,
            );
            let (s, best) = if ql >= qu { (sl, bl) } else { (su, bu) };
            se = s as i32;
            let diff = (best * polar(-self.prev_angle)).arg();
            let factor = if self.prev_angle != 0.0 { 0.25 } else { 1.0 };
            ang = self.prev_angle + diff * factor;
            if !ang.is_finite() {
                ang = 0.0;
            }
            self.prev_angle = ang;
            if self.state == 0 {
                self.state = 1;
            }
        }
        se = se.clamp(0, fftcp);
        self.sync_adjust(fftcp / 2 - se);
        ang -= 2.0 * PI * self.cfo as f32;
        self.phase *= polar64(-((fftcp / 2 - se) as f64) * ang as f64 / FFT_FM as f64);
        let inc = polar64(ang as f64 / FFT_FM as f64);
        let se = se as usize;
        for i in 0..BLK {
            for j in 0..SYM_FM {
                let s = c32(self.phase) * self.inp[i * SYM_FM + j + se];
                if j < CP_FM {
                    self.fft_buf[j] = s * self.shape[j];
                } else if j < FFT_FM {
                    self.fft_buf[j] = s;
                } else {
                    self.fft_buf[j - FFT_FM] += s * self.shape[j];
                }
                self.phase *= inc;
            }
            let n = self.phase.norm();
            self.phase = if n > 0.0 && n.is_finite() {
                self.phase / n
            } else {
                Complex64::new(1.0, 0.0)
            };
            self.fft.process(&mut self.fft_buf);
            for k in 0..FFT_FM {
                self.sb[Self::si(k, self.sidx)] = self.fft_buf[(k + FFT_FM / 2) % FFT_FM];
            }
            self.sidx += 1;
            if self.sidx == BLK {
                self.sidx = 0;
                self.sync_process(sink);
            }
        }
        let size = SYM_FM * (BLK + 1);
        let keep = ((fftcp + (fftcp / 2 - se as i32)) as usize + self.keep_extra).min(size);
        self.keep_extra = 0;
        self.inp.copy_within(self.idx - keep..self.idx, 0);
        self.idx = keep;
    }

    pub(super) fn sync_adjust(&mut self, adj: i32) {
        for i in 0..14 * PW + 1 {
            let k = LB_START + i;
            self.c_phase[k] -=
                adj as f32 * (k as f32 - (FFT_FM / 2) as f32) * 2.0 * PI / FFT_FM as f32;
            let k = UB_END - i;
            self.c_phase[k] -=
                adj as f32 * (k as f32 - (FFT_FM / 2) as f32) * 2.0 * PI / FFT_FM as f32;
        }
    }

    pub(super) fn adjust_ref(&mut self, r: usize, c: i32) {
        const SYNC: [i8; 32] = [
            -1, 1, -1, -1, -1, 1, 1, 0, 1, -1, 0, 0, 0, -1, -1, 0, 0, 0, 0, 0, -1, 1, -1, 0, 0, 0,
            0, 0, 0, 0, 0, -1,
        ];
        let cfo_freq = 2.0 * PI * c as f32 * CP_FM as f32 / FFT_FM as f32;
        let mut cp = self.c_phase[r];
        let mut cf = self.c_freq[r];
        for n in 0..BLK {
            let v = self.sb[Self::si(r, n)];
            let mut err = (v * v * polar(-2.0 * cp)).arg() * 0.5;
            if !err.is_finite() {
                err = 0.0;
            }
            self.ph[Self::si(r, n)] = cp;
            self.sb[Self::si(r, n)] = v * polar(-cp);
            cf += self.beta * err;
            cf = cf.clamp(-0.5, 0.5);
            cp += cf + cfo_freq + self.alpha * err;
            if cp > PI {
                cp -= 2.0 * PI;
            }
            if cp < -PI {
                cp += 2.0 * PI;
            }
            if !cp.is_finite() {
                cp = 0.0;
            }
        }
        let x: f32 = (0..BLK)
            .map(|n| self.sb[Self::si(r, n)].re * SYNC[n] as f32)
            .sum();
        if x < 0.0 {
            for n in 0..BLK {
                self.ph[Self::si(r, n)] += PI;
                self.sb[Self::si(r, n)] = -self.sb[Self::si(r, n)];
            }
            cp += PI;
        }
        self.c_phase[r] = cp;
        self.c_freq[r] = cf;
    }

    pub(super) fn reset_ref(&mut self, r: usize) {
        for n in 0..BLK {
            let i = Self::si(r, n);
            self.sb[i] *= polar(self.ph[i]);
        }
    }

    pub(super) fn needle_for(rsid: usize) -> [i8; 32] {
        let mut nd: [i8; 32] = [
            0, 1, 0, 0, 0, 1, 1, -1, 1, 0, 0, 0, -1, 0, 0, -1, -1, -1, -1, -1, 0, 1, 0, -1, -1, -1,
            -1, -1, -1, -1, -1, 0,
        ];
        nd[10] = (rsid >> 1) as i8;
        nd[11] = ((rsid >> 1) ^ (rsid & 1)) as i8;
        nd
    }

    pub(super) fn decode_ref(&self, r: usize, rsid: usize) -> Option<(usize, usize)> {
        let nd = Self::needle_for(rsid);
        for (n, &want) in nd.iter().enumerate().take(BLK) {
            let b = (self.sb[Self::si(r, n)].re > 0.0) as i8;
            if want >= 0 && want != b {
                return None;
            }
        }
        let mut d = [0usize; 32];
        let mut prev = 0;
        for (n, dn) in d.iter_mut().enumerate() {
            let b = (self.sb[Self::si(r, n)].re > 0.0) as usize;
            *dn = b ^ prev;
            prev = b;
        }
        let bc = (d[16] << 3) | (d[17] << 2) | (d[18] << 1) | d[19];
        let psmi = (d[25] << 5) | (d[26] << 4) | (d[27] << 3) | (d[28] << 2) | (d[29] << 1) | d[30];
        Some((bc, psmi))
    }

    pub(super) fn find_ref(&self, r: usize, rsid: usize) -> Option<usize> {
        let nd = Self::needle_for(rsid);
        let mut d = [0u8; 32];
        for (n, dn) in d.iter_mut().enumerate() {
            *dn = (self.sb[Self::si(r, n)].re > 0.0) as u8;
        }
        if let Some(m) = fuzzy_match(&nd, &d) {
            return Some(m);
        }
        for v in &mut d {
            *v ^= 1;
        }
        fuzzy_match(&nd, &d)
    }

    pub(super) fn smag(&self, r: usize) -> f32 {
        (0..BLK)
            .map(|n| self.sb[Self::si(r, n)].re.abs())
            .sum::<f32>()
            / BLK as f32
    }

    pub(super) fn adjust_data(&mut self, lower: usize, upper: usize) {
        let s0 = self.smag(lower);
        let s19 = self.smag(upper);
        for n in 0..BLK {
            let up = polar(self.ph[Self::si(upper, n)]);
            let lo = polar(self.ph[Self::si(lower, n)]);
            for k in 1..PW {
                let den = up * (k as f32 * s19) + lo * ((PW - k) as f32 * s0);
                let cc = C::new(PW as f32, PW as f32) / den;
                let i = Self::si(lower + k, n);
                self.sb[i] = finite(self.sb[i] * cc);
            }
        }
    }

    pub(super) fn detect_cfo(&mut self) {
        for c in -2 * PW as i32..2 * PW as i32 {
            let mut cnt = [0i32; 32];
            for i in 0..=10usize {
                let r = (c + (LB_START + i * PW) as i32) as usize;
                self.adjust_ref(r, c);
                let off = self.find_ref(r, (MIDDLE_REF - i) & 3);
                self.reset_ref(r);
                if let Some(o) = off {
                    cnt[o] += 1;
                }
                let r = (c + (UB_END - i * PW) as i32) as usize;
                self.adjust_ref(r, c);
                let off = self.find_ref(r, (MIDDLE_REF - i) & 3);
                self.reset_ref(r);
                if let Some(o) = off {
                    cnt[o] += 1;
                }
            }
            let mut best = None;
            let mut best_cnt = 0;
            for (o, &n) in cnt.iter().enumerate() {
                if n > best_cnt {
                    best = Some(o);
                    best_cnt = n;
                }
            }
            if let Some(b) = best
                && best_cnt >= 3
            {
                self.keep_extra = ((BLK - b) % BLK) * SYM_FM;
                self.cfo += c;
                self.cfo_wait = 8;
                break;
            }
        }
    }
}
