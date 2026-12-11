// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The acquisition, synchronisation and deinterleaving are adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors,
// https://github.com/theori-io/nrsc5): src/acquire.c (cyclic prefix correlation, filter taps, AM carrier tracking), src/sync.c (Costas
// loops on the reference subcarriers, integer offset search, block sync, channel estimate, MER, AM training symbols) and src/decode.c
// (interleavers). The soft demapping and the modulators are OnAir's own. Port of `core/src/hdr/hdr_phy.cpp`.

use super::*;

impl AmRx {
    pub fn new() -> Self {
        // decimation by 16: a Kaiser windowed sinc, passband 16 kHz, stopband from 30 kHz
        let taps = crate::util::kaiser_lowpass(256, 23000.0 / RATE_FM, 7.0);
        let n_el = 8 * 32 * AM_COLS;
        let mut r = AmRx {
            ring: vec![C::new(0.0, 0.0); taps.len() * 2],
            taps,
            taps_hyb: TAPS_AM.iter().map(|&t| C::new(t, 0.0)).collect(),
            taps_ma3: taps_ma3(),
            inp: vec![C::new(0.0, 0.0); SYM_AM * (BLK + 1)],
            idx: 0,
            shape: window_shape(FFT_AM, CP_AM),
            cps: CpSearch::default(),
            prev_angle: 0.0,
            phase: Complex64::new(1.0, 0.0),
            keep_extra: 0,
            cfo: 0,
            state: 0,
            fft: FftPlanner::new().plan_fft_forward(FFT_AM),
            fft_buf: vec![C::new(0.0, 0.0); FFT_AM],
            sb: vec![C::new(0.0, 0.0); FFT_AM * BLK],
            sidx: 0,
            psmi: 1,
            bc: 0,
            rdbi: 0,
            cfo_wait: 0,
            history: 0,
            wide_cp: false,
            cp_blocks: 0,
            ang_f: [0.0; 2],
            valid_age: 99,
            pn_corr: Vec::new(),
            pn_lp: Vec::new(),
            pn_ph: Vec::new(),
            dr_cum: 0.0,
            dr_e0: 0.0,
            ppm_out: 0.0,
            dr_blocks: 0,
            dr_have: false,
            ppm_new: false,
            samperr: 0,
            slope: 0.0,
            constel: Vec::new(),
            pl: vec![0.0; n_el * 6],
            pu: vec![0.0; n_el * 6],
            ss: vec![0.0; n_el * 4],
            tt: vec![0.0; n_el * 2],
            ss6: vec![0.0; n_el * 6],
            tt6: vec![0.0; n_el * 6],
            ml_hist: Vec::new(),
            mu_hist: Vec::new(),
            eml_hist: Vec::new(),
            emu_hist: Vec::new(),
            vit: Viterbi::default(),
            soft: Vec::new(),
            cw: Vec::new(),
            bits: Vec::new(),
            ber: 0.0,
            mer: 0.0,
            mer_acc: 0.0,
            mer_n: 0,
            syncs: 0,
            p1_frames: 0,
            p1_bad: 0,
            bad_run: 0,
            last_bc: -1,
            rpos: 0,
            dphase: 0,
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
        self.slope = 0.0;
        self.sidx = 0;
        self.psmi = 1;
        self.bc = 0;
        self.rdbi = 0;
        self.cfo_wait = 0;
        self.history = 0;
        self.samperr = 0;
        self.wide_cp = false;
        self.cp_blocks = 0;
        self.ang_f = [0.0; 2];
        self.valid_age = 99;
        self.dr_cum = 0.0;
        self.dr_e0 = 0.0;
        self.dr_blocks = 0;
        self.dr_have = false;
        self.ppm_new = false;
        self.ml_hist.clear();
        self.mu_hist.clear();
        self.eml_hist.clear();
        self.emu_hist.clear();
        self.ber = 0.0;
        self.mer = 0.0;
        self.mer_acc = 0.0;
        self.mer_n = 0;
        self.bad_run = 0;
        self.last_bc = -1;
        self.ring.fill(C::new(0.0, 0.0));
        self.rpos = 0;
        self.dphase = 0;
    }

    pub fn state(&self) -> i32 {
        self.state
    }

    /// A new measurement of the sample clock error left in the input (positive: too many samples).
    pub fn clock_ppm(&mut self) -> Option<f64> {
        if !self.ppm_new || self.state != 2 {
            return None;
        }
        self.ppm_new = false;
        Some(self.ppm_out)
    }

    pub fn stats(&self) -> L1Stats {
        L1Stats {
            state: self.state,
            cfo_hz: -((self.prev_angle - 2.0 * PI * self.cfo as f32) as f64 / FFT_AM as f64
                - self.slope as f64)
                * RATE_AM
                / (2.0 * std::f64::consts::PI),
            mer_lower: self.mer,
            mer_upper: self.mer,
            ber: self.ber,
            mode: if self.state == 2 { self.psmi } else { -1 },
            bc: self.last_bc,
            syncs: self.syncs,
            p1_frames: self.p1_frames,
            p1_bad: self.p1_bad,
            constel: self.constel.clone(),
        }
    }

    /// Samples at 744187.5 Hz; decimated by 16 inside.
    pub fn feed(&mut self, x: &[C], sink: &mut dyn L1Sink) {
        let l = self.taps.len();
        let size = SYM_AM * (BLK + 1);
        for &v in x {
            let v = finite(v);
            self.ring[self.rpos] = v;
            self.ring[self.rpos + l] = v;
            self.rpos = (self.rpos + 1) % l;
            self.dphase += 1;
            if self.dphase < 16 {
                continue;
            }
            self.dphase = 0;
            let hp = &self.ring[self.rpos..self.rpos + l];
            let (mut re, mut im) = (0f32, 0f32);
            for (t, s) in self.taps.iter().zip(hp) {
                re += t * s.re;
                im += t * s.im;
            }
            self.inp[self.idx] = C::new(re, im);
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
        let fftcp = SYM_AM as i32;
        let off = (FFT_AM - CP_AM) / 2;
        let mut ang: f32;
        let mut se: i32;
        if self.state == 2 {
            se = fftcp / 2 + self.samperr;
            self.samperr = 0;
            ang = self.prev_angle;
        } else {
            // hybrid (MA1) or all-digital (MA3): the two prefix filters take turns, 10 blocks each, until block sync
            self.cp_blocks += 1;
            if self.cp_blocks > 10 && (self.valid_age >= 3 || self.cp_blocks > 30) {
                self.ang_f[self.wide_cp as usize] = self.prev_angle;
                self.cp_blocks = 0;
                self.wide_cp = !self.wide_cp;
                self.prev_angle = self.ang_f[self.wide_cp as usize];
            }
            let taps = if self.wide_cp {
                &self.taps_ma3
            } else {
                &self.taps_hyb
            };
            let (s, best, _) = self
                .cps
                .run(&self.inp, FFT_AM, CP_AM, BLK, taps, &self.shape);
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
        ang -= 2.0 * PI * self.cfo as f32;
        self.phase *= polar64(-((fftcp / 2 - se) as f64) * ang as f64 / FFT_AM as f64);
        let mut inc = polar64(ang as f64 / FFT_AM as f64);
        let seu = se as usize;
        self.carrier_wander(seu, inc);
        // the analog carrier gives the phase and the fine frequency (nrsc5 acquire.c, AM)
        {
            let (mut y, mut sy, mut sxy, mut sx2) = (0f32, 0f32, 0f32, 0f32);
            let mut last_c = C::new(1.0, 0.0);
            let mut tp = self.phase;
            let mut mag = vec![0f32; FFT_AM];
            for i in 0..BLK {
                self.symbol_fft(i, seu, &mut tp, inc, off);
                let x = fftcp as f32 * (i as f32 - (BLK - 1) as f32 / 2.0);
                let c = self.fft_buf[(CENTER_AM + FFT_AM / 2) % FFT_AM];
                if i == 0 {
                    y = c.arg();
                } else {
                    y += (c / last_c).arg();
                }
                if !y.is_finite() {
                    y = 0.0;
                }
                last_c = c;
                sy += y;
                sxy += x * y;
                sx2 += x * x;
                if self.state != 2 {
                    for (j, m) in mag
                        .iter_mut()
                        .enumerate()
                        .take(CENTER_AM + PIDS_OUTER + 1)
                        .skip(CENTER_AM - PIDS_OUTER)
                    {
                        *m += self.fft_buf[(j + FFT_AM / 2) % FFT_AM].norm();
                    }
                }
            }
            if self.state != 2 {
                let mut mi = CENTER_AM;
                for j in CENTER_AM - PIDS_OUTER..=CENTER_AM + PIDS_OUTER {
                    if mag[j] > mag[mi] {
                        mi = j;
                    }
                }
                self.cfo += mi as i32 - CENTER_AM as i32;
                self.cfo = self.cfo.clamp(-(FFT_AM as i32), FFT_AM as i32);
            }
            self.slope = sxy / sx2;
            if !self.slope.is_finite() {
                self.slope = 0.0;
            }
            inc *= polar64(-(self.slope as f64));
            if self.state == 2 && self.slope.abs() < 0.02 {
                self.prev_angle -= 0.3 * self.slope * FFT_AM as f32;
            }
            self.phase *=
                polar64((-sy / BLK as f32 + self.slope * BLK as f32 * fftcp as f32 / 2.0) as f64);
        }
        for i in 0..BLK {
            let mut ph = self.phase;
            self.symbol_fft(i, seu, &mut ph, inc, off);
            self.phase = ph;
            for k in 0..FFT_AM {
                self.sb[Self::si(k, self.sidx)] = self.fft_buf[(k + FFT_AM / 2) % FFT_AM];
            }
            self.sidx += 1;
            if self.sidx == BLK {
                self.sidx = 0;
                self.sync_process(sink);
            }
        }
        let size = SYM_AM * (BLK + 1);
        let keep = ((fftcp + (fftcp / 2 - se)) as usize + self.keep_extra).min(size);
        self.keep_extra = 0;
        self.inp.copy_within(self.idx - keep..self.idx, 0);
        self.idx = keep;
    }

    /// The oscillator's phase noise: the carrier's phase sample by sample (a zero-phase 40 Hz low-pass), less its straight line, is
    /// taken out of every sample.
    pub(super) fn carrier_wander(&mut self, se: usize, inc: Complex64) {
        let l = BLK * SYM_AM;
        self.pn_lp.resize(l, C::new(0.0, 0.0));
        self.pn_corr.resize(l, C::new(0.0, 0.0));
        let mut ph = self.phase;
        for n in 0..l {
            self.pn_lp[n] = c32(ph) * self.inp[n + se];
            ph *= inc;
            if n & 255 == 255 {
                let m = ph.norm();
                ph = if m > 0.0 && m.is_finite() {
                    ph / m
                } else {
                    Complex64::new(1.0, 0.0)
                };
            }
        }
        let a = (1.0 - (-2.0 * std::f64::consts::PI * 40.0 / RATE_AM).exp()) as f32;
        let mut z = self.pn_lp[0];
        for n in 0..l {
            z += (self.pn_lp[n] - z) * a;
            self.pn_lp[n] = z;
        }
        for n in (0..l).rev() {
            z += (self.pn_lp[n] - z) * a;
            self.pn_lp[n] = z;
        }
        let mut y = self.pn_lp[0].arg() as f64;
        let (mut sx, mut sy, mut sxx, mut sxy) = (0f64, 0f64, 0f64, 0f64);
        self.pn_ph.resize(l, 0.0);
        for n in 0..l {
            if n > 0 {
                y += (self.pn_lp[n] * self.pn_lp[n - 1].conj()).arg() as f64;
            }
            self.pn_ph[n] = y as f32;
            let x = n as f64;
            sx += x;
            sy += y;
            sxx += x * x;
            sxy += x * y;
        }
        let nn = l as f64;
        let b = (nn * sxy - sx * sy) / (nn * sxx - sx * sx);
        let a0 = (sy - b * sx) / nn;
        let ok = b.is_finite() && a0.is_finite();
        for n in 0..l {
            self.pn_corr[n] = if ok {
                finite(polar(-(self.pn_ph[n] as f64 - (a0 + b * n as f64)) as f32))
            } else {
                C::new(1.0, 0.0)
            };
        }
    }

    pub(super) fn symbol_fft(
        &mut self,
        i: usize,
        se: usize,
        ph: &mut Complex64,
        inc: Complex64,
        off: usize,
    ) {
        let have_pc = self.pn_corr.len() == BLK * SYM_AM;
        for j in 0..SYM_AM {
            let mut s = c32(*ph) * self.inp[i * SYM_AM + j + se];
            if have_pc {
                s *= self.pn_corr[i * SYM_AM + j];
            }
            let d = (j + off) % FFT_AM;
            if j < CP_AM {
                self.fft_buf[d] = s * self.shape[j];
            } else if j < FFT_AM {
                self.fft_buf[d] = s;
            } else {
                self.fft_buf[d] += s * self.shape[j];
            }
            *ph *= inc;
        }
        let m = ph.norm();
        *ph = if m > 0.0 && m.is_finite() {
            *ph / m
        } else {
            Complex64::new(1.0, 0.0)
        };
        self.fft.process(&mut self.fft_buf);
    }

    pub(super) fn find_block(&mut self, r: usize) -> Option<u32> {
        const ND: [i8; 32] = [
            0, 1, 1, 0, 0, 1, 0, -1, -1, 1, -1, -1, -1, -1, 0, -1, -1, -1, -1, -1, -1, 1, 1, -1,
            -1, -1, -1, -1, -1, -1, -1, -1,
        ];
        let mut d = [0u8; 32];
        for n in 0..BLK {
            d[n] = (self.sb[Self::si(r, n)].im > 0.0) as u8;
            if ND[n] >= 0 && d[n] != ND[n] as u8 {
                return None;
            }
        }
        if d[7] ^ d[8] != 0
            || d[10] ^ d[11] ^ d[12] ^ d[13] != 0
            || d[15] ^ d[16] ^ d[17] ^ d[18] ^ d[19] ^ d[20] != 0
            || d[23..32].iter().fold(0, |a, &b| a ^ b) != 0
        {
            return None;
        }
        let b = ((d[17] as u32) << 2) | ((d[18] as u32) << 1) | d[19] as u32;
        if b == 0 {
            self.psmi = ((d[26] as i32) << 4)
                | ((d[27] as i32) << 3)
                | ((d[28] as i32) << 2)
                | ((d[29] as i32) << 1)
                | d[30] as i32;
            self.rdbi = d[15];
        }
        Some(b)
    }

    pub(super) fn find_ref(&self, r: usize) -> Option<usize> {
        const ND: [i8; 23] = [
            0, 1, 1, 0, 0, 1, 0, -1, -1, 1, -1, -1, -1, -1, 0, -1, -1, -1, -1, -1, -1, 1, 1,
        ];
        let mut d = [0u8; 32];
        for (n, dn) in d.iter_mut().enumerate() {
            *dn = (self.sb[Self::si(r, n)].im > 0.0) as u8;
        }
        fuzzy_match(&ND, &d)
    }
}
