// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The acquisition, synchronisation and deinterleaving are adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors,
// https://github.com/theori-io/nrsc5): src/acquire.c (cyclic prefix correlation, filter taps, AM carrier tracking), src/sync.c (Costas
// loops on the reference subcarriers, integer offset search, block sync, channel estimate, MER, AM training symbols) and src/decode.c
// (interleavers). The soft demapping and the modulators are OnAir's own. Port of `core/src/hdr/hdr_phy.cpp`.

use super::*;

impl AmRx {
    pub(super) fn sync_process(&mut self, sink: &mut dyn L1Sink) {
        for i in REF_AM..=MAX_AM {
            for n in 0..BLK {
                let k = Self::si(CENTER_AM - i, n);
                self.sb[k] = -self.sb[k].conj();
            }
        }
        let ma3 = self.psmi == 2;
        if !ma3 {
            for i in REF_AM..=PIDS_OUTER {
                for n in 0..BLK {
                    let lo = self.sb[Self::si(CENTER_AM - i, n)];
                    self.sb[Self::si(CENTER_AM + i, n)] += lo;
                }
            }
        }
        if self.state == 1 && self.cfo_wait == 0 {
            if let Some(o) = self.find_ref(CENTER_AM + REF_AM)
                && o > 0
            {
                self.keep_extra = ((BLK - o) % BLK) * SYM_AM;
                self.cfo_wait = 8;
            }
        } else if self.cfo_wait > 0 {
            self.cfo_wait -= 1;
        }
        if self.state == 1 {
            let b = self.find_block(CENTER_AM + REF_AM);
            match b {
                None => {
                    self.valid_age += 1;
                    self.history = 0;
                }
                Some(b) => {
                    self.valid_age = 0;
                    self.history = (self.history << 4) | b;
                }
            }
            if self.history & 0xFFFF == 0x5670 {
                self.bc = 0;
                self.state = 2;
                self.syncs += 1;
                self.history = 0;
                self.cp_blocks = 0;
                self.ml_hist.clear();
                self.mu_hist.clear();
                self.eml_hist.clear();
                self.emu_hist.clear();
                self.bad_run = 0;
                sink.block_sync();
            }
        }
        if self.state != 2 {
            return;
        }
        let ma3 = self.psmi == 2;
        self.last_bc = self.bc as i32;
        let s = |k: usize, n: usize| self.sb[Self::si(k, n)];
        // PIDS: two 16-QAM subcarriers with training symbols in rows 8 and 24
        let (p1, p2) = if ma3 {
            (CENTER_AM - PIDS_INNER, CENTER_AM + PIDS_INNER)
        } else {
            (CENTER_AM + PIDS_INNER, CENTER_AM + PIDS_OUTER)
        };
        let tr16 = C::new(1.5, -0.5);
        let m1 = finite(tr16 * 2.0 / (s(p1, 8) + s(p1, 24)));
        let m2 = finite(tr16 * 2.0 / (s(p2, 8) + s(p2, 24)));
        let mut ps = vec![0f32; BLK * 2 * 4];
        for n in 0..BLK {
            let a = s(p1, n) * m1;
            let b = s(p2, n) * m2;
            soft16(a.re, &mut ps[n * 8..]);
            soft16(a.im, &mut ps[n * 8 + 2..]);
            soft16(b.re, &mut ps[n * 8 + 4..]);
            soft16(b.im, &mut ps[n * 8 + 6..]);
        }
        // primary, secondary and tertiary: each column has two training symbols
        let pri = if ma3 { INNER_START } else { OUTER_START };
        let sec = MIDDLE_START;
        let ter = if ma3 { MIDDLE_START } else { INNER_START };
        let mut pl_m = [C::new(0.0, 0.0); AM_COLS];
        let mut pu_m = pl_m;
        let mut s_m = pl_m;
        let mut t_m = pl_m;
        let mut se = 0f32;
        for col in 0..AM_COLS {
            let t1 = (5 + 11 * col) % 32;
            let t2 = (21 + 11 * col) % 32;
            let mult = |k: usize, r: C| finite(r * 2.0 / (s(k, t1) + s(k, t2)));
            let tr64 = C::new(2.5, -2.5);
            pl_m[col] = mult(CENTER_AM - pri - col, tr64);
            pu_m[col] = mult(CENTER_AM + pri + col, tr64);
            if !ma3 {
                s_m[col] = mult(CENTER_AM + sec + col, C::new(1.5, -0.5));
                t_m[col] = mult(CENTER_AM + ter + col, C::new(-0.5, 0.5));
            } else {
                s_m[col] = mult(CENTER_AM + sec + col, tr64);
                t_m[col] = mult(CENTER_AM - ter - col, tr64);
            }
            if col > 0 {
                se += phase_diff(pl_m[col].arg(), pl_m[col - 1].arg());
                se += phase_diff(pu_m[col].arg(), pu_m[col - 1].arg());
            }
        }
        se = se / (2 * (AM_COLS - 1)) as f32 * FFT_AM as f32 / (2.0 * PI);
        if !se.is_finite() {
            se = 0.0;
        }
        self.samperr = (se.round() as i32).clamp(-(SYM_AM as i32) / 2, SYM_AM as i32 / 2);
        // the sample clock, measured over 8 blocks
        {
            let e = self.dr_cum + se as f64;
            if !self.dr_have {
                self.dr_e0 = e;
                self.dr_blocks = 0;
                self.dr_have = true;
            } else {
                self.dr_blocks += 1;
                if self.dr_blocks >= 8 {
                    let ppm =
                        (e - self.dr_e0) / (self.dr_blocks as f64 * (BLK * SYM_AM) as f64) * 1e6;
                    if ppm.abs() < 400.0 {
                        self.ppm_out = ppm;
                        self.ppm_new = true;
                    }
                    self.dr_have = false;
                    self.dr_cum = 0.0;
                }
            }
            if self.dr_have {
                self.dr_cum += self.samperr as f64;
            }
        }
        // soft bits, weighted by the noise
        let mut e = 0f32;
        let mut ne = 0;
        let base = self.bc * 32 * AM_COLS;
        let nearest = |v: f32| (v.floor() + 0.5).clamp(-3.5, 3.5);
        self.constel.clear();
        for n in 0..BLK {
            for col in 0..AM_COLS {
                let el = base + n * AM_COLS + col;
                let a = self.sb[Self::si(CENTER_AM - pri - col, n)] * pl_m[col];
                let b = self.sb[Self::si(CENTER_AM + pri + col, n)] * pu_m[col];
                if n & 3 == 0 {
                    self.constel.push(a);
                    self.constel.push(b);
                }
                soft64(a.re, &mut self.pl[el * 6..]);
                soft64(a.im, &mut self.pl[el * 6 + 3..]);
                soft64(b.re, &mut self.pu[el * 6..]);
                soft64(b.im, &mut self.pu[el * 6 + 3..]);
                e += (a - C::new(nearest(a.re), nearest(a.im))).norm_sqr()
                    + (b - C::new(nearest(b.re), nearest(b.im))).norm_sqr();
                ne += 2;
                if !ma3 {
                    let sv = self.sb[Self::si(CENTER_AM + sec + col, n)] * s_m[col];
                    let tv = self.sb[Self::si(CENTER_AM + ter + col, n)] * t_m[col];
                    soft16(sv.re, &mut self.ss[el * 4..]);
                    soft16(sv.im, &mut self.ss[el * 4 + 2..]);
                    self.tt[el * 2] = tv.re;
                    self.tt[el * 2 + 1] = tv.im;
                } else {
                    let sv = self.sb[Self::si(CENTER_AM + sec + col, n)] * s_m[col];
                    let tv = self.sb[Self::si(CENTER_AM - ter - col, n)] * t_m[col];
                    soft64(sv.re, &mut self.ss6[el * 6..]);
                    soft64(sv.im, &mut self.ss6[el * 6 + 3..]);
                    soft64(tv.re, &mut self.tt6[el * 6..]);
                    soft64(tv.im, &mut self.tt6[el * 6 + 3..]);
                }
            }
        }
        let m = 10.5 * ne as f32 / e.max(1e-6);
        let m = if m.is_finite() { m } else { 0.0 };
        self.mer_acc += m;
        self.mer_n += 1;
        if self.mer_n == 8 {
            self.mer = 10.0 * (self.mer_acc / 8.0).max(1e-6).log10();
            self.mer_acc = 0.0;
            self.mer_n = 0;
        }
        let w = m.min(100.0);
        let r = base * 6..(base + BLK * AM_COLS) * 6;
        let fix = |v: &mut f32| *v = if v.is_finite() { *v * w } else { 0.0 };
        self.pl[r.clone()].iter_mut().for_each(fix);
        self.pu[r.clone()].iter_mut().for_each(fix);
        if ma3 {
            self.ss6[r.clone()].iter_mut().for_each(fix);
            self.tt6[r].iter_mut().for_each(fix);
        } else {
            let r4 = base * 4..(base + BLK * AM_COLS) * 4;
            let r2 = base * 2..(base + BLK * AM_COLS) * 2;
            let fix0 = |v: &mut f32| {
                if !v.is_finite() {
                    *v = 0.0
                }
            };
            self.ss[r4].iter_mut().for_each(fix0);
            self.tt[r2].iter_mut().for_each(fix0);
        }
        self.decode_pids(&ps, sink);
        if self.bc == 7 {
            self.frame_done(ma3, sink);
        }
        self.bc = (self.bc + 1) % 8;
    }

    pub(super) fn decode_pids(&mut self, ps: &[f32], sink: &mut dyn L1Sink) {
        let mm = am_maps();
        let off1 = self.psmi == 1 && self.rdbi != 0;
        self.soft.clear();
        self.soft.resize(240, 0.0);
        for i in 0..10 {
            for j in 0..12 {
                let n = i * 12 + j;
                let il = ps[mm.pids_row_l[n] * 8 + mm.pids_bit_l[n]];
                let iu = ps[mm.pids_row_u[n] * 8 + 4 + mm.pids_bit_u[n]];
                self.soft[i * 24 + PIDS_IL_DELAY[j]] = if off1 { 0.0 } else { il };
                self.soft[i * 24 + PIDS_IU_DELAY[j]] = iu;
            }
        }
        self.bits.clear();
        self.bits.resize(PIDS_LEN, 0);
        self.vit.decode(&CODE_E2, &self.soft, &mut self.bits);
        scramble(&mut self.bits);
        sink.pids(&self.bits);
    }

    pub(super) fn frame_done(&mut self, ma3: bool, sink: &mut dyn L1Sink) {
        let mm = am_maps();
        let get =
            |mat: &[f32], words: usize, b: &AmBit| mat[b.elem as usize * words + b.bit as usize];
        let ml: Vec<f32> = mm.ml.iter().map(|b| get(&self.pl, 6, b)).collect();
        let mu: Vec<f32> = mm.mu.iter().map(|b| get(&self.pu, 6, b)).collect();
        self.ml_hist.push(ml);
        self.mu_hist.push(mu);
        if self.ml_hist.len() > 4 {
            self.ml_hist.remove(0);
            self.mu_hist.remove(0);
        }
        if ma3 {
            let eml: Vec<f32> = mm.ml.iter().map(|b| get(&self.tt6, 6, b)).collect();
            let emu: Vec<f32> = mm.mu.iter().map(|b| get(&self.ss6, 6, b)).collect();
            self.eml_hist.push(eml);
            self.emu_hist.push(emu);
            if self.eml_hist.len() > 4 {
                self.eml_hist.remove(0);
                self.emu_hist.remove(0);
            }
        } else {
            self.eml_hist.clear();
            self.emu_hist.clear();
        }
        if self.ml_hist.len() < 4 {
            return;
        }
        // the code words of this frame: B bits now, M bits from three frames ago
        let mut p1 = vec![0f32; 72000];
        {
            let ml_d = &self.ml_hist[0];
            let mu_d = &self.mu_hist[0];
            for i in 0..6000 {
                for j in 0..3 {
                    let k = i * 3 + j;
                    p1[i * 12 + BL_DELAY[j]] = get(&self.pl, 6, &mm.bl[k]);
                    p1[i * 12 + ML_DELAY[j]] = ml_d[k];
                    p1[i * 12 + BU_DELAY[j]] = get(&self.pu, 6, &mm.bu[k]);
                    p1[i * 12 + MU_DELAY[j]] = mu_d[k];
                }
            }
        }
        depuncture(&p1, &PUNCT_E1, 8 * P1_LEN_AM * 3, &mut self.cw);
        let (mut errs, mut cnt) = (0, 0);
        self.bits.clear();
        self.bits.resize(P1_LEN_AM, 0);
        for b in 0..8 {
            let sp = &self.cw[b * P1_LEN_AM * 3..(b + 1) * P1_LEN_AM * 3];
            self.vit.decode(&CODE_E1, sp, &mut self.bits);
            let (e, c) = reencode_errors(&CODE_E1, sp, &self.bits);
            errs += e;
            cnt += c;
            scramble(&mut self.bits);
            self.p1_frames += 1;
            if !sink.transfer(&self.bits, 0) {
                self.p1_bad += 1;
                self.bad_run += 1;
                if self.bad_run >= 8 {
                    self.state = 0;
                    self.bad_run = 0;
                    return;
                }
            } else {
                self.bad_run = 0;
            }
        }
        self.ber = if cnt > 0 {
            errs as f64 / cnt as f64
        } else {
            0.0
        };
        if self.rdbi == 0 && ma3 && self.eml_hist.len() == 4 {
            let mut p3 = vec![0f32; 72000];
            let eml_d = &self.eml_hist[0];
            let emu_d = &self.emu_hist[0];
            for i in 0..6000 {
                for j in 0..3 {
                    let k = i * 3 + j;
                    let bl = &mm.ml[k];
                    let bu = &mm.mu[k];
                    p3[i * 12 + BL_DELAY[j]] = self.tt6[bl.elem as usize * 6 + bl.bit as usize - 3];
                    p3[i * 12 + ML_DELAY[j]] = eml_d[k];
                    p3[i * 12 + BU_DELAY[j]] = self.ss6[bu.elem as usize * 6 + bu.bit as usize - 3];
                    p3[i * 12 + MU_DELAY[j]] = emu_d[k];
                }
            }
            depuncture(&p3, &PUNCT_E1, P3_LEN_MA3 * 3, &mut self.cw);
            self.bits.clear();
            self.bits.resize(P3_LEN_MA3, 0);
            self.vit.decode(&CODE_E1, &self.cw, &mut self.bits);
            scramble(&mut self.bits);
            sink.transfer(&self.bits, 1);
        } else if self.rdbi == 0 && !ma3 {
            let mut p3 = vec![0f32; 36000];
            for i in 0..6000 {
                for j in 0..2 {
                    p3[i * 6 + EL_DELAY[j]] = get(&self.tt, 2, &mm.el[i * 2 + j]);
                }
                for j in 0..4 {
                    p3[i * 6 + EU_DELAY[j]] = get(&self.ss, 4, &mm.eu[i * 4 + j]);
                }
            }
            depuncture(&p3, &PUNCT_E2, P3_LEN_MA1 * 3, &mut self.cw);
            self.bits.clear();
            self.bits.resize(P3_LEN_MA1, 0);
            self.vit.decode(&CODE_E2, &self.cw, &mut self.bits);
            scramble(&mut self.bits);
            sink.transfer(&self.bits, 1);
        }
    }
}

pub(super) fn depuncture(kept: &[f32], pat: &[u8], len: usize, cw: &mut Vec<f32>) {
    cw.clear();
    cw.resize(len, 0.0);
    let mut o = 0;
    for (i, c) in cw.iter_mut().enumerate() {
        if pat[i % pat.len()] != 0 {
            *c = kept.get(o).copied().unwrap_or(0.0);
            o += 1;
        }
    }
}

// ================================================================ modulators

/// FM modulator: output at 744187.5 Hz, the RF spectrum, digital part only.
pub struct FmTx {
    pub(super) x: Vec<C>,
    pub(super) shape: Vec<f32>,
    pub(super) ifft: Arc<dyn Fft<f32>>,
}

impl Default for FmTx {
    fn default() -> Self {
        Self::new()
    }
}
