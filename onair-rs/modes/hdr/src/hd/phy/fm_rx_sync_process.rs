// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The acquisition, synchronisation and deinterleaving are adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors,
// https://github.com/theori-io/nrsc5): src/acquire.c (cyclic prefix correlation, filter taps, AM carrier tracking), src/sync.c (Costas
// loops on the reference subcarriers, integer offset search, block sync, channel estimate, MER, AM training symbols) and src/decode.c
// (interleavers). The soft demapping and the modulators are OnAir's own. Port of `core/src/hdr/hdr_phy.cpp`.

use super::*;

impl FmRx {
    pub(super) fn sync_process(&mut self, sink: &mut dyn L1Sink) {
        let ppb = match compat(self.psmi) {
            2 => 11,
            3 => 12,
            5 | 6 | 11 => 14,
            _ => 10,
        };
        let mut i = 0;
        while i < ppb * PW + 1 {
            self.adjust_ref(LB_START + i, 0);
            self.adjust_ref(UB_END - i, 0);
            i += PW;
        }
        if self.state == 1 {
            let mut good = 0;
            let mut seen_bc = [0; 16];
            let mut seen_psmi = [0; 64];
            for i in 0..=ppb {
                for r in [LB_START + i * PW, UB_END - i * PW] {
                    if let Some((b, p)) = self.decode_ref(r, (MIDDLE_REF - i) & 3) {
                        good += 1;
                        seen_bc[b] += 1;
                        seen_psmi[p] += 1;
                    }
                }
            }
            if good >= 4 {
                let mb = (0..16).rfind(|&b| seen_bc[b] > good / 2);
                let mp = (0..64).rfind(|&p| seen_psmi[p] > good / 2);
                if let (Some(mb), Some(mp)) = (mb, mp) {
                    self.bc = mb;
                    self.psmi = mp as i32;
                    self.state = 2;
                    self.syncs += 1;
                    self.started = false;
                    self.bad_run = 0;
                    let fl = if compat(self.psmi) == 2 {
                        P3_LEN_MP2
                    } else {
                        P3_LEN_MP3
                    };
                    for x in &mut self.px {
                        x.dei.reset(fl);
                        x.started = false;
                    }
                    sink.block_sync();
                }
            } else if self.cfo_wait == 0 {
                self.detect_cfo();
            } else {
                self.cfo_wait -= 1;
            }
        }
        if self.state != 2 {
            return;
        }
        // channel estimate between the references, sample clock and frequency tracking
        let (mut se, mut ang, mut sxy, mut sx2) = (0f32, 0f32, 0f32, 0f32);
        let mut i = 0;
        while i < ppb * PW {
            self.adjust_data(LB_START + i, LB_START + i + PW);
            self.adjust_data(UB_END - i - PW, UB_END - i);
            se += phase_diff(
                self.ph[Self::si(LB_START + i, 0)],
                self.ph[Self::si(LB_START + i + PW, 0)],
            );
            se += phase_diff(
                self.ph[Self::si(UB_END - i - PW, 0)],
                self.ph[Self::si(UB_END - i, 0)],
            );
            i += PW;
        }
        se = se / (ppb * 2) as f32 * FFT_FM as f32 / PW as f32 / (2.0 * PI);
        let mut i = 0;
        while i < ppb * PW + 1 {
            for k in [LB_START + i, UB_END - i] {
                let x = k as f32 - (FFT_FM / 2) as f32;
                let y = self.c_freq[k];
                ang += y;
                sxy += x * y;
                sx2 += x * x;
            }
            i += PW;
        }
        se -= (sxy / sx2) * FFT_FM as f32 / (2.0 * PI) * BLK as f32;
        self.samperr = if se.is_finite() {
            (se.round() as i32).clamp(-(SYM_FM as i32) / 2, SYM_FM as i32 / 2)
        } else {
            0
        };
        ang /= ((ppb + 1) * 2) as f32;
        if !ang.is_finite() {
            ang = 0.0;
        }
        self.angle = ang;
        let mut i = 0;
        while i < ppb * PW + 1 {
            self.c_freq[LB_START + i] -= ang;
            self.c_freq[UB_END - i] -= ang;
            i += PW;
        }
        // modulation error of the primary main data subcarriers
        let hard = |c: C| {
            C::new(
                if c.re >= 0.0 { 1.0 } else { -1.0 },
                if c.im >= 0.0 { 1.0 } else { -1.0 },
            )
        };
        let (mut e_l, mut e_u) = (0f32, 0f32);
        for n in 0..BLK {
            let mut i = 0;
            while i < PM_PART * PW {
                for j in 1..PW {
                    let c = self.sb[Self::si(LB_START + i + j, n)];
                    e_l += (hard(c) - c).norm_sqr();
                    let c = self.sb[Self::si(UB_END - i - PW + j, n)];
                    e_u += (hard(c) - c).norm_sqr();
                }
                i += PW;
            }
        }
        self.err_l += e_l;
        self.err_u += e_u;
        let sig_blk = 2.0 * BLK as f32 * PM_PART as f32 * 18.0;
        self.mer_cnt += 1;
        if self.mer_cnt == 4 {
            self.mer_l = 10.0 * (sig_blk * 4.0 / self.err_l.max(1e-9)).log10();
            self.mer_u = 10.0 * (sig_blk * 4.0 / self.err_u.max(1e-9)).log10();
            self.mer_cnt = 0;
            self.err_l = 0.0;
            self.err_u = 0.0;
        }
        let mult = |e: f32| {
            let m = sig_blk / e.max(1e-9) * 10.0;
            if m.is_finite() {
                m.clamp(1.0, 127.0)
            } else {
                1.0
            }
        };
        let mult_l = mult(e_l);
        let mult_u = mult(e_u);
        let bc = self.bc;
        let mut o = bc * PM_BLOCK;
        for n in 0..BLK {
            let mut i = LB_START;
            while i < LB_START + PM_PART * PW {
                for j in 1..PW {
                    let c = self.sb[Self::si(i + j, n)];
                    self.pm[o] = clamp1(c.re) * mult_l;
                    self.pm[o + 1] = clamp1(c.im) * mult_l;
                    o += 2;
                }
                i += PW;
            }
            let mut i = UB_END - PM_PART * PW;
            while i < UB_END {
                for j in 1..PW {
                    let c = self.sb[Self::si(i + j, n)];
                    self.pm[o] = clamp1(c.re) * mult_u;
                    self.pm[o + 1] = clamp1(c.im) * mult_u;
                    o += 2;
                }
                i += PW;
            }
        }
        self.constel.clear();
        for n in (0..BLK).step_by(8) {
            let mut i = 0;
            while i < PM_PART * PW {
                let mut j = 1;
                while j < PW {
                    self.constel.push(self.sb[Self::si(LB_START + i + j, n)]);
                    self.constel
                        .push(self.sb[Self::si(UB_END - PM_PART * PW + i + j, n)]);
                    j += 3;
                }
                i += PW;
            }
        }
        // the extended partitions (MP2: one per side, MP3: two, MP11: four in two channels)
        let cm = compat(self.psmi);
        if cm == 2 || cm == 3 || cm == 11 {
            let np = if cm == 2 { 1 } else { 2 };
            let chans = if cm == 11 { 2 } else { 1 };
            for ch in 0..chans {
                let mut xb = std::mem::take(&mut self.px[ch].blk);
                xb.clear();
                let first = PM_PART + ch * 2;
                for n in 0..BLK {
                    for p in first..first + np {
                        for j in 1..PW {
                            let c = self.sb[Self::si(LB_START + p * PW + j, n)];
                            xb.push(clamp1(c.re) * mult_l);
                            xb.push(clamp1(c.im) * mult_l);
                        }
                    }
                    for p in (first..first + np).rev() {
                        for j in 1..PW {
                            let c = self.sb[Self::si(UB_END - (p + 1) * PW + j, n)];
                            xb.push(clamp1(c.re) * mult_u);
                            xb.push(clamp1(c.im) * mult_u);
                        }
                    }
                }
                self.px[ch].blk = xb;
                self.decode_px(ch, if cm == 2 { P3_LEN_MP2 } else { P3_LEN_MP3 }, sink);
            }
        }
        self.last_bc = bc as i32;
        self.decode_pids(sink);
        if bc == 0 {
            self.started = true;
        }
        if self.started && bc == 15 {
            self.decode_p1(sink);
        }
        if self.state == 2 {
            self.bc = (self.bc + 1) % 16;
        }
    }

    pub(super) fn decode_px(&mut self, ch: usize, frame_len: usize, sink: &mut dyn L1Sink) {
        let bc = self.bc;
        let x = &mut self.px[ch];
        if x.dei.frame_len() != frame_len {
            x.dei.reset(frame_len);
            x.started = false;
        }
        if bc.is_multiple_of(2) {
            x.started = true;
        }
        if !x.started {
            return;
        }
        x.buf.resize(frame_len * 2, 0.0);
        let off = frame_len * (bc % 2);
        let n = x.blk.len().min(frame_len);
        x.buf[off..off + n].copy_from_slice(&x.blk[..n]);
        if bc.is_multiple_of(2) {
            return;
        }
        if !x.dei.push(&x.buf, &mut self.soft) {
            return;
        }
        self.bits.clear();
        self.bits.resize(frame_len, 0);
        self.vit.decode(&CODE_FM, &self.soft, &mut self.bits);
        scramble(&mut self.bits);
        sink.transfer(&self.bits, 1 + ch);
    }

    pub(super) fn decode_pids(&mut self, sink: &mut dyn L1Sink) {
        let pos = fm_pids_pos();
        let blk = &self.pm[self.bc * PM_BLOCK..(self.bc + 1) * PM_BLOCK];
        self.soft.clear();
        self.soft.resize(PIDS_LEN * 3, 0.0);
        let mut out = 0;
        for &p in pos.iter().take(PIDS_ENC_FM) {
            self.soft[out] = blk[p as usize];
            out += 1;
            if out % 6 == 5 {
                self.soft[out] = 0.0;
                out += 1;
            }
        }
        self.bits.clear();
        self.bits.resize(PIDS_LEN, 0);
        self.vit.decode(&CODE_FM, &self.soft, &mut self.bits);
        scramble(&mut self.bits);
        sink.pids(&self.bits);
    }

    pub(super) fn decode_p1(&mut self, sink: &mut dyn L1Sink) {
        let pos = fm_p1_pos();
        self.soft.clear();
        self.soft.resize(P1_LEN_FM * 3, 0.0);
        let mut out = 0;
        for &p in pos {
            self.soft[out] = self.pm[p as usize];
            out += 1;
            if out % 6 == 5 {
                self.soft[out] = 0.0;
                out += 1;
            }
        }
        self.bits.clear();
        self.bits.resize(P1_LEN_FM, 0);
        self.vit.decode(&CODE_FM, &self.soft, &mut self.bits);
        let (e, cnt) = reencode_errors(&CODE_FM, &self.soft, &self.bits);
        self.ber = if cnt > 0 { e as f64 / cnt as f64 } else { 0.0 };
        scramble(&mut self.bits);
        self.p1_frames += 1;
        if !sink.transfer(&self.bits, 0) {
            self.p1_bad += 1;
            self.bad_run += 1;
            if self.bad_run >= 2 {
                self.state = 0;
                self.bad_run = 0;
            }
        } else {
            self.bad_run = 0;
        }
    }
}

// ================================================================ AM receiver

pub(super) const CENTER_AM: usize = FFT_AM / 2;
pub(super) const REF_AM: usize = 1;
pub(super) const PIDS_INNER: usize = 27;
pub(super) const PIDS_OUTER: usize = 53;
pub(super) const INNER_START: usize = 2;
pub(super) const MIDDLE_START: usize = 28;
pub(super) const OUTER_START: usize = 57;
pub(super) const MAX_AM: usize = 81;

pub(super) fn taps_ma3() -> Vec<C> {
    let mut v = vec![C::new(-1.0 / 31.0, 0.0); 32];
    v[31] = C::new(0.0, 0.0);
    v[FILTER_DELAY] += C::new(1.0, 0.0);
    v
}

pub struct AmRx {
    pub(super) taps: Vec<f32>,
    pub(super) taps_hyb: Vec<C>,
    pub(super) taps_ma3: Vec<C>,
    pub(super) inp: Vec<C>,
    pub(super) idx: usize,
    pub(super) shape: Vec<f32>,
    pub(super) cps: CpSearch,
    pub(super) prev_angle: f32,
    pub(super) phase: Complex64,
    pub(super) keep_extra: usize,
    pub(super) cfo: i32,
    pub(super) state: i32,
    pub(super) fft: Arc<dyn Fft<f32>>,
    pub(super) fft_buf: Vec<C>,
    pub(super) sb: Vec<C>,
    pub(super) sidx: usize,
    pub(super) psmi: i32,
    pub(super) bc: usize,
    pub(super) rdbi: u8,
    pub(super) cfo_wait: i32,
    pub(super) history: u32,
    pub(super) wide_cp: bool,
    pub(super) cp_blocks: i32,
    pub(super) ang_f: [f32; 2],
    pub(super) valid_age: i32,
    pub(super) pn_corr: Vec<C>,
    pub(super) pn_lp: Vec<C>,
    pub(super) pn_ph: Vec<f32>,
    pub(super) dr_cum: f64,
    pub(super) dr_e0: f64,
    pub(super) ppm_out: f64,
    pub(super) dr_blocks: i32,
    pub(super) dr_have: bool,
    pub(super) ppm_new: bool,
    pub(super) samperr: i32,
    pub(super) slope: f32,
    pub(super) constel: Vec<C>,
    pub(super) pl: Vec<f32>,
    pub(super) pu: Vec<f32>,
    pub(super) ss: Vec<f32>,
    pub(super) tt: Vec<f32>,
    pub(super) ss6: Vec<f32>,
    pub(super) tt6: Vec<f32>,
    pub(super) ml_hist: Vec<Vec<f32>>,
    pub(super) mu_hist: Vec<Vec<f32>>,
    pub(super) eml_hist: Vec<Vec<f32>>,
    pub(super) emu_hist: Vec<Vec<f32>>,
    pub(super) vit: Viterbi,
    pub(super) soft: Vec<f32>,
    pub(super) cw: Vec<f32>,
    pub(super) bits: Vec<u8>,
    pub(super) ber: f64,
    pub(super) mer: f32,
    pub(super) mer_acc: f32,
    pub(super) mer_n: i32,
    pub(super) syncs: u64,
    pub(super) p1_frames: u64,
    pub(super) p1_bad: u64,
    pub(super) bad_run: i32,
    pub(super) last_bc: i32,
    pub(super) ring: Vec<C>,
    pub(super) rpos: usize,
    pub(super) dphase: usize,
}

impl Default for AmRx {
    fn default() -> Self {
        Self::new()
    }
}
