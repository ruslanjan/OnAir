// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PSK31 multi-signal receiver (port of core/src/psk/psk_rx.cpp): every PSK signal of the window at once.
//!
//! The 12 kHz input goes to a 2048-point spectrum every 1024 samples (5.9 Hz bins), held with a fast attack and slow
//! release and smoothed over the signal's width; peaks `threshold` dB over the median get a decoder of their own,
//! one and a half signal widths apart. Each signal: mixed to 0 Hz, a triangular decimation to 1 kHz, the raised-cosine
//! matched filter (two symbols long), the symbol clock from the envelope (the per-phase average, then a Gardner
//! loop), the neighbour-symbol interference taken out, differential detection against an averaged phase reference
//! (BPSK) or the soft K = 5 Viterbi (QPSK), AFC from the residual phase step, a DCD from how clean the phase decisions
//! are, and the varicode. A new signal first gets the last 1.5 s of the band replayed so its first words are not lost.

use super::varicode::{Sym, VaricodeRx, Viterbi, qpsk_symbol};
use super::{Modulation, baud};
use crate::common::{FftPlan, clean, db, hann, keep_tail};
use onair_core::Complex32;
use std::f64::consts::PI;

pub const BASE: f64 = 12_000.0;
const N: usize = 2048;
const HOP: usize = 1024;
const BIN_HZ: f64 = BASE / N as f64;
const R: usize = 12;
const TRI: usize = 2 * R - 1;
const RATE1: f64 = BASE / R as f64;
const REPLAY_SEC: f64 = 1.5;
const REF_A: f32 = 0.25;
const SQL_A: f32 = 0.4;
const SQL_T: f32 = 0.2;
pub const MAX_SIGNALS: usize = 24;
pub const TEXT_MAX: usize = 2000;
const KEPT_MAX: usize = 2 * MAX_SIGNALS;

/// A signal, as reported.
#[derive(Debug, Clone, Default)]
pub struct SignalInfo {
    pub id: u32,
    pub offset_hz: f64,
    pub afc_hz: f64,
    pub snr_db: f32,
    pub quality: f32,
    pub dcd: bool,
    pub live: bool,
    pub chars: u64,
    pub text: String,
    pub calls: Vec<String>,
    pub channel: String,
}

struct Chan {
    id: u32,
    f: f64,
    f0: f64,
    manual: bool,
    rot: (f64, f64),
    step: (f64, f64),
    rot_count: u32,
    tri: [Complex32; 2 * TRI],
    tri_pos: usize,
    phase: usize,
    mf: Vec<Complex32>,
    mf_pos: usize,
    bins: Vec<f32>,
    ph: usize,
    idx: usize,
    since: usize,
    syms: usize,
    yh: Vec<Complex32>,
    yh_pos: usize,
    last_sym: Complex32,
    sym1: Complex32,
    sym2: Complex32,
    last_sym2: Complex32,
    pw: f32,
    gacc: f32,
    prev_y: Option<Complex32>,
    reference: Complex32,
    prev_sign: i32,
    q: f32,
    err_var: f32,
    err_shown: f32,
    err_hist: [f32; 32],
    err_pos: usize,
    dcd: bool,
    fast_pw: f32,
    dcd_pw: f32,
    vit: Viterbi,
    vrx: VaricodeRx,
    text: String,
    line: String,
    calls: Vec<String>,
    channel: String,
    last_active: f64,
    last_peak: f64,
    chars: u64,
    bad: u64,
}

impl Chan {
    fn set_freq(&mut self, hz: f64) {
        self.f = hz;
        let w = -2.0 * PI * hz / BASE;
        self.step = (w.cos(), w.sin());
    }
    fn snr_db(&self) -> f32 {
        (10.0 * (1.0 / self.err_shown.max(1e-4)).log10()).clamp(-5.0, 40.0)
    }
}

/// What the receiver produced.
#[derive(Debug, Default)]
pub struct Events {
    pub text: Vec<(String, String)>,
    /// Finished lines: (channel, offset Hz, snr, line).
    pub lines: Vec<(String, f64, f32, String)>,
}

pub struct PskSkimmer {
    mode: Modulation,
    sps: usize,
    h: Vec<f32>,
    lo_bin: isize,
    thr_db: f32,
    focus_req: Option<f64>,
    focus_id: Option<u32>,
    fft: FftPlan,
    win: Vec<f32>,
    fft_in: Vec<Complex32>,
    fbuf: Vec<Complex32>,
    held: Vec<f32>,
    sm: Vec<f32>,
    floor_lin: f32,
    frames: u32,
    tri_w: [f32; TRI],
    chans: Vec<Chan>,
    kept: Vec<SignalInfo>,
    next_id: u32,
    n_base: u64,
    hist: Vec<Complex32>,
    hist_pos: usize,
}

impl PskSkimmer {
    pub fn new(mode: Modulation, lo_hz: f64, hi_hz: f64) -> PskSkimmer {
        let mut tri_w = [0f32; TRI];
        for (j, w) in tri_w.iter_mut().enumerate() {
            *w = (R as f64 - (j as f64 - (R as f64 - 1.0)).abs()) as f32 / (R * R) as f32;
        }
        let lo_bin = (lo_hz / BIN_HZ).floor() as isize + 1;
        let hi_bin = (hi_hz / BIN_HZ).floor() as isize;
        let w = (hi_bin - lo_bin + 1).max(3) as usize;
        let mut s = PskSkimmer {
            mode,
            sps: 32,
            h: Vec::new(),
            lo_bin,
            thr_db: 5.0,
            focus_req: None,
            focus_id: None,
            fft: FftPlan::new(N),
            win: hann(N),
            fft_in: Vec::with_capacity(2 * N),
            fbuf: vec![Complex32::default(); N],
            held: vec![0.0; w],
            sm: vec![0.0; w],
            floor_lin: 0.0,
            frames: 0,
            tri_w,
            chans: Vec::new(),
            kept: Vec::new(),
            next_id: 1,
            n_base: 0,
            hist: vec![Complex32::default(); (REPLAY_SEC * BASE) as usize],
            hist_pos: 0,
        };
        s.setup_mode(mode);
        s
    }

    fn baud(&self) -> f64 {
        baud(self.mode)
    }

    pub fn setup_mode(&mut self, m: Modulation) {
        self.mode = m;
        self.sps = ((RATE1 / baud(m)).round() as usize).max(2);
        let l = 2 * self.sps;
        let mut h: Vec<f32> = (0..l)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / l as f64).cos()) as f32)
            .collect();
        let s: f32 = h.iter().sum();
        h.iter_mut().for_each(|v| *v /= s);
        self.h = h;
        while !self.chans.is_empty() {
            self.retire(0);
        }
        self.focus_id = None;
    }

    pub fn set_threshold(&mut self, db: f32) {
        self.thr_db = db.clamp(2.0, 30.0);
    }
    pub fn set_focus(&mut self, hz: f64) {
        self.focus_req = Some(hz);
    }
    pub fn focus_id(&self) -> Option<u32> {
        self.focus_id
    }
    pub fn floor_db(&self) -> f32 {
        db(self.floor_lin as f64) as f32
    }
    fn sec(&self) -> f64 {
        self.n_base as f64 / BASE
    }

    fn info(c: &Chan) -> SignalInfo {
        SignalInfo {
            id: c.id,
            offset_hz: c.f,
            afc_hz: c.f - c.f0,
            snr_db: c.snr_db(),
            quality: c.q.max(0.0),
            dcd: c.dcd,
            live: true,
            chars: c.chars,
            text: c.text.clone(),
            calls: c.calls.clone(),
            channel: c.channel.clone(),
        }
    }

    pub fn signals(&self) -> Vec<SignalInfo> {
        let mut v: Vec<SignalInfo> = self.chans.iter().map(Self::info).collect();
        v.extend(self.kept.iter().cloned());
        v.sort_by(|a, b| a.offset_hz.total_cmp(&b.offset_hz));
        v
    }

    fn retire(&mut self, i: usize) {
        let c = self.chans.remove(i);
        if c.chars == 0 {
            return;
        }
        let mut s = Self::info(&c);
        s.live = false;
        s.dcd = false;
        self.kept.push(s);
        if self.kept.len() > KEPT_MAX {
            self.kept.remove(0);
        }
    }

    fn find(&self, hz: f64, tol: f64) -> Option<usize> {
        let mut best = None;
        let mut bd = tol;
        for (i, c) in self.chans.iter().enumerate() {
            let d = (c.f - hz).abs();
            if d <= bd {
                bd = d;
                best = Some(i);
            }
        }
        best
    }

    fn add(&mut self, hz: f64, manual: bool) -> usize {
        let now = self.sec();
        let sps = self.sps;
        let mut c = Chan {
            id: self.next_id,
            f: hz,
            f0: hz,
            manual,
            rot: (1.0, 0.0),
            step: (1.0, 0.0),
            rot_count: 0,
            tri: [Complex32::default(); 2 * TRI],
            tri_pos: 0,
            phase: 0,
            mf: vec![Complex32::default(); 4 * sps],
            mf_pos: 0,
            bins: vec![0.0; sps],
            ph: 0,
            idx: 0,
            since: 0,
            syms: 0,
            yh: vec![Complex32::default(); sps],
            yh_pos: 0,
            last_sym: Complex32::default(),
            sym1: Complex32::default(),
            sym2: Complex32::default(),
            last_sym2: Complex32::default(),
            pw: 0.0,
            gacc: 0.0,
            prev_y: None,
            reference: Complex32::default(),
            prev_sign: 1,
            q: 0.2,
            err_var: 1.0,
            err_shown: 1.0,
            err_hist: [0.0; 32],
            err_pos: 0,
            dcd: false,
            fast_pw: 0.0,
            dcd_pw: 0.0,
            vit: Viterbi::default(),
            vrx: VaricodeRx::default(),
            text: String::new(),
            line: String::new(),
            calls: Vec::new(),
            channel: format!("PSK {:+.0} Hz", hz),
            last_active: now,
            last_peak: now,
            chars: 0,
            bad: 0,
        };
        self.next_id += 1;
        c.set_freq(hz);
        let tol = 1.4 * self.baud();
        if let Some(k) = self
            .kept
            .iter()
            .position(|k| (k.offset_hz - hz).abs() <= tol)
        {
            let k = self.kept.remove(k);
            c.id = k.id;
            c.text = k.text;
            c.calls = k.calls;
            c.chars = k.chars;
            c.channel = k.channel;
        }
        self.chans.push(c);
        self.chans.len() - 1
    }

    fn spectrum_frame(&mut self, ev: &mut Events) {
        for i in 0..N {
            self.fbuf[i] = self.fft_in[i] * self.win[i];
        }
        self.fft.run(&mut self.fbuf);
        let w = self.held.len();
        let scale = 4.0 / (N as f32 * N as f32);
        for i in 0..w {
            let k = (self.lo_bin + i as isize).rem_euclid(N as isize) as usize;
            let p = self.fbuf[k].norm_sqr() * scale;
            let h = &mut self.held[i];
            *h += if p > *h { 0.5 } else { 0.05 } * (p - *h);
            if !h.is_finite() {
                *h = 0.0;
            }
        }
        let mut srt = self.held.clone();
        srt.select_nth_unstable_by(w / 2, f32::total_cmp);
        self.floor_lin = srt[w / 2];
        self.frames += 1;
        if self.frames < 3 {
            return;
        }
        let baud = self.baud();
        let sw = ((0.6 * baud / BIN_HZ).round() as usize).max(1);
        for i in 0..w {
            let (a, b) = (i.saturating_sub(sw), (i + sw).min(w - 1));
            self.sm[i] = self.held[a..=b].iter().sum::<f32>() / (b - a + 1) as f32;
        }
        let thr = self.floor_lin * 10f32.powf(self.thr_db / 10.0);
        let now = self.sec();
        let sep = ((1.5 * baud / BIN_HZ).round() as usize).max(2);
        let span = (3.0 * baud / BIN_HZ) as usize;
        for i in 1..w - 1 {
            let v = self.sm[i];
            if v < thr || v <= 0.0 {
                continue;
            }
            let (a0, b0) = (i.saturating_sub(sep), (i + sep).min(w - 1));
            if (a0..=b0).any(|j| j != i && (self.sm[j] > v || (self.sm[j] == v && j < i))) {
                continue;
            }
            let (a, b, c) = (self.sm[i - 1] as f64, v as f64, self.sm[i + 1] as f64);
            let den = a - 2.0 * b + c;
            let d = if den < 0.0 {
                (0.5 * (a - c) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let hz = (self.lo_bin as f64 + i as f64 + d) * BIN_HZ;
            let (a1, b1) = (i.saturating_sub(span), (i + span).min(w - 1));
            let skirt = self.sm[a1..=b1].iter().any(|&x| x > 300.0 * v);
            if let Some(ci) = self.find(hz, 0.8 * baud) {
                let ch = &mut self.chans[ci];
                ch.last_peak = now;
                if !ch.manual && !ch.dcd {
                    let nf = ch.f + 0.1 * (hz - ch.f);
                    ch.set_freq(nf);
                    ch.f0 = ch.f;
                }
            } else if !skirt
                && self.find(hz, 1.4 * baud).is_none()
                && self.chans.len() < MAX_SIGNALS
            {
                let ci = self.add(hz, false);
                self.replay(ci, ev);
            }
        }
        let mut i = 0;
        while i < self.chans.len() {
            let c = &self.chans[i];
            if Some(c.id) != self.focus_id && now - c.last_active.max(c.last_peak) > 40.0 {
                self.retire(i);
            } else {
                i += 1;
            }
        }
        let half = 0.5 * baud;
        let mut i = 0;
        while i < self.chans.len() {
            let mut j = i + 1;
            let mut removed_i = false;
            while j < self.chans.len() {
                let close = (self.chans[i].f - self.chans[j].f).abs() < half;
                if close
                    && Some(self.chans[j].id) != self.focus_id
                    && self.chans[j].chars <= self.chans[i].chars
                {
                    self.chans.remove(j);
                } else if close
                    && Some(self.chans[i].id) != self.focus_id
                    && self.chans[i].chars < self.chans[j].chars
                {
                    self.chans.remove(i);
                    removed_i = true;
                    break;
                } else {
                    j += 1;
                }
            }
            if !removed_i {
                i += 1;
            }
        }
    }

    fn replay(&mut self, ci: usize, ev: &mut Events) {
        let n = self.hist.len();
        for k in 0..n {
            let v = self.hist[(self.hist_pos + k) % n];
            self.chan_sample(ci, v, ev);
        }
    }

    fn take_focus(&mut self) {
        let Some(hz) = self.focus_req.take() else {
            return;
        };
        let ci = match self.find(hz, 1.4 * self.baud()) {
            Some(i) => Some(i),
            None if self.chans.len() < MAX_SIGNALS + 4 => Some(self.add(hz, true)),
            None => None,
        };
        if let Some(i) = ci {
            self.focus_id = Some(self.chans[i].id);
        }
    }

    pub fn process(&mut self, x: &[Complex32], ev: &mut Events) {
        self.take_focus();
        for &v in x {
            let v = clean(v);
            self.fft_in.push(v);
            if self.fft_in.len() >= N {
                self.spectrum_frame(ev);
                self.fft_in.drain(..HOP);
            }
            self.n_base += 1;
            for ci in 0..self.chans.len() {
                self.chan_sample(ci, v, ev);
            }
            self.hist[self.hist_pos] = v;
            self.hist_pos = (self.hist_pos + 1) % self.hist.len();
        }
    }

    fn chan_sample(&mut self, ci: usize, v: Complex32, ev: &mut Events) {
        let tri_w = self.tri_w;
        let c = &mut self.chans[ci];
        let (vr, vi) = (v.re as f64, v.im as f64);
        let (rr, ri) = c.rot;
        let m = Complex32::new((vr * rr - vi * ri) as f32, (vr * ri + vi * rr) as f32);
        let (sr, si) = c.step;
        c.rot = (rr * sr - ri * si, rr * si + ri * sr);
        c.rot_count += 1;
        if c.rot_count >= 4096 {
            let a = (c.rot.0 * c.rot.0 + c.rot.1 * c.rot.1).sqrt().max(1e-9);
            c.rot = (c.rot.0 / a, c.rot.1 / a);
            c.rot_count = 0;
        }
        c.tri[c.tri_pos] = m;
        c.tri[c.tri_pos + TRI] = m;
        c.tri_pos = (c.tri_pos + 1) % TRI;
        c.phase += 1;
        if c.phase < R {
            return;
        }
        c.phase = 0;
        let mut d = Complex32::default();
        for j in 0..TRI {
            d += c.tri[c.tri_pos + j] * tri_w[j];
        }
        self.sample_1k(ci, d, ev);
    }

    fn sample_1k(&mut self, ci: usize, d: Complex32, ev: &mut Events) {
        let sps = self.sps;
        let l = self.h.len();
        let c = &mut self.chans[ci];
        c.mf[c.mf_pos] = d;
        c.mf[c.mf_pos + l] = d;
        c.mf_pos = (c.mf_pos + 1) % l;
        let mut y = Complex32::default();
        for j in 0..l {
            y += c.mf[c.mf_pos + j] * self.h[j];
        }
        let e = y.norm();
        let bn = &mut c.bins[c.ph];
        *bn += if c.syms < sps { 0.3 } else { 0.08 } * (e - *bn);
        c.yh[c.yh_pos] = y;
        c.yh_pos = (c.yh_pos + 1) % sps;
        c.since += 1;
        if c.ph == c.idx && c.since > sps / 2 {
            c.since = 0;
            let mid = c.yh[(c.yh_pos + 2 * sps - 1 - sps / 2) % sps];
            c.pw += 0.05 * (y.norm_sqr() - c.pw);
            let ge = ((c.last_sym - y) * mid.conj()).re / c.pw.max(1e-30);
            c.last_sym = y;
            // the matched filter leaves 1/6 of each neighbour in a symbol: take it out (one symbol late)
            c.sym2 = c.sym1;
            c.sym1 = y;
            let s = c.sym2 * (1.0 + 2.0 / 36.0) - (c.last_sym2 + y) * (1.0 / 6.0);
            c.last_sym2 = c.sym2;
            self.symbol(ci, s, ev);
            let c = &mut self.chans[ci];
            let mut best = 0;
            for k in 1..sps {
                if c.bins[k] > c.bins[best] {
                    best = k;
                }
            }
            if !c.dcd && c.syms < 3 * sps {
                c.idx = best;
                c.gacc = 0.0;
            } else if ge.is_finite() {
                c.gacc += ge;
                if c.gacc > 2.0 {
                    c.idx = (c.idx + 1) % sps;
                    c.gacc = 0.0;
                } else if c.gacc < -2.0 {
                    c.idx = (c.idx + sps - 1) % sps;
                    c.gacc = 0.0;
                }
            } else {
                c.gacc = 0.0;
            }
            c.syms += 1;
        }
        let c = &mut self.chans[ci];
        c.ph = (c.ph + 1) % sps;
    }

    fn symbol(&mut self, ci: usize, y: Complex32, ev: &mut Events) {
        let baud = self.baud();
        let qp = self.mode.qpsk();
        let now = self.sec();
        let c = &mut self.chans[ci];
        let Some(prev) = c.prev_y.replace(y) else {
            return;
        };
        let d = y * prev.conj();
        if d.norm() < 1e-20 || !d.re.is_finite() || !d.im.is_finite() {
            return;
        }
        let a = (d.im as f64).atan2(d.re as f64);
        let order = if qp { 4.0 } else { 2.0 };
        let err = {
            let x = a * order;
            x.sin().atan2(x.cos()) / order
        };
        let en = err / (PI / order);
        c.q += 0.1 * ((1.0 - 3.0 * en * en) as f32 - c.q);
        c.err_var += 0.05 * ((err * err) as f32 - c.err_var);
        let old = c.err_hist[c.err_pos];
        c.err_hist[c.err_pos] = c.err_var;
        c.err_pos = (c.err_pos + 1) & 31;
        if c.chars == 0 {
            c.err_shown = c.err_var;
        } else if c.dcd && old > 0.0 {
            c.err_shown = old;
        }
        let yp = y.norm_sqr();
        c.fast_pw += SQL_A * (yp - c.fast_pw);
        if c.dcd {
            c.dcd_pw += 0.02 * (yp - c.dcd_pw);
        } else {
            c.dcd_pw = c.fast_pw;
        }
        let gone = c.dcd && c.fast_pw < SQL_T * c.dcd_pw;
        if !c.dcd && c.q > 0.5 {
            c.dcd = true;
        } else if c.dcd && (c.q < 0.25 || gone) {
            c.dcd = false;
            c.q = c.q.min(0.2);
            c.vrx.reset();
            if !c.line.is_empty() {
                let l = std::mem::take(&mut c.line);
                ev.lines.push((c.channel.clone(), c.f, c.snr_db(), l));
            }
        }
        // AFC: the remaining phase step per symbol is the frequency error
        let ferr = err * baud / (2.0 * PI);
        let gain = if c.dcd { 0.04 } else { 0.1 } * (62.5 / baud).min(1.0);
        if (!c.manual || c.dcd) && c.q > 0.2 {
            let mut nf = c.f + gain * ferr;
            if (nf - c.f0).abs() > 2.0 * baud {
                nf = c.f0;
            }
            c.set_freq(nf);
        }
        let mut out: [Sym; 1] = [Sym::None];
        if qp {
            let mut b1 = [-2f32; 2];
            let mut b0 = [-2f32; 2];
            for k in 0..4u32 {
                let cq = (a - k as f64 * PI / 2.0).cos() as f32;
                let sym = qpsk_symbol(k);
                let (i0, i1) = ((sym & 1) as usize, ((sym >> 1) & 1) as usize);
                b0[i0] = b0[i0].max(cq);
                b1[i1] = b1[i1].max(cq);
            }
            if let Some(bit) = c.vit.decode(b0[1] - b0[0], b1[1] - b1[0])
                && c.dcd
            {
                out[0] = c.vrx.bit(bit);
            }
        } else {
            // decision against a phase reference averaged over the last symbols: about 1 dB better than plain
            // differential detection; a reversal is still a change of the decision
            if c.reference.norm_sqr() <= 0.0 || !c.reference.re.is_finite() {
                c.reference = y;
            }
            let sg = if (y * c.reference.conj()).re >= 0.0 {
                1
            } else {
                -1
            };
            let bit = (sg == c.prev_sign) as u8;
            c.prev_sign = sg;
            c.reference = c.reference * (1.0 - REF_A) + y * (sg as f32 * REF_A);
            if c.dcd {
                out[0] = c.vrx.bit(bit);
            }
        }
        match out[0] {
            Sym::None => {}
            Sym::Bad => c.bad += 1,
            Sym::Char(ch) => put_char(c, ch, now, ev),
        }
        if !c.line.is_empty() && now - c.last_active > 5.0 {
            let l = std::mem::take(&mut c.line);
            ev.lines.push((c.channel.clone(), c.f, c.snr_db(), l));
        }
    }
}

fn put_char(c: &mut Chan, ch: u8, now: f64, ev: &mut Events) {
    c.chars += 1;
    c.last_active = now;
    let s = match ch {
        b'\r' | b'\n' => {
            if !c.line.is_empty() {
                let l = std::mem::take(&mut c.line);
                ev.lines.push((c.channel.clone(), c.f, c.snr_db(), l));
            }
            if c.text.ends_with('\n') || c.text.is_empty() {
                return;
            }
            '\n'
        }
        b'\t' => ' ',
        32..=126 => ch as char,
        _ => return,
    };
    c.text.push(s);
    keep_tail(&mut c.text, TEXT_MAX);
    if s != '\n' {
        c.line.push(s);
        if c.line.len() > 200 {
            let l = std::mem::take(&mut c.line);
            ev.lines.push((c.channel.clone(), c.f, c.snr_db(), l));
        }
    }
    match ev.text.last_mut() {
        Some((k, t)) if *k == c.channel => t.push(s),
        _ => ev.text.push((c.channel.clone(), s.to_string())),
    }
    if s == ' ' || s == '\n' {
        let flat = c.text.replace('\n', " ");
        for k in crate::cw::morse::callsigns(&flat) {
            if !c.calls.contains(&k) {
                c.calls.push(k);
                if c.calls.len() > 16 {
                    c.calls.remove(0);
                }
            }
        }
    }
}
