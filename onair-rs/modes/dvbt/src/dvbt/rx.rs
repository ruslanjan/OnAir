// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T demodulator, after `core/src/dvbt/dvbt_rx.cpp`: blind FFT size and guard interval detection from the cyclic
//! prefix, fractional and integer carrier offset, symbol timing (a PI loop on the cyclic-prefix correlation peak),
//! TPS (differential BPSK, sync word, BCH), the common phase and the sub-sample timing from the continual pilots,
//! channel estimation from the scattered pilots (linear in time over four symbols, windowed sinc in frequency) and
//! the channel decoder of `fec`. Samples at the OFDM rate in, transport packets out.

use super::core::*;
use super::fec::{FecDecoder, FecOut};
use crate::fft::Fft;
use crate::ofdm::{GridInterp, corr, energy, rotate, wrap_half};
use onair_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::PI;

/// Direction of the window-step correction.
const WIN_SIGN: f64 = -1.0;

/// What the receiver has found.
#[derive(Clone, Debug, Default)]
pub struct DvbtStatus {
    /// 0 searching, 1 a cyclic prefix found, 2 TPS decoded, 3 transport stream flowing.
    pub level: u8,
    pub params: Option<Params>,
    pub snr_db: f32,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub packets: u64,
    pub rs_failed: u64,
    pub rs_corrected: u64,
    pub cell_id: Option<u16>,
}

struct Held {
    y: Vec<Complex32>,
    abs: u64,
    sym: usize,
    frame: usize,
}

/// Pilot observations of one grid carrier (every third carrier): (absolute symbol, value), newest last.
#[derive(Clone, Default)]
struct GridHist {
    obs: VecDeque<(u64, Complex32)>,
}

pub struct DvbtDemod {
    fs: f64,
    buf: Vec<Complex32>,
    base: i64,
    acq_next: i64,
    // geometry
    state: u8,
    mode: u8,
    gi: u8,
    n: usize,
    g: usize,
    k: usize,
    kc: usize,
    back: usize,
    sym_start: f64,
    timing_acc: f64,
    timing_drift: f64,
    prev_win: Option<i64>,
    win_shift: i64,
    /// Whole-sample steps of the FFT window since the lock, taken out of the carriers as a phase slope.
    win_cum: i64,
    eps: f64,
    phase_acc: f64,
    rho_avg: f64,
    low_run: usize,
    int_shift: i64,
    int_range: i64,
    int_locked: bool,
    int_score: Vec<f64>,
    int_syms: usize,
    prev_raw: Vec<Complex32>,
    agree: (u8, u8, usize),
    abs_sym: u64,
    fft: Option<Fft>,
    fbuf: Vec<Complex32>,
    y: Vec<Complex32>,
    // TPS
    tps_bits: Vec<i8>,
    tps_base: u64,
    prev_tps: Vec<Complex32>,
    prev_cp: Vec<Complex32>,
    prev_valid: bool,
    tps_ok: bool,
    prm: Params,
    frame_start: u64,
    frame_ref_abs: u64,
    frame_ref_idx: usize,
    tps_fail: usize,
    cell_hi: Option<u8>,
    cell_id: Option<u16>,
    // channel
    cum_a: f64,
    prev_cp_eq: Vec<Complex32>,
    grid: Vec<GridHist>,
    held: VecDeque<Held>,
    interp: GridInterp,
    h: Vec<Complex32>,
    grid_now: Vec<Complex32>,
    sigma2: f64,
    sig_pow: f64,
    snr_db: f32,
    roles: Vec<u8>,
    cells: Vec<Complex32>,
    n0: Vec<f32>,
    pub fec: FecDecoder,
    lp: bool,
}

impl DvbtDemod {
    /// `fs`: the OFDM sample rate (64/7 MHz for 8 MHz channels).
    pub fn new(fs: f64) -> Self {
        DvbtDemod {
            fs,
            buf: Vec::new(),
            base: 0,
            acq_next: 0,
            state: 0,
            mode: 0,
            gi: 0,
            n: 0,
            g: 0,
            k: 0,
            kc: 0,
            back: 0,
            sym_start: 0.0,
            timing_acc: 0.0,
            timing_drift: 0.0,
            prev_win: None,
            win_shift: 0,
            win_cum: 0,
            eps: 0.0,
            phase_acc: 0.0,
            rho_avg: 0.0,
            low_run: 0,
            int_shift: 0,
            int_range: 20,
            int_locked: false,
            int_score: Vec::new(),
            int_syms: 0,
            prev_raw: Vec::new(),
            agree: (9, 9, 0),
            abs_sym: 0,
            fft: None,
            fbuf: Vec::new(),
            y: Vec::new(),
            tps_bits: Vec::new(),
            tps_base: 0,
            prev_tps: Vec::new(),
            prev_cp: Vec::new(),
            prev_valid: false,
            tps_ok: false,
            prm: Params::default(),
            frame_start: 0,
            frame_ref_abs: 0,
            frame_ref_idx: 0,
            tps_fail: 0,
            cell_hi: None,
            cell_id: None,
            cum_a: 0.0,
            prev_cp_eq: Vec::new(),
            grid: Vec::new(),
            held: VecDeque::new(),
            interp: GridInterp::default(),
            h: Vec::new(),
            grid_now: Vec::new(),
            sigma2: 0.05,
            sig_pow: 1.0,
            snr_db: 0.0,
            roles: Vec::new(),
            cells: Vec::new(),
            n0: Vec::new(),
            fec: FecDecoder::new(),
            lp: false,
        }
    }

    pub fn reset(&mut self) {
        let fs = self.fs;
        let lp = self.lp;
        *self = DvbtDemod::new(fs);
        self.lp = lp;
        self.fec.set_low_priority(lp);
    }

    /// Hierarchical: decode the low-priority stream.
    pub fn set_low_priority(&mut self, lp: bool) {
        self.lp = lp;
        self.fec.set_low_priority(lp);
    }

    pub fn status(&self) -> DvbtStatus {
        let st = self.fec.stats();
        let level = if self.state == 0 {
            0
        } else if !self.tps_ok {
            1
        } else if st.rs_clean + st.rs_corrected > 0 && st.sync_locked {
            3
        } else {
            2
        };
        let bin = if self.n > 0 {
            self.fs / self.n as f64
        } else {
            0.0
        };
        DvbtStatus {
            level,
            params: if self.tps_ok { Some(self.prm) } else { None },
            snr_db: self.snr_db,
            cfo_hz: (self.int_shift as f64 + self.eps) * bin,
            clock_ppm: if self.n > 0 {
                self.timing_drift / (self.n + self.g) as f64 * 1e6
            } else {
                0.0
            },
            packets: st.rs_clean + st.rs_corrected,
            rs_failed: st.rs_failed,
            rs_corrected: st.rs_corrected,
            cell_id: self.cell_id,
        }
    }

    /// True once TPS has been decoded (the signal is DVB-T).
    pub fn locked(&self) -> bool {
        self.tps_ok
    }

    fn end(&self) -> i64 {
        self.base + self.buf.len() as i64
    }

    /// Samples in; decoded packets and loss marks go to `out`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<FecOut>) {
        self.buf.extend_from_slice(x);
        loop {
            if self.state == 0 {
                if self.end() >= self.acq_next && !self.acquire() {
                    self.acq_next = self.end() + 32768;
                }
                if self.state == 0 {
                    // keep what the search needs
                    let keep = 120_000usize;
                    if self.buf.len() > keep + 65536 {
                        let cut = self.buf.len() - keep;
                        self.buf.drain(..cut);
                        self.base += cut as i64;
                    }
                    break;
                }
            }
            if !self.step() {
                break;
            }
        }
        out.append(&mut self.fec.out);
        if self.state != 0 {
            let keep_from = self.sym_start as i64 - 2 * (self.n + self.g) as i64 - 64;
            let cut = keep_from - self.base;
            if cut > 65536 {
                let cut = (cut as usize).min(self.buf.len());
                self.buf.drain(..cut);
                self.base += cut as i64;
            }
        }
        // a runaway buffer (nothing consumed) never grows past a bound
        if self.buf.len() > 4_000_000 {
            self.reset();
        }
    }

    // ------------------------------------------------------------------ acquisition
    fn acquire(&mut self) -> bool {
        let mut best: Option<(f64, u8, u8, i64, (f64, f64))> = None;
        let avail = self.buf.len();
        for m in [MODE_2K, MODE_8K, MODE_4K] {
            let n = fft_n(m);
            let need = 6 * (n + n / 4) + n + n / 4;
            if avail < need {
                continue;
            }
            let b = avail.min(8 * (n + n / 4) + n);
            let dn = b - n;
            let start = avail - b;
            let x = &self.buf[start..];
            let mut cum_r = vec![0f64; dn + 1];
            let mut cum_i = vec![0f64; dn + 1];
            let mut en = vec![0f64; dn + 1];
            let (mut ar, mut ai, mut ea) = (0f64, 0f64, 0f64);
            for i in 0..dn {
                let a = x[i];
                let c = x[i + n];
                ar += (a.re * c.re + a.im * c.im) as f64;
                ai += (a.im * c.re - a.re * c.im) as f64;
                ea += 0.5 * (a.norm_sqr() + c.norm_sqr()) as f64;
                cum_r[i + 1] = ar;
                cum_i[i + 1] = ai;
                en[i + 1] = ea;
            }
            for gi in 0..4u8 {
                let gl = guard_samples(m, gi);
                let p = n + gl;
                if dn < gl + 3 * p {
                    continue;
                }
                let d = dn - gl;
                let mut f = vec![0f64; p];
                let mut cnt = vec![0u32; p];
                for di in 0..d {
                    let cr = cum_r[di + gl] - cum_r[di];
                    let ci = cum_i[di + gl] - cum_i[di];
                    let e = en[di + gl] - en[di];
                    let r = if e > 1e-12 {
                        (cr * cr + ci * ci).sqrt() / e
                    } else {
                        0.0
                    };
                    f[di % p] += r;
                    cnt[di % p] += 1;
                }
                let mut mx = 0.0;
                let mut arg = 0;
                for i in 0..p {
                    if cnt[i] > 0 {
                        f[i] /= cnt[i] as f64;
                    }
                    if f[i] > mx {
                        mx = f[i];
                        arg = i;
                    }
                }
                let mut med = f.clone();
                let mid = p / 2;
                med.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
                let floor = med[mid];
                let ratio = if floor > 0.0 { mx / floor } else { 0.0 };
                let score = mx * ratio.min(12.0) / 12.0;
                if mx > 0.12 && ratio > 3.0 && best.is_none_or(|b| score > b.0) {
                    let (mut sr, mut si) = (0.0, 0.0);
                    let mut di = arg;
                    while di < d {
                        sr += cum_r[di + gl] - cum_r[di];
                        si += cum_i[di + gl] - cum_i[di];
                        di += p;
                    }
                    best = Some((
                        score,
                        m,
                        gi,
                        self.base + start as i64 + arg as i64,
                        (sr, si),
                    ));
                }
            }
        }
        let Some((_, m, gi, pos, c)) = best else {
            self.agree.2 = 0;
            return false;
        };
        if (m, gi) == (self.agree.0, self.agree.1) {
            self.agree.2 += 1;
        } else {
            self.agree = (m, gi, 1);
        }
        if self.agree.2 < 2 {
            return false;
        }
        self.mode = m;
        self.gi = gi;
        self.n = fft_n(m);
        self.g = guard_samples(m, gi);
        self.k = carriers_k(m);
        self.kc = (self.k - 1) / 2;
        let p = (self.n + self.g) as i64;
        let mut s = pos;
        while s < self.end() - 6 * p {
            s += p;
        }
        while s - p >= self.base + 16 {
            s -= p;
        }
        self.sym_start = s as f64;
        self.timing_acc = 0.0;
        self.timing_drift = 0.0;
        self.rho_avg = 0.0;
        self.low_run = 0;
        self.eps = -c.1.atan2(c.0) / (2.0 * PI);
        self.phase_acc = 0.0;
        self.back = (self.g / 4).min(24);
        self.fft = Some(Fft::new(self.n));
        self.fbuf = vec![Complex32::new(0.0, 0.0); self.n];
        self.int_range = 20.max((55e3 / (self.fs / self.n as f64)).ceil() as i64);
        self.int_score = vec![0.0; (2 * self.int_range + 1) as usize];
        self.int_syms = 0;
        self.int_locked = false;
        self.int_shift = 0;
        self.tps_bits.clear();
        self.tps_base = 0;
        self.prev_valid = false;
        self.prev_win = None;
        self.tps_ok = false;
        self.abs_sym = 0;
        self.held.clear();
        self.grid = vec![GridHist::default(); self.k.div_ceil(3)];
        self.cum_a = 0.0;
        self.win_cum = 0;
        self.prev_cp_eq.clear();
        self.fec.reset();
        self.state = 1;
        true
    }

    fn at(&self, i: i64) -> &[Complex32] {
        let k = (i - self.base).max(0) as usize;
        &self.buf[k.min(self.buf.len())..]
    }

    // ------------------------------------------------------------------ one symbol
    fn cp_track(&self, s: i64) -> (f64, f64, f64) {
        let (n, g) = (self.n, self.g);
        let x = self.at(s - 6);
        if x.len() < 12 + g + n + 1 {
            return (0.0, 0.0, 0.0);
        }
        let (mut cr, mut ci) = corr(&x[..g], &x[n..n + g]);
        let mut ms = [0f64; 13];
        let mut best = (-1.0, 0usize, (0.0, 0.0));
        for d in 0..13 {
            if d > 0 {
                let o = x[d - 1];
                let on = x[d - 1 + n];
                let a = x[d - 1 + g];
                let an = x[d - 1 + g + n];
                cr += (a.re * an.re + a.im * an.im) as f64 - (o.re * on.re + o.im * on.im) as f64;
                ci += (a.im * an.re - a.re * an.im) as f64 - (o.im * on.re - o.re * on.im) as f64;
            }
            let m = (cr * cr + ci * ci).sqrt();
            ms[d] = m;
            if m > best.0 {
                best = (m, d, (cr, ci));
            }
        }
        let bd = best.1;
        let mut frac = 0.0;
        if bd > 0 && bd < 12 {
            let (a, b, c) = (ms[bd - 1], ms[bd], ms[bd + 1]);
            let den = a - 2.0 * b + c;
            if den < 0.0 {
                frac = 0.5 * (a - c) / den;
            }
        }
        let err = bd as f64 - 6.0 + frac;
        let eraw = -(best.2.1).atan2(best.2.0) / (2.0 * PI);
        let e = 0.5 * (energy(&x[bd..bd + g]) + energy(&x[bd + n..bd + n + g]));
        let rho = if e > 1e-12 { best.0 / e } else { 0.0 };
        (err, eraw, rho)
    }

    fn step(&mut self) -> bool {
        let p = (self.n + self.g) as i64;
        let s = self.sym_start.round() as i64;
        if s + p + self.n as i64 + 32 > self.end() {
            return false;
        }
        if s - 16 < self.base {
            self.sym_start += p as f64;
            return true;
        }
        let (terr, eraw, rho) = self.cp_track(s);
        let collapsed = self.rho_avg > 0.0 && self.abs_sym > 40 && rho < 0.3 * self.rho_avg;
        if !collapsed {
            let a = if self.abs_sym < 200 { 0.05 } else { 0.005 };
            self.rho_avg = if self.rho_avg == 0.0 {
                rho
            } else {
                self.rho_avg + a * (rho - self.rho_avg)
            };
        }
        self.low_run = if collapsed { self.low_run + 1 } else { 0 };
        if self.low_run >= 12 || (self.abs_sym > 60 && self.rho_avg < 0.05) {
            // the signal is gone or the timing jumped: search again
            self.state = 0;
            self.tps_ok = false;
            self.acq_next = 0;
            self.agree = (9, 9, 0);
            self.fec.out.push(FecOut::Loss);
            return true;
        }
        let pull = self.abs_sym < 500;
        if !collapsed {
            self.timing_drift += if pull { 0.0016 } else { 0.000025 } * terr;
            self.timing_acc += if pull { 0.08 } else { 0.01 } * terr + self.timing_drift;
        } else {
            self.timing_acc += self.timing_drift;
        }
        if self.timing_acc.abs() >= 1.0 {
            let st = self.timing_acc.round();
            self.sym_start += st;
            self.timing_acc -= st;
        }
        let d = wrap_half(eraw - self.eps);
        if !collapsed {
            self.eps += 0.15 * d;
        }
        if self.eps > 0.5 || self.eps < -0.5 {
            let st = if self.eps > 0.0 { 1.0 } else { -1.0 };
            self.eps -= st;
            if self.int_locked {
                self.int_shift += st as i64;
            }
        }
        self.win_shift = match self.prev_win {
            Some(pw) => s - pw - p,
            None => 0,
        };
        if self.win_shift.abs() > 16 {
            self.win_shift = 0;
            self.prev_valid = false;
        }
        self.win_cum += self.win_shift;
        self.prev_win = Some(s);
        self.transform(s);
        // the phase reference runs on at the current offset (continuous from symbol to symbol)
        self.phase_acc -= 2.0 * PI * self.eps * p as f64 / self.n as f64;
        self.phase_acc %= 2.0 * PI;
        self.sym_start += p as f64;
        if !self.int_locked {
            self.integer_search();
            self.abs_sym += 1;
            if self.int_locked {
                self.prev_valid = false;
                self.tps_bits.clear();
                self.tps_base = self.abs_sym;
            }
            return true;
        }
        self.carriers(collapsed);
        self.abs_sym += 1;
        true
    }

    fn transform(&mut self, s: i64) {
        let n = self.n;
        let w = s + self.g as i64 - self.back as i64;
        let k0 = (w - self.base) as usize;
        let Some(fft) = self.fft.as_mut() else { return };
        self.fbuf.clear();
        self.fbuf.extend_from_slice(&self.buf[k0..k0 + n]);
        let dph = -2.0 * PI * self.eps / n as f64;
        rotate(&mut self.fbuf, self.phase_acc, dph);
        fft.forward(&mut self.fbuf);
        self.y.resize(self.k, Complex32::new(0.0, 0.0));
        let ni = n as i64;
        let b0 = ((self.int_shift - self.kc as i64) % ni + ni) % ni;
        for kk in 0..self.k {
            self.y[kk] = self.fbuf[((b0 + kk as i64) % ni) as usize];
        }
    }

    fn integer_search(&mut self) {
        let n = self.n as i64;
        let cp = continual_pilots(self.mode);
        if self.int_syms > 0 && self.prev_raw.len() == self.n {
            for sh in -self.int_range..=self.int_range {
                let (mut ar, mut ai, mut mag) = (0f64, 0f64, 0f64);
                for &kk in cp {
                    let idx = ((kk as i64 + sh - self.kc as i64) % n + n) % n;
                    let z = self.fbuf[idx as usize] * self.prev_raw[idx as usize].conj();
                    ar += z.re as f64;
                    ai += z.im as f64;
                    mag += z.norm() as f64;
                }
                if mag > 0.0 {
                    self.int_score[(sh + self.int_range) as usize] +=
                        (ar * ar + ai * ai).sqrt() / mag;
                }
            }
        }
        self.prev_raw.clear();
        self.prev_raw.extend_from_slice(&self.fbuf);
        self.int_syms += 1;
        if self.int_syms >= 12 {
            let mut best = 0;
            for i in 0..self.int_score.len() {
                if self.int_score[i] > self.int_score[best] {
                    best = i;
                }
            }
            let second = self
                .int_score
                .iter()
                .enumerate()
                .filter(|(i, _)| *i != best)
                .map(|(_, &v)| v)
                .fold(0.0, f64::max);
            let bm = self.int_score[best];
            if bm > 0.0 && bm > 1.5 * second {
                self.int_shift = best as i64 - self.int_range;
                self.int_locked = true;
            } else {
                self.int_score.iter_mut().for_each(|v| *v = 0.0);
                self.int_syms = 0;
                if self.abs_sym > 400 {
                    // no pilot structure: not DVB-T after all
                    self.state = 0;
                    self.acq_next = 0;
                }
            }
        }
    }

    fn turned(&self, v: Complex32, k: usize) -> Complex32 {
        if self.win_shift == 0 {
            return v;
        }
        let a =
            2.0 * PI * (k as f64 + self.int_shift as f64 - self.kc as f64) * self.win_shift as f64
                / self.n as f64;
        v * Complex32::new(a.cos() as f32, a.sin() as f32)
    }

    fn carriers(&mut self, collapsed: bool) {
        let tps_k = tps_carriers(self.mode);
        let cp_k = continual_pilots(self.mode);
        // ---- TPS bit: differential BPSK against the previous symbol, the common turn taken out with the continual pilots
        if self.prev_valid && self.prev_tps.len() == tps_k.len() {
            let mut tr = 0f64;
            let mut ti = 0f64;
            for (i, &c) in cp_k.iter().enumerate() {
                let z = self.y[c as usize] * self.turned(self.prev_cp[i], c as usize).conj();
                tr += z.re as f64;
                ti += z.im as f64;
            }
            let tm = (tr * tr + ti * ti).sqrt();
            let un = if tm > 1e-12 {
                Complex32::new((tr / tm) as f32, (-ti / tm) as f32)
            } else {
                Complex32::new(1.0, 0.0)
            };
            let mut acc = 0f64;
            for (i, &c) in tps_k.iter().enumerate() {
                acc += (self.y[c as usize] * self.turned(self.prev_tps[i], c as usize).conj() * un)
                    .re as f64;
            }
            self.tps_bits.push(if acc < 0.0 { 1 } else { 0 });
        } else {
            self.tps_bits.push(-1);
        }
        self.prev_tps.clear();
        self.prev_tps
            .extend(tps_k.iter().map(|&c| self.y[c as usize]));
        self.prev_cp.clear();
        self.prev_cp
            .extend(cp_k.iter().map(|&c| self.y[c as usize]));
        self.prev_valid = true;
        if self.tps_bits.len() > 4000 {
            self.tps_bits.drain(..2000);
            self.tps_base += 2000;
        }
        if !self.tps_ok {
            self.find_tps();
            if !self.tps_ok {
                return;
            }
        }
        let sym = ((self.abs_sym - self.frame_start) % 68) as usize;
        let frame = (self.frame_ref_idx + ((self.abs_sym - self.frame_ref_abs) / 68) as usize) % 4;
        self.equalise_and_decode(sym, frame, collapsed);
        if sym == 67 {
            self.verify_frame();
        }
    }

    fn find_tps(&mut self) {
        let n = self.tps_bits.len();
        if n < 70 {
            return;
        }
        let from = n.saturating_sub(140);
        for p in from..=n - 70 {
            if self.tps_bits[p + 1] < 0 {
                continue;
            }
            let mut b = [0u8; 68];
            let mut ok = true;
            for i in 0..68 {
                let v = self.tps_bits[p + i];
                if v < 0 && i > 0 {
                    ok = false;
                    break;
                }
                b[i] = v.max(0) as u8;
            }
            if !ok {
                continue;
            }
            if let Some(t) = tps_decode(&b, 0) {
                if t.params.mode != self.mode || t.params.guard != self.gi {
                    continue;
                }
                self.prm = t.params;
                self.frame_start = self.tps_base + p as u64;
                self.frame_ref_abs = self.frame_start;
                self.frame_ref_idx = t.frame;
                self.tps_ok = true;
                self.tps_fail = 0;
                self.note_cell(&t);
                self.fec.configure(&self.prm);
                return;
            }
        }
    }

    fn note_cell(&mut self, t: &Tps) {
        if !t.params.cell_id_length {
            return;
        }
        if t.frame & 1 == 0 {
            self.cell_hi = Some(t.cell_byte);
        } else if let Some(h) = self.cell_hi {
            self.cell_id = Some(((h as u16) << 8) | t.cell_byte as u16);
        }
    }

    fn verify_frame(&mut self) {
        // the bits of the frame that just ended
        let end = (self.abs_sym + 1 - self.tps_base) as usize;
        if end < 68 || end > self.tps_bits.len() {
            return;
        }
        let blk: Vec<u8> = self.tps_bits[end - 68..end]
            .iter()
            .map(|&v| v.max(0) as u8)
            .collect();
        match tps_decode(&blk, 2) {
            Some(t) if t.params.mode == self.mode && t.params.guard == self.gi => {
                self.tps_fail = 0;
                self.frame_ref_abs = self.abs_sym + 1 - 68;
                self.frame_ref_idx = t.frame;
                self.note_cell(&t);
                if !t.params.same_layout(&self.prm) {
                    self.prm = t.params;
                    self.fec.configure(&self.prm);
                    self.held.clear();
                }
                self.prm.cell_id = self.cell_id.unwrap_or(0);
            }
            _ => {
                self.tps_fail += 1;
                if self.tps_fail >= 4 {
                    self.tps_ok = false;
                    self.state = 0;
                    self.acq_next = 0;
                    self.agree = (9, 9, 0);
                    self.fec.out.push(FecOut::Loss);
                }
            }
        }
    }

    fn equalise_and_decode(&mut self, sym: usize, frame: usize, collapsed: bool) {
        let k = self.k;
        let kc = self.kc as f64;
        let cp_k = continual_pilots(self.mode);
        // ---- the window's whole-sample steps out as a phase slope: the carriers' timing stays continuous, and the
        // time interpolation follows a clock offset smoothly
        if self.win_cum != 0 {
            let d = WIN_SIGN * 2.0 * PI * (self.win_cum % self.n as i64) as f64 / self.n as f64;
            rotate(&mut self.y, d * (self.int_shift as f64 - kc), d);
        }
        // ---- common phase against the previous symbol, on the continual pilots (a phase slope chained from symbol
        // to symbol would add up its noise times the carrier index)
        if self.prev_cp_eq.len() == cp_k.len() && !collapsed {
            let (mut ar, mut ai) = (0f64, 0f64);
            for (i, &c) in cp_k.iter().enumerate() {
                let z = self.y[c as usize] * self.prev_cp_eq[i].conj();
                ar += z.re as f64;
                ai += z.im as f64;
            }
            let alpha = ai.atan2(ar);
            if alpha.is_finite() {
                self.cum_a = (self.cum_a + alpha) % (2.0 * PI);
            }
        }
        self.prev_cp_eq.clear();
        self.prev_cp_eq
            .extend(cp_k.iter().map(|&c| self.y[c as usize]));
        // derotate
        let mut y = std::mem::take(&mut self.y);
        rotate(&mut y, -self.cum_a, 0.0);
        // ---- pilot observations of this symbol
        let abs = self.abs_sym;
        let first = 3 * (sym % 4);
        let mut kk = first;
        while kk < k {
            let v = y[kk] / pilot_value(kk);
            let gh = &mut self.grid[kk / 3].obs;
            gh.push_back((abs, v));
            if gh.len() > 6 {
                gh.pop_front();
            }
            kk += 12;
        }
        for &c in cp_k {
            let c = c as usize;
            if c.is_multiple_of(3) && (c < first || !(c - first).is_multiple_of(12)) {
                let v = y[c] / pilot_value(c);
                let gh = &mut self.grid[c / 3].obs;
                gh.push_back((abs, v));
                if gh.len() > 6 {
                    gh.pop_front();
                }
            }
        }
        // noise from the scattered pilots: the middle of three observations four symbols apart against their mean
        {
            let (mut e, mut sp, mut cnt) = (0f64, 0f64, 0usize);
            let mut kk = first;
            while kk < k {
                let o = &self.grid[kk / 3].obs;
                let get = |a: u64| o.iter().find(|x| x.0 == a).map(|x| x.1);
                if abs >= 8
                    && let (Some(a), Some(b), Some(c)) = (get(abs - 8), get(abs - 4), get(abs))
                {
                    let r = b - (a + c) * 0.5;
                    e += r.norm_sqr() as f64;
                    sp += b.norm_sqr() as f64;
                    cnt += 1;
                }
                kk += 12;
            }
            if cnt > 8 {
                // the pilots are boosted by 4/3: observation noise = sigma2 / (16/9); the residual has 1.5 times that
                let s2 = e / cnt as f64 / 1.5 * (16.0 / 9.0);
                let pw = sp / cnt as f64;
                let a = 0.05;
                self.sigma2 += a * (s2.max(1e-9) - self.sigma2);
                self.sig_pow += a * (pw - self.sig_pow);
                self.snr_db = (10.0 * (self.sig_pow / self.sigma2.max(1e-12)).log10()) as f32;
            }
        }
        self.held.push_back(Held { y, abs, sym, frame });
        // the symbol three back has pilots on both sides now
        while self.held.len() > 3 {
            let Some(hs) = self.held.pop_front() else {
                break;
            };
            self.decode_held(hs);
        }
        self.y = vec![Complex32::new(0.0, 0.0); k];
    }

    fn decode_held(&mut self, hs: Held) {
        let k = self.k;
        let m = self.grid.len();
        self.grid_now.clear();
        for gi in 0..m {
            let o = &self.grid[gi].obs;
            let mut before: Option<(u64, Complex32)> = None;
            let mut after: Option<(u64, Complex32)> = None;
            for &(a, v) in o.iter() {
                if a <= hs.abs {
                    if before.is_none_or(|b| a >= b.0) {
                        before = Some((a, v));
                    }
                } else if after.is_none_or(|b| a < b.0) {
                    after = Some((a, v));
                }
            }
            let v = match (before, after) {
                (Some((a, va)), Some((b, vb))) => {
                    if a == hs.abs {
                        va
                    } else {
                        let w = (hs.abs - a) as f32 / (b - a) as f32;
                        va + (vb - va) * w
                    }
                }
                (Some((_, v)), None) | (None, Some((_, v))) => v,
                _ => Complex32::new(1.0, 0.0),
            };
            self.grid_now.push(v);
        }
        let tau0 = f64::NAN;
        self.interp
            .run(&self.grid_now, 3, k, self.n, tau0, &mut self.h);
        carrier_roles(self.mode, hs.sym, &mut self.roles);
        self.cells.clear();
        self.n0.clear();
        let s2 = self.sigma2 as f32;
        for kk in 0..k {
            if self.roles[kk] != ROLE_DATA {
                continue;
            }
            let h = self.h[kk];
            let g2 = h.norm_sqr().max(1e-12);
            self.cells.push(hs.y[kk] * h.conj() / g2);
            self.n0.push((s2 / g2).min(1e6));
        }
        self.fec
            .push_symbol(&self.cells, &self.n0, hs.sym, hs.frame);
    }
}
