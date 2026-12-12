// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
            narrow: false,
            pair_score: Vec::new(),
            tps_ok_frames: 0,
            tps_bad_frames: 0,
        }
    }

    pub fn reset(&mut self) {
        let fs = self.fs;
        let lp = self.lp;
        let narrow = self.narrow;
        *self = DvbtDemod::new(fs);
        self.lp = lp;
        self.narrow = narrow;
        self.fec.set_low_priority(lp);
    }

    /// Partial band: the radio passes only part of the channel. The channel centre is then searched over the whole
    /// band and only the TPS is read. A change starts the search again.
    pub fn set_narrow(&mut self, on: bool) {
        if self.narrow != on {
            self.narrow = on;
            self.reset();
        }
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
            tps_ok_frames: self.tps_ok_frames,
            tps_bad_frames: self.tps_bad_frames,
        }
    }

    /// True once TPS has been decoded (the signal is DVB-T).
    pub fn locked(&self) -> bool {
        self.tps_ok
    }

    pub(super) fn end(&self) -> i64 {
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
    pub(super) fn acquire(&mut self) -> bool {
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
        self.int_range = if self.narrow {
            // the tuned frequency may be anywhere in the channel: every distinct shift
            (self.n / 2 - 1) as i64
        } else {
            20.max((55e3 / (self.fs / self.n as f64)).ceil() as i64)
        };
        self.int_score = vec![0.0; (2 * self.int_range + 1) as usize];
        self.pair_score = vec![0.0; (2 * self.int_range + 1) as usize];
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

    pub(super) fn at(&self, i: i64) -> &[Complex32] {
        let k = (i - self.base).max(0) as usize;
        &self.buf[k.min(self.buf.len())..]
    }

    // ------------------------------------------------------------------ one symbol
    pub(super) fn cp_track(&self, s: i64) -> (f64, f64, f64) {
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

    pub(super) fn step(&mut self) -> bool {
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
}
