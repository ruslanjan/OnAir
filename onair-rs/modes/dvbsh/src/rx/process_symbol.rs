// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl OfdmReceiver {
    pub fn new(fs: f64) -> Self {
        OfdmReceiver {
            fs,
            low_priority: false,
            max_ti_bytes: MAX_TI_BYTES,
            st: OfdmStatus::default(),
            buf: Vec::new(),
            base: 0,
            level: 0,
            mode: 0,
            guard: 0,
            n: 2048,
            g: 0,
            s: 2048,
            k: 0,
            kc: 0,
            pos: 0,
            fnorm: 0.0,
            int_known: false,
            int_votes: 0,
            int_cand: 0,
            fft: Fft::new(2048),
            y: Vec::new(),
            yprev: Vec::new(),
            have_prev: false,
            tps_hist: VecDeque::new(),
            sym_idx: None,
            frame_idx: 0,
            tps_fails: 0,
            frame_bits: [0; 68],
            tf: [TpsFrame::default(); 4],
            tf_ok: [false; 4],
            syms_since_sync: 0,
            drift: 0.0,
            shift_pending: 0,
            hp: Vec::new(),
            sigma2: 0.1,
            sig_avg: 1.0,
            params_known: false,
            p: Params::default(),
            sf: 0,
            data_on: false,
            data_started: false,
            pat: 4,
            ti: TimeInterleaver::default(),
            l: Vec::new(),
            g_in: 0,
            iu_acc: Vec::new(),
            cw_llr: Vec::new(),
            cw_idx: None,
            cw_fill: 0,
            cw_valid: false,
            dec: CwDecoder::default(),
            x: Vec::new(),
            last_x: Vec::new(),
            nco_phase: 0.0,
            nco_pos: 0,
            roles: Vec::new(),
            cells: Vec::new(),
            deint: Vec::new(),
            n0: Vec::new(),
            n0d: Vec::new(),
            llr: Vec::new(),
            stream: Vec::new(),
            demapper: None,
        }
    }

    pub fn sample_rate(&self) -> f64 {
        self.fs
    }

    pub fn reset(&mut self) {
        let keep = (self.st.stats, self.st.tps_frames);
        let lp = self.low_priority;
        let mx = self.max_ti_bytes;
        *self = OfdmReceiver::new(self.fs);
        self.low_priority = lp;
        self.max_ti_bytes = mx;
        self.st.stats = keep.0;
        self.st.tps_frames = keep.1;
    }

    pub fn set_low_priority(&mut self, lp: bool) {
        if lp != self.low_priority {
            self.low_priority = lp;
            self.data_on = false;
            if self.params_known {
                self.start_data();
            }
        }
    }

    pub fn set_max_interleaver_bytes(&mut self, b: usize) {
        self.max_ti_bytes = b;
    }

    pub fn status(&self) -> OfdmStatus {
        self.st
    }

    // ------------------------------------------------------------------ search: FFT size, guard, timing, offset
    pub(super) fn search(&mut self) -> bool {
        const NEED: usize = 80000;
        if self.buf.len() < NEED {
            return false;
        }
        let len = NEED;
        let mut best = 0.0;
        let (mut bm, mut bg, mut bt) = (None, 0u8, 0usize);
        let mut bphase = 0.0;
        let mut c: Vec<(f64, f64)> = Vec::new();
        let mut e: Vec<f64> = Vec::new();
        let mut acc: Vec<(f64, f64)> = Vec::new();
        let mut en: Vec<f64> = Vec::new();
        for m in [MODE_1K, MODE_2K, MODE_4K, MODE_8K] {
            let n = fft_n(m);
            let l = len - n;
            c.clear();
            e.clear();
            for i in 0..l {
                let a = self.buf[i];
                let b = self.buf[i + n];
                let z = a * b.conj();
                c.push((z.re as f64, z.im as f64));
                e.push(0.5 * (a.norm_sqr() as f64 + b.norm_sqr() as f64));
            }
            for g in 0..4u8 {
                let gl = guard_samples(m, g);
                let s = n + gl;
                if l < gl + 3 * s {
                    continue;
                }
                acc.clear();
                acc.resize(s, (0.0, 0.0));
                en.clear();
                en.resize(s, 0.0);
                let (mut wr, mut wi, mut we) = (0.0, 0.0, 0.0);
                for i in 0..gl {
                    wr += c[i].0;
                    wi += c[i].1;
                    we += e[i];
                }
                for i in 0..l - gl {
                    let a = &mut acc[i % s];
                    a.0 += wr;
                    a.1 += wi;
                    en[i % s] += we;
                    wr += c[i + gl].0 - c[i].0;
                    wi += c[i + gl].1 - c[i].1;
                    we += e[i + gl] - e[i];
                }
                for t in 0..s {
                    let r = (acc[t].0 * acc[t].0 + acc[t].1 * acc[t].1).sqrt() / (en[t] + 1e-30);
                    if r > best {
                        best = r;
                        bm = Some(m);
                        bg = g;
                        bt = t;
                        bphase = acc[t].1.atan2(acc[t].0);
                    }
                }
            }
        }
        let Some(bm) = bm.filter(|_| best >= 0.25 && best.is_finite()) else {
            self.buf.drain(..NEED / 2);
            self.base += (NEED / 2) as i64;
            return false;
        };
        self.mode = bm;
        self.guard = bg;
        self.n = fft_n(bm);
        self.g = guard_samples(bm, bg);
        self.s = self.n + self.g;
        self.k = carriers_k(bm);
        self.kc = (self.k - 1) / 2;
        if self.fft.len() != self.n {
            self.fft = Fft::new(self.n);
        }
        self.fnorm = -bphase / (TAU * self.n as f64);
        self.nco_phase = 0.0;
        self.nco_pos = self.base;
        let backoff = (self.g / 8).max(1);
        self.pos = self.base + (bt + self.g) as i64 - backoff as i64;
        self.y = vec![Complex32::new(0.0, 0.0); self.k];
        self.yprev = self.y.clone();
        self.hp = self.y.clone();
        self.level = 1;
        self.st.level = 1;
        self.int_known = false;
        self.int_votes = 0;
        self.have_prev = false;
        self.sym_idx = None;
        self.tps_hist.clear();
        self.drift = 0.0;
        self.last_x.clear();
        true
    }

    pub(super) fn fft_at(&mut self, at: i64) {
        let off = (at - self.base) as usize;
        self.nco_phase += self.fnorm * (at - self.nco_pos) as f64;
        self.nco_phase -= self.nco_phase.floor();
        self.nco_pos = at;
        self.x.clear();
        let step = -TAU * self.fnorm;
        let (ss, cs) = step.sin_cos();
        let (mut zr, mut zi) = {
            let (s, c) = (-TAU * self.nco_phase).sin_cos();
            (c, s)
        };
        for i in 0..self.n {
            let v = self.buf[off + i];
            self.x.push(v * Complex32::new(zr as f32, zi as f32));
            let nr = zr * cs - zi * ss;
            zi = zr * ss + zi * cs;
            zr = nr;
        }
        self.fft.forward(&mut self.x);
    }

    pub(super) fn bin(&self, k: usize) -> usize {
        (k + self.n - self.kc) % self.n
    }

    pub(super) fn process_symbol(&mut self, out: &mut Vec<TsEvent>) {
        self.fft_at(self.pos);
        self.pos += self.s as i64;
        let n = self.n;
        if !self.int_known {
            // integer offset: the continual pilots repeat from symbol to symbol, the data do not
            if self.last_x.len() == n {
                let cp = continual_pilots(self.mode);
                let dmax = (n / 8).min(160) as i64;
                let (mut bestm, mut sum, mut bd) = (0.0f64, 0.0f64, 0i64);
                for d in -dmax..=dmax {
                    let (mut zr, mut zi) = (0.0f64, 0.0f64);
                    for &k in cp {
                        let b = ((self.bin(k as usize) as i64 + d + n as i64) % n as i64) as usize;
                        let z = self.x[b] * self.last_x[b].conj();
                        zr += z.re as f64;
                        zi += z.im as f64;
                    }
                    let m = (zr * zr + zi * zi).sqrt();
                    sum += m;
                    if m > bestm {
                        bestm = m;
                        bd = d;
                    }
                }
                let mean = sum / (2 * dmax + 1) as f64;
                if bestm > 3.0 * mean {
                    if self.int_votes > 0 && bd == self.int_cand {
                        self.int_votes += 1;
                    } else {
                        self.int_cand = bd;
                        self.int_votes = 1;
                    }
                }
                if self.int_votes >= 3 {
                    self.int_known = true;
                    self.fnorm += self.int_cand as f64 / n as f64;
                    self.last_x.clear();
                    self.have_prev = false;
                    return;
                }
            }
            self.last_x.clone_from(&self.x);
            return;
        }
        for k in 0..self.k {
            self.y[k] = self.x[self.bin(k)];
        }
        if !self.have_prev {
            self.yprev.clone_from(&self.y);
            self.have_prev = true;
            return;
        }
        // common phase between symbols on the continual pilots: the residual carrier offset
        let mut zc = (0.0f64, 0.0f64);
        for &k in continual_pilots(self.mode) {
            let z = self.y[k as usize] * self.yprev[k as usize].conj();
            zc.0 += z.re as f64;
            zc.1 += z.im as f64;
        }
        let cpe = zc.1.atan2(zc.0);
        self.fnorm += 0.05 * cpe / (TAU * self.s as f64);
        self.st.cfo_hz = self.fnorm * self.fs;
        // TPS: differential BPSK, the same bit on every TPS carrier
        let mut zt = 0.0f64;
        for &k in tps_carriers(self.mode) {
            let z = self.y[k as usize] * self.yprev[k as usize].conj();
            zt += z.re as f64;
        }
        let tb = (zt < 0.0) as u8;
        let Some(l) = self.sym_idx else {
            self.tps_hist.push_back(tb);
            if self.tps_hist.len() > 68 {
                self.tps_hist.pop_front();
            }
            if self.tps_hist.len() == 68 {
                let b: Vec<u8> = self.tps_hist.iter().copied().collect();
                if let Some(f) = tps_decode(&b, 1)
                    && f.mode == self.mode
                    && f.guard == self.guard
                {
                    self.sym_idx = Some(0);
                    self.frame_idx = (f.frame_idx + 1) & 3;
                    self.syms_since_sync = 0;
                    self.tps_fails = 0;
                    self.tf[f.frame_idx] = f;
                    self.tf_ok = [false; 4];
                    self.tf_ok[f.frame_idx] = true;
                    self.st.tps_frames += 1;
                }
            }
            std::mem::swap(&mut self.yprev, &mut self.y);
            return;
        };
        self.frame_bits[l] = tb;
        self.symbol_data(l, out);
        if l == 67 {
            self.end_of_frame();
            if self.level == 0 {
                return;
            }
        }
        std::mem::swap(&mut self.yprev, &mut self.y);
        let nl = l + 1;
        if nl == 68 {
            self.sym_idx = Some(0);
            self.frame_idx = (self.frame_idx + 1) & 3;
        } else {
            self.sym_idx = Some(nl);
        }
    }

    pub(super) fn end_of_frame(&mut self) {
        let fi = self.frame_idx;
        match tps_decode(&self.frame_bits, 2) {
            Some(f)
                if f.frame_idx == fi && f.mode == self.mode && f.guard == self.guard && f.sh =>
            {
                self.tps_fails = 0;
                self.tf[fi] = f;
                self.tf_ok[fi] = true;
                self.st.tps_frames += 1;
            }
            _ => {
                self.tf_ok[fi] = false;
                self.tps_fails += 1;
                if self.tps_fails >= 3 {
                    self.lost_lock();
                    return;
                }
            }
        }
        if fi == 3 && self.tf_ok.iter().all(|&b| b) {
            if let Some((mut q, sfq)) = tps_combine(&self.tf) {
                q.bw_mhz = self.p.bw_mhz;
                let same = self.params_known && q.same_layout(&self.p);
                if !same {
                    self.p = q;
                    self.params_known = true;
                    self.data_on = false;
                }
                self.p.cell_id = q.cell_id;
                self.sf = (sfq + 1) % super_frames_per_sh_frame(&self.p);
                self.level = self.level.max(2);
                self.st.level = self.st.level.max(2);
                self.st.params = Some(self.p);
                self.st.sf_in_sh = self.sf;
                if !self.data_on {
                    self.start_data();
                }
            }
        } else if fi == 3 && self.params_known {
            self.sf = (self.sf + 1) % super_frames_per_sh_frame(&self.p);
        }
    }

    pub(super) fn lost_lock(&mut self) {
        self.level = 0;
        self.st.level = 0;
        self.sym_idx = None;
        self.params_known = false;
        self.data_on = false;
        self.int_known = false;
        self.int_votes = 0;
        self.have_prev = false;
        self.last_x.clear();
        self.tps_hist.clear();
        self.tf_ok = [false; 4];
        let drop = (self.buf.len() as i64).min(self.pos - self.base);
        if drop > 0 {
            self.buf.drain(..drop as usize);
            self.base += drop;
        }
    }

    pub(super) fn start_data(&mut self) {
        self.st.ti_too_large = false;
        let Some(l) = ti_delays(&self.p.ti, SH_FRAME_CU) else {
            self.data_on = false;
            return;
        };
        let bytes = ti_cells(&l);
        self.st.ti_lmax = l.iter().copied().max().unwrap_or(0);
        self.st.ti_bytes = bytes;
        if bytes > self.max_ti_bytes {
            self.st.ti_too_large = true;
            self.data_on = false;
            return;
        }
        self.ti.configure(&l, true);
        self.l = l;
        self.pat = if self.low_priority && self.p.hier != 0 {
            self.p.pat_lp
        } else {
            self.p.pat_hp
        };
        self.g_in = 0;
        self.iu_acc.clear();
        self.cw_idx = None;
        self.cw_fill = 0;
        self.cw_valid = false;
        self.cw_llr = vec![0.0; nbil(self.pat)];
        self.data_on = true;
        self.data_started = false;
    }
}
