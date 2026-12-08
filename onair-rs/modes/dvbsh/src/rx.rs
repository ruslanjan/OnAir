// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-SH OFDM (SH-A) receiver, port of `core/src/dvbsh/dvbsh_rx.cpp`: blind FFT-size and guard detection from the
//! cyclic prefix, fractional and integer frequency offset, TPS frame synchronisation with the DVB-SH fields, channel
//! estimation from the scattered and continual pilots with phase and timing tracking, the QPSK / 16-QAM demapper
//! (hierarchical HP or LP), the time de-interleaver, the turbo decoder and the EFRAME CRCs. Input at the native OFDM
//! rate of the channel.

use crate::fec::*;
use crate::fft::Fft;
use crate::ofdm::*;
use onair_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::TAU;

/// int8 LLRs in the time de-interleaver: 1/4 steps, +-31.75.
pub(crate) const LLR_SCALE: f32 = 4.0;
/// Default bound of the time de-interleaver memory.
pub const MAX_TI_BYTES: usize = 256 << 20;

/// Two independent unit-variance Gaussian values as a complex number (xorshift64 state, Marsaglia's polar method),
/// for the test signals.
pub fn gauss_pair(state: &mut u64) -> Complex32 {
    let mut next = || {
        *state ^= *state << 13;
        *state ^= *state >> 7;
        *state ^= *state << 17;
        ((*state >> 40) as f32) * (2.0 / (1u64 << 24) as f32) - 1.0
    };
    for _ in 0..64 {
        let (a, b) = (next(), next());
        let r = a * a + b * b;
        if r > 0.0 && r < 1.0 {
            let m = (-2.0 * r.ln() / r).sqrt();
            return Complex32::new(a * m, b * m);
        }
    }
    Complex32::new(0.0, 0.0)
}

/// What the data path hands on.
#[derive(Clone, Debug, PartialEq)]
pub enum TsEvent {
    /// A packet whose CRC checked.
    Packet([u8; 188]),
    /// One or more packets were lost (failed CRC).
    Loss,
}

/// Counters shared by the SH-A and SH-B receivers.
#[derive(Clone, Copy, Debug, Default)]
pub struct CwStats {
    pub codewords_ok: u64,
    pub codewords_bad: u64,
    pub packets_ok: u64,
    pub packets_bad: u64,
    pub iterations: u64,
}

impl CwStats {
    pub fn avg_iterations(&self) -> f64 {
        let n = self.codewords_ok + self.codewords_bad;
        if n == 0 {
            0.0
        } else {
            self.iterations as f64 / n as f64
        }
    }
}

/// The code word decoder behind both de-interleavers.
#[derive(Default)]
pub(crate) struct CwDecoder {
    turbo: TurboDecoder,
    coded: Vec<f32>,
    info: Vec<u8>,
}

impl CwDecoder {
    pub fn decode(&mut self, llr: &[f32], pat: usize, st: &mut CwStats, out: &mut Vec<TsEvent>) {
        bit_deinterleave(llr, pat, &mut self.coded);
        let it = self
            .turbo
            .decode(&self.coded, TC_INPUT, pat, 8, &mut self.info, &|b| {
                eframe_checks(b)
            });
        let mut pk = [[0u8; 188]; PACKETS];
        let e = parse_eframe(&self.info, &mut pk);
        st.iterations += it as u64;
        if e.header_ok && e.packets_ok == PACKETS {
            st.codewords_ok += 1;
        } else {
            st.codewords_bad += 1;
        }
        st.packets_ok += e.packets_ok as u64;
        st.packets_bad += (PACKETS - e.packets_ok) as u64;
        let mut lost = false;
        for (k, p) in pk.iter().enumerate() {
            if e.pkt_ok[k] && p[0] == 0x47 {
                if lost {
                    out.push(TsEvent::Loss);
                    lost = false;
                }
                out.push(TsEvent::Packet(*p));
            } else {
                lost = true;
            }
        }
        if lost {
            out.push(TsEvent::Loss);
        }
    }
}

/// Receiver state for the status line.
#[derive(Clone, Copy, Debug, Default)]
pub struct OfdmStatus {
    /// 0 searching, 1 OFDM symbols found, 2 TPS locked, 3 transport stream flowing.
    pub level: u8,
    pub params: Option<Params>,
    pub sf_in_sh: usize,
    pub cfo_hz: f64,
    pub snr_db: f64,
    pub stats: CwStats,
    pub tps_frames: u64,
    pub ti_lmax: usize,
    pub ti_bytes: usize,
    pub ti_too_large: bool,
}

/// The SH-A receiver.
pub struct OfdmReceiver {
    fs: f64,
    low_priority: bool,
    max_ti_bytes: usize,
    st: OfdmStatus,
    buf: Vec<Complex32>,
    base: i64,
    level: u8,
    mode: u8,
    guard: u8,
    n: usize,
    g: usize,
    s: usize,
    k: usize,
    kc: usize,
    pos: i64,
    fnorm: f64,
    int_known: bool,
    int_votes: u32,
    int_cand: i64,
    fft: Fft,
    y: Vec<Complex32>,
    yprev: Vec<Complex32>,
    have_prev: bool,
    tps_hist: VecDeque<u8>,
    sym_idx: Option<usize>,
    frame_idx: usize,
    tps_fails: u32,
    frame_bits: [u8; 68],
    tf: [TpsFrame; 4],
    tf_ok: [bool; 4],
    syms_since_sync: u64,
    drift: f64,
    shift_pending: i64,
    hp: Vec<Complex32>,
    sigma2: f32,
    sig_avg: f64,
    params_known: bool,
    p: Params,
    sf: usize,
    data_on: bool,
    data_started: bool,
    pat: usize,
    ti: TimeInterleaver<i8>,
    l: Vec<usize>,
    g_in: i64,
    iu_acc: Vec<i8>,
    cw_llr: Vec<f32>,
    cw_idx: Option<usize>,
    cw_fill: usize,
    cw_valid: bool,
    dec: CwDecoder,
    x: Vec<Complex32>,
    last_x: Vec<Complex32>,
    nco_phase: f64,
    nco_pos: i64,
    roles: Vec<u8>,
    cells: Vec<Complex32>,
    deint: Vec<Complex32>,
    n0: Vec<f32>,
    n0d: Vec<f32>,
    llr: Vec<f32>,
    stream: Vec<f32>,
    demapper: Option<(u8, u8, Demapper)>,
}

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
    fn search(&mut self) -> bool {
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

    fn fft_at(&mut self, at: i64) {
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

    fn bin(&self, k: usize) -> usize {
        (k + self.n - self.kc) % self.n
    }

    fn process_symbol(&mut self, out: &mut Vec<TsEvent>) {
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

    fn end_of_frame(&mut self) {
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

    fn lost_lock(&mut self) {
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

    fn start_data(&mut self) {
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

    fn symbol_data(&mut self, l: usize, out: &mut Vec<TsEvent>) {
        let w = prbs_w();
        let cp = continual_pilots(self.mode);
        let pv = |k: usize| if w[k] != 0 { -4.0f32 / 3.0 } else { 4.0 / 3.0 };
        let kk = self.k;
        let kc = self.kc as f64;
        let n = self.n as f64;
        carrier_roles(self.mode, l, &mut self.roles);
        // the window moved by a sample after the last symbol: turn the estimates with it
        if self.shift_pending != 0 {
            for k in 0..kk {
                let a = -(self.shift_pending as f64) * TAU * (k as f64 - kc) / n;
                self.hp[k] *= Complex32::new(a.cos() as f32, a.sin() as f32);
            }
            self.shift_pending = 0;
        }
        // phase and timing drift since the last estimate, from the continual pilots
        if self.syms_since_sync > 0 {
            let mut z0 = (0.0f64, 0.0f64);
            let zb: Vec<Complex32> = cp
                .iter()
                .map(|&k| {
                    let k = k as usize;
                    let z = self.y[k] * (self.hp[k] * pv(k)).conj();
                    z0.0 += z.re as f64;
                    z0.1 += z.im as f64;
                    z
                })
                .collect();
            let ph0 = z0.1.atan2(z0.0);
            let kbar = cp.iter().map(|&k| k as f64).sum::<f64>() / cp.len() as f64;
            let z0c = Complex32::new(z0.0 as f32, -z0.1 as f32);
            let (mut num, mut den) = (0.0f64, 0.0f64);
            for (i, &k) in cp.iter().enumerate() {
                let zz = zb[i] * z0c;
                let ph = (zz.im as f64).atan2(zz.re as f64);
                let dk = k as f64 - kbar;
                num += dk * ph;
                den += dk * dk;
            }
            let mut slope = if den > 0.0 { num / den } else { 0.0 };
            if !slope.is_finite() {
                slope = 0.0;
            }
            let phc = ph0 - slope * (kbar - kc);
            let phc = if phc.is_finite() { phc } else { 0.0 };
            for k in (0..kk).step_by(3) {
                let a = phc + slope * (k as f64 - kc);
                self.hp[k] *= Complex32::new(a.cos() as f32, a.sin() as f32);
            }
            let (mut err, mut pw) = (0.0f64, 0.0f64);
            for &k in cp {
                let k = k as usize;
                err += (self.y[k] - self.hp[k] * pv(k)).norm_sqr() as f64;
                pw += self.hp[k].norm_sqr() as f64;
            }
            let s2 = (err / cp.len() as f64 / 2.0) as f32;
            self.sigma2 = if self.syms_since_sync < 8 {
                s2
            } else {
                0.9 * self.sigma2 + 0.1 * s2
            };
            if !self.sigma2.is_finite() {
                self.sigma2 = 0.1;
            }
            self.sig_avg = pw / cp.len() as f64;
            self.drift += slope;
            // keep the window inside the guard: a slope of 2 pi / N per carrier is one sample
            if self.drift.abs() * n / TAU >= 1.0 {
                self.shift_pending = if self.drift > 0.0 { 1 } else { -1 };
                self.pos -= self.shift_pending;
                self.drift -= self.shift_pending as f64 * TAU / n;
            }
        }
        let mut k = 3 * (l % 4);
        while k < kk {
            self.hp[k] = self.y[k] / pv(k);
            k += 12;
        }
        for &k in cp {
            let k = k as usize;
            self.hp[k] = self.y[k] / pv(k);
        }
        self.syms_since_sync += 1;
        if self.sigma2 > 0.0 {
            self.st.snr_db = 10.0 * (self.sig_avg / self.sigma2 as f64).max(1e-6).log10();
        }
        if !self.data_on || self.syms_since_sync < 5 {
            return;
        }
        if !self.data_started {
            if l != 0 || self.frame_idx != 0 {
                return;
            }
            self.data_started = true;
        }
        // equalise the data cells
        let nd = data_carriers(self.mode);
        self.cells.clear();
        self.n0.clear();
        for k in 0..kk {
            if self.roles[k] != ROLE_DATA {
                continue;
            }
            let k0 = k / 3 * 3;
            let f = (k - k0) as f32 / 3.0;
            let h = if k0 + 3 < kk {
                self.hp[k0] * (1.0 - f) + self.hp[k0 + 3] * f
            } else {
                self.hp[k0]
            };
            let hh = h.norm_sqr().max(1e-12);
            self.cells.push(self.y[k] * h.conj() / hh);
            self.n0.push(0.5 * self.sigma2 / hh);
        }
        if self.cells.len() != nd {
            return;
        }
        let h = symbol_permutation(self.mode);
        self.deint.resize(nd, Complex32::new(0.0, 0.0));
        self.n0d.resize(nd, 0.0);
        if l % 2 == 1 {
            for i in 0..nd {
                self.deint[h[i] as usize] = self.cells[i];
                self.n0d[h[i] as usize] = self.n0[i];
            }
        } else {
            for i in 0..nd {
                self.deint[i] = self.cells[h[i] as usize];
                self.n0d[i] = self.n0[h[i] as usize];
            }
        }
        let p = self.p;
        if self
            .demapper
            .as_ref()
            .is_none_or(|d| d.0 != p.modulation || d.1 != p.hier)
        {
            let pts = constellation(p.modulation, p.hier);
            self.demapper = Some((p.modulation, p.hier, Demapper::new(&pts)));
        }
        let vb = if p.modulation == QAM16 { 4 } else { 2 };
        self.llr.resize(nd * vb, 0.0);
        if let Some((_, _, d)) = &self.demapper {
            d.demap(&self.deint, &self.n0d, &mut self.llr);
        }
        // bit de-multiplexing back to the stream
        let v = stream_bits_per_cell(&p);
        self.stream.clear();
        for i in 0..nd {
            let b = &self.llr[i * vb..(i + 1) * vb];
            if p.hier != 0 {
                let o = if self.low_priority { 2 } else { 0 };
                self.stream.extend_from_slice(&[b[o], b[o + 1]]);
            } else if v == 4 {
                self.stream.extend_from_slice(&[b[0], b[2], b[1], b[3]]);
            } else {
                self.stream.extend_from_slice(&[b[0], b[1]]);
            }
        }
        // position in the SH frame
        let fps = frames_per_sh_frame(&p);
        let frame_no = self.sf * 4 + self.frame_idx;
        let sym_bits = (nd * v) as i64;
        let bit_pos = (frame_no % fps) as i64 * 68 * sym_bits + l as i64 * sym_bits;
        let sh_bits = (SH_FRAME_IU * IU_BITS) as i64;
        if bit_pos % sh_bits == 0 && self.g_in % SH_FRAME_IU as i64 != 0 {
            self.start_data();
            self.data_started = true;
        }
        if !self.data_on || (self.g_in == 0 && bit_pos % sh_bits != 0) {
            return; // wait for a SH frame start
        }
        let stream = std::mem::take(&mut self.stream);
        for &s in &stream {
            let t = (s * LLR_SCALE).round().clamp(-127.0, 127.0);
            let t = if t.is_finite() { t } else { 0.0 };
            self.iu_acc.push(if t == 0.0 {
                if s >= 0.0 { 1 } else { -1 }
            } else {
                t as i8
            });
            if self.iu_acc.len() == IU_BITS {
                self.push_iu(out);
                self.iu_acc.clear();
            }
        }
        self.stream = stream;
        self.level = 3;
    }

    fn push_iu(&mut self, out: &mut Vec<TsEvent>) {
        let mut o = [0i8; IU_BITS];
        let branch = (self.g_in % BRANCHES as i64) as usize;
        self.ti.set_branch(branch);
        self.ti.process(&self.iu_acc, &mut o);
        let valid = self.g_in >= 48 * self.l[branch] as i64;
        let g_out = self.g_in - 48 * self.ti.lmax() as i64;
        self.g_in += 1;
        let pos_out = g_out.rem_euclid(SH_FRAME_IU as i64) as usize;
        let cw_iu = codeword_iu(self.pat);
        let ncw = codewords_per_sh_frame(self.pat);
        if cw_iu == 0 || pos_out >= ncw * cw_iu {
            return; // padding
        }
        let (c, off) = (pos_out / cw_iu, pos_out % cw_iu);
        if off == 0 {
            self.cw_idx = Some(c);
            self.cw_fill = 0;
            self.cw_valid = true;
        }
        if self.cw_idx != Some(c) || off != self.cw_fill {
            self.cw_idx = None;
            return;
        }
        if !valid {
            self.cw_valid = false;
        }
        for i in 0..IU_BITS {
            self.cw_llr[off * IU_BITS + i] = o[i] as f32 / LLR_SCALE;
        }
        self.cw_fill += 1;
        if self.cw_fill == cw_iu {
            if self.cw_valid {
                self.dec
                    .decode(&self.cw_llr, self.pat, &mut self.st.stats, out);
                self.st.level = 3;
            }
            self.cw_idx = None;
        }
    }

    /// Input at the native OFDM rate; decoded packets are appended to `out`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<TsEvent>) {
        self.buf.extend_from_slice(x);
        loop {
            if self.level == 0 {
                if !self.search() {
                    break;
                }
                continue;
            }
            if self.pos < self.base {
                self.pos = self.base;
            }
            if self.pos + self.n as i64 > self.base + self.buf.len() as i64 {
                break;
            }
            self.process_symbol(out);
            if self.level == 0 {
                continue;
            }
            let keep = self.pos - self.base - 2 * self.s as i64;
            if keep > self.s as i64 * 8 {
                self.buf.drain(..keep as usize);
                self.base += keep;
            }
        }
        self.st.level = self.st.level.max(self.level);
        if self.level < self.st.level && self.level < 3 {
            self.st.level = self.level;
        }
        if self.level < 2 {
            self.st.params = None;
        }
    }
}
