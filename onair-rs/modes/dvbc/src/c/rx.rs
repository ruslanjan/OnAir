// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DVB-C demodulator, port of `core/src/dvbc/dvbc_rx.cpp` (annex A and C): carrier and symbol rate from the
//! spectrum (the area and -10 dB edges of the carrier, the symbol rate line of the squared envelope), an
//! interpolating matched filter with a Gardner timing loop (2 samples a symbol), a fractionally spaced equaliser
//! (CMA, then decision directed LMS inside a carrier loop), the carrier frequency from the 4th power of the CMA
//! output, a phase smoother over the decisions of both neighbours, the QAM order and the spectral inversion tried
//! until the transport stream sync bytes appear, differential decoding, then the DVB-T outer decoder
//! (de-interleaver, Reed-Solomon, energy dispersal). The C++ runs the outer decoder on a second thread; here it all
//! runs in `feed`.

use super::map::{Constellation, Demapper, constellation, qam_name, rrc};
use crate::util::{Fft, clean};
use onair_core::Complex32;
use onair_mode_dvbt::dvbt::core::{ConvInterleaver, RS, dispersal};
use std::f64::consts::PI;

const TAPS: usize = 28; // equaliser, half-symbol spacing: 14 symbols
const MAIN: usize = TAPS - 1 - 8; // the main tap: 4 symbols of pre-cursor
const PHASES: usize = 256;
const ACQ_N: usize = 65536;
const ACQ_BLOCKS: usize = 4;
const CMA_SYMS: u64 = 400_000;
const DD_SYMS: u64 = 60_000;
const SYNC_BLOCKS: usize = 20;
const RESYNC_BAD: u32 = 12;
const PH_BLOCK: usize = 1024;
const PH_MARGIN: usize = 16;
const PH_KW: [f32; 5] = [0.97, 0.88, 0.75, 0.59, 0.41];
const FREQ_N: usize = 16384;
const FREQ_B: usize = 4;
/// Symbol rates operators use.
const STD_RATES: [f64; 14] = [
    6.952e6, 6.950e6, 6.900e6, 6.875e6, 6.885e6, 6.111e6, 6.000e6, 5.900e6, 5.361e6, 5.274e6,
    5.217e6, 5.057e6, 4.000e6, 3.450e6,
];

/// What the demodulator hands on.
#[derive(Clone, Debug, PartialEq)]
pub enum RxOut {
    /// A transport stream packet (a packet Reed-Solomon could not correct has its error indicator set).
    Packet([u8; 188]),
    /// The stream was interrupted (packets may be missing).
    Loss,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    Acq,
    Cma,
    Freq,
    Trial,
    Locked,
}

/// What the demodulator reports.
#[derive(Clone, Debug, Default)]
pub struct DvbcStatus {
    /// 0 searching, 1 converging, 2 locked.
    pub state: u8,
    pub cfo_hz: f64,
    pub mer_db: f32,
    pub qam: Option<usize>,
    pub symbol_rate: f64,
    pub symbol_rate_measured: f64,
    pub symbol_rate_manual: bool,
    pub width_hz: f64,
    pub inverted: bool,
    pub clock_ppm: f64,
    pub rs_clean: u64,
    pub rs_corrected: u64,
    pub rs_failed: u64,
    pub packets: u64,
    pub packets_bad: u64,
    pub reacquisitions: u64,
    pub pre_rs_byte_err: f64,
    pub note: String,
}

/// Sync bytes at 204-byte spacing in a bit stream (one bit per byte): the bit offset of the first, or None.
fn find_sync(bits: &[u8]) -> Option<usize> {
    let nbytes = bits.len() / 8;
    if nbytes < 204 * SYNC_BLOCKS + 8 {
        return None;
    }
    let blocks = (nbytes - 8) / 204;
    let mut by = vec![0u8; nbytes];
    let mut best = None;
    let mut best_score = 0usize;
    for off in 0..8 {
        for (i, b) in by.iter_mut().enumerate().take(nbytes - 1) {
            let mut v = 0u8;
            for k in 0..8 {
                v = (v << 1) | (bits[off + 8 * i + k] & 1);
            }
            *b = v;
        }
        for p in 0..204 {
            let (mut sc, mut b8) = (0, 0);
            for j in 0..blocks {
                let v = by[p + 204 * j];
                sc += (v == 0x47 || v == 0xB8) as usize;
                b8 += (v == 0xB8) as usize;
            }
            if b8 > 0 && sc > best_score {
                best_score = sc;
                best = Some(off + 8 * p);
            }
        }
    }
    if best_score * 10 >= blocks * 8 {
        best
    } else {
        None
    }
}

fn wrap(a: f64) -> f64 {
    if a > PI {
        a - 2.0 * PI
    } else if a < -PI {
        a + 2.0 * PI
    } else {
        a
    }
}

pub struct DvbcDemod {
    fs: f64,
    manual_rs: f64,
    qam_set: Option<usize>,
    annex_c: bool,
    pub stage: Stage,
    processed: u64,
    acq: Vec<Complex32>,
    cfo_coarse: f64,
    rs: f64,
    rs_measured: f64,
    width: f64,
    rs_nominal: f64,
    used_manual: bool,
    fail_cycles: usize,
    note: String,
    /// Spectrum of the input (dB, 0 at the peak), centred: 1024 bins.
    pub psd: Vec<f32>,
    // front end
    nco_ph: f64,
    nco_step: f64,
    dc: (f64, f64),
    hb: Vec<Complex32>,
    tau: f64,
    sps: f64,
    k: usize,
    taps: Vec<f32>,
    tnu: f64,
    strobe: bool,
    prev_strobe: Complex32,
    mid: Complex32,
    agc_p: f64,
    agc_n: u64,
    // equaliser
    u: [Complex32; 2 * TAPS],
    upos: usize,
    adapt_tick: bool,
    w: [Complex32; TAPS],
    w_cma: [Complex32; TAPS],
    stage_syms: u64,
    theta: f64,
    nu: f64,
    nu0: f64,
    theta0: f64,
    zbuf: Vec<Complex32>,
    qam: usize,
    trial_orders: Vec<usize>,
    trial_idx: usize,
    inv: bool,
    dm: [Demapper; 2],
    tb: [Vec<u8>; 2],
    err_p: f64,
    sig_p: f64,
    /// Recent symbols after the equaliser and carrier loop (at most 2048).
    pub cells: Vec<Complex32>,
    cell_pos: usize,
    ph_buf: Vec<Complex32>,
    epoch: u64,
    // outer decoder
    bits: Vec<u8>,
    after: Vec<u8>,
    deint: ConvInterleaver,
    warm: u32,
    group_idx: usize,
    consec_bad: u32,
    resync: bool,
    bad_resyncs: u32,
    rs_bits: Vec<u8>,
    have_group: bool,
    rs_clean: u64,
    rs_corr: u64,
    rs_fail: u64,
    packets: u64,
    packets_bad: u64,
    reacq: u64,
    byte_err: f64,
    lost: bool,
    /// Log lines (taken by the caller).
    pub log: Vec<String>,
}

impl DvbcDemod {
    pub fn new(fs: f64) -> Self {
        DvbcDemod {
            fs: if fs.is_finite() && fs > 0.0 { fs } else { 10e6 },
            manual_rs: 0.0,
            qam_set: None,
            annex_c: false,
            stage: Stage::Acq,
            processed: 0,
            acq: Vec::new(),
            cfo_coarse: 0.0,
            rs: 0.0,
            rs_measured: 0.0,
            width: 0.0,
            rs_nominal: 0.0,
            used_manual: false,
            fail_cycles: 0,
            note: String::new(),
            psd: Vec::new(),
            nco_ph: 0.0,
            nco_step: 0.0,
            dc: (0.0, 0.0),
            hb: Vec::new(),
            tau: 0.0,
            sps: 1.44,
            k: 12,
            taps: Vec::new(),
            tnu: 0.0,
            strobe: true,
            prev_strobe: Complex32::new(0.0, 0.0),
            mid: Complex32::new(0.0, 0.0),
            agc_p: 0.0,
            agc_n: 0,
            u: [Complex32::new(0.0, 0.0); 2 * TAPS],
            upos: 0,
            adapt_tick: false,
            w: [Complex32::new(0.0, 0.0); TAPS],
            w_cma: [Complex32::new(0.0, 0.0); TAPS],
            stage_syms: 0,
            theta: 0.0,
            nu: 0.0,
            nu0: 0.0,
            theta0: 0.0,
            zbuf: Vec::new(),
            qam: 2,
            trial_orders: Vec::new(),
            trial_idx: 0,
            inv: false,
            dm: [Demapper::new(2), Demapper::new(2)],
            tb: [Vec::new(), Vec::new()],
            err_p: 0.0,
            sig_p: 1.0,
            cells: Vec::new(),
            cell_pos: 0,
            ph_buf: Vec::new(),
            epoch: 0,
            bits: Vec::new(),
            after: Vec::new(),
            deint: ConvInterleaver::new(true),
            warm: 0,
            group_idx: 0,
            consec_bad: 0,
            resync: false,
            bad_resyncs: 0,
            rs_bits: Vec::new(),
            have_group: false,
            rs_clean: 0,
            rs_corr: 0,
            rs_fail: 0,
            packets: 0,
            packets_bad: 0,
            reacq: 0,
            byte_err: 0.0,
            lost: false,
            log: Vec::new(),
        }
    }

    /// The symbol rate to use (0 = measure it; a manual rate that does not lock gives way to the measured one).
    pub fn set_symbol_rate(&mut self, hz: f64) {
        let hz = if hz.is_finite() && hz > 0.0 { hz } else { 0.0 };
        if hz != self.manual_rs {
            self.manual_rs = hz;
            self.reset();
        }
    }
    pub fn set_qam(&mut self, q: Option<usize>) {
        let q = q.map(|v| v.min(4));
        if q != self.qam_set {
            self.qam_set = q;
            self.reset();
        }
    }
    pub fn set_annex_c(&mut self, c: bool) {
        if c != self.annex_c {
            self.annex_c = c;
            self.reset();
        }
    }

    pub fn reset(&mut self) {
        let (fs, m, q, c) = (self.fs, self.manual_rs, self.qam_set, self.annex_c);
        let reacq = self.reacq;
        *self = DvbcDemod::new(fs);
        self.manual_rs = m;
        self.qam_set = q;
        self.annex_c = c;
        self.reacq = reacq;
    }

    pub fn locked(&self) -> bool {
        self.stage == Stage::Locked
    }

    fn mer(&self) -> f32 {
        if self.err_p > 0.0 {
            (10.0 * (self.sig_p / self.err_p).log10()) as f32
        } else {
            0.0
        }
    }

    fn log(&mut self, s: String) {
        if self.log.len() < 64 {
            self.log.push(s);
        }
    }

    fn cn(&self) -> &'static Constellation {
        constellation(self.qam)
    }

    // ---------------------------------------------------------------- acquisition
    fn analyse(&mut self) {
        const N: usize = 4096;
        let mut f = Fft::new(N);
        let mut p = vec![0f64; N];
        let mut b = vec![Complex32::new(0.0, 0.0); N];
        let nb = self.acq.len() / N;
        for k in 0..nb {
            for i in 0..N {
                let wnd = 0.5 - 0.5 * (2.0 * PI * i as f64 / N as f64).cos();
                b[i] = self.acq[k * N + i] * wnd as f32;
            }
            f.forward(&mut b);
            for i in 0..N {
                p[(i + N / 2) % N] += b[i].norm_sqr() as f64;
            }
        }
        {
            // bridge the radio's DC spike
            let mut side = 0.0;
            for j in 4..=8 {
                side += p[N / 2 - j] + p[N / 2 + j];
            }
            side /= 10.0;
            if p[N / 2] > 4.0 * side {
                for j in N / 2 - 3..=N / 2 + 3 {
                    p[j] = side;
                }
            }
        }
        let mut sm = vec![0f64; N];
        for i in 0..N {
            let (mut s, mut c) = (0.0, 0);
            for j in i.saturating_sub(16)..(i + 17).min(N) {
                s += p[j];
                c += 1;
            }
            sm[i] = 10.0 * (s / c as f64 + 1e-30).log10();
        }
        let mx = sm[N / 20..N - N / 20]
            .iter()
            .cloned()
            .fold(f64::MIN, f64::max);
        let mn = sm.iter().cloned().fold(f64::MAX, f64::min);
        self.psd = vec![f32::MIN; N / 4];
        for i in 0..N {
            let v = (sm[i] - mx) as f32;
            self.psd[i / 4] = self.psd[i / 4].max(v);
        }
        if !(mx - mn >= 6.0) {
            self.note = "no carrier in the spectrum".into();
            self.fail_cycles += 1;
            return;
        }
        // width and centre from the area of the carrier over the floor
        let floor_lin = 10f64.powf(mn / 10.0);
        let mut top = Vec::new();
        let (mut area, mut mom) = (0.0, 0.0);
        for i in 0..N {
            if sm[i] < mn + 6.0 {
                continue;
            }
            let ex = 10f64.powf(sm[i] / 10.0) - floor_lin;
            area += ex;
            mom += ex * i as f64;
            if sm[i] > mx - 10.0 {
                top.push(ex);
            }
        }
        top.sort_by(|a, b| a.total_cmp(b));
        let (a0, a1) = (top.len() / 4, top.len() * 3 / 4);
        let plateau = top[a0..a1].iter().sum::<f64>() / (a1 - a0).max(1) as f64;
        let bin_hz = self.fs / N as f64;
        self.width = area / (plateau + 1e-30) * bin_hz;
        self.cfo_coarse = (mom / (area + 1e-30) - (N / 2) as f64) * bin_hz;
        {
            // neighbouring channels: the -10 dB edges of the carrier itself
            let roll_off = if self.annex_c { 0.13 } else { 0.15 };
            let k10 = 1.0 - roll_off + 2.0 * roll_off * (-0.8f64).acos() / PI;
            let half = 10.0 * (plateau + floor_lin).log10() - 10.0;
            let c0 = ((N / 2) as f64 + self.cfo_coarse / bin_hz).round();
            let c0 = if c0.is_finite() {
                c0.clamp(1.0, (N - 2) as f64) as usize
            } else {
                N / 2
            };
            if sm[c0] > half {
                let edge = |dir: isize| -> f64 {
                    let (mut i, mut below, mut last) = (c0 as isize, 0, c0 as isize);
                    while i + dir > 0 && i + dir < N as isize - 1 && below < 24 {
                        i += dir;
                        if sm[i as usize] > half {
                            below = 0;
                            last = i;
                        } else {
                            below += 1;
                        }
                    }
                    let a = sm[last as usize];
                    let b = sm[(last + dir) as usize];
                    last as f64 + dir as f64 * (a - half) / (a - b).max(1e-9)
                };
                let lo = edge(-1);
                let hi = edge(1);
                let w10 = (hi - lo) * bin_hz / k10;
                if w10 > 0.3e6 && w10 < 0.92 * self.width {
                    self.width = w10;
                    self.cfo_coarse = ((lo + hi) / 2.0 - (N / 2) as f64) * bin_hz;
                }
            }
        }
        // the symbol rate line of the squared envelope
        let mut g = Fft::new(ACQ_N);
        let mut pe = vec![0f64; ACQ_N];
        let mut e = vec![Complex32::new(0.0, 0.0); ACQ_N];
        for k in 0..ACQ_BLOCKS {
            let blk = &self.acq[k * ACQ_N..(k + 1) * ACQ_N];
            let mean = blk.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / ACQ_N as f64;
            for (o, v) in e.iter_mut().zip(blk) {
                *o = Complex32::new((v.norm_sqr() as f64 - mean) as f32, 0.0);
            }
            g.forward(&mut e);
            for (a, v) in pe.iter_mut().zip(&e) {
                *a += v.norm_sqr() as f64;
            }
        }
        let bin_e = self.fs / ACQ_N as f64;
        let mut cands: Vec<f64> = Vec::new();
        {
            let b0 = (0.3e6 / bin_e) as usize;
            let b1 = ACQ_N / 2 - 2;
            let mut cs = vec![0f64; ACQ_N / 2 + 1];
            for i in 0..ACQ_N / 2 {
                cs[i + 1] = cs[i] + pe[i];
            }
            const R: usize = 256;
            let mut ratio = vec![0f64; ACQ_N / 2];
            for i in b0..b1 {
                let l = i.saturating_sub(R);
                let h = (i + R).min(ACQ_N / 2);
                let bg = (cs[h] - cs[l] - pe[i]) / (h - l - 1) as f64;
                ratio[i] = pe[i] / (bg + 1e-30);
            }
            let mut fit: Vec<(f64, f64)> = Vec::new();
            for i in b0 + 1..b1 - 1 {
                if ratio[i] < 30.0 || pe[i] < pe[i - 1] || pe[i] < pe[i + 1] {
                    continue;
                }
                let (a, m, c) = (pe[i - 1].sqrt(), pe[i].sqrt(), pe[i + 1].sqrt());
                let den = a - 2.0 * m + c;
                let d = if den.abs() > 1e-30 {
                    0.5 * (a - c) / den
                } else {
                    0.0
                };
                let fl = (i as f64 + d) * bin_e;
                for c in [fl, self.fs - fl, self.fs + fl] {
                    if (c - self.width).abs() < 0.2 * self.width && c < self.fs * 0.95 {
                        let mut r = ratio[i];
                        if STD_RATES.iter().any(|s| (c / s - 1.0).abs() < 3e-4) {
                            r *= 1000.0;
                        }
                        fit.push((r, c));
                    }
                }
            }
            fit.sort_by(|a, b| b.0.total_cmp(&a.0));
            cands.extend(fit.iter().take(8).map(|f| f.1));
            let mut near: Vec<f64> = STD_RATES
                .iter()
                .cloned()
                .filter(|r| (r - self.width).abs() < 0.15 * self.width && *r < self.fs * 0.95)
                .collect();
            near.sort_by(|x, y| (x - self.width).abs().total_cmp(&(y - self.width).abs()));
            for r in near {
                if !cands.iter().any(|c| (c / r - 1.0).abs() < 3e-4) {
                    cands.push(r);
                }
            }
            if cands.is_empty() {
                cands.push(self.width);
            }
        }
        let man = self.manual_rs;
        if man > 0.0 && (self.fail_cycles < 2 || self.fail_cycles.is_multiple_of(2)) {
            self.rs = man;
            self.used_manual = true;
            self.rs_measured = cands[0];
            if self.fail_cycles >= 2 {
                self.note = if (self.rs_measured / man - 1.0).abs() > 0.01 {
                    "no lock at the manual symbol rate (the measured one differs: check it)".into()
                } else {
                    "no lock at the manual symbol rate: the signal may be too weak or noisy for this QAM order".into()
                };
            }
        } else {
            self.used_manual = false;
            let idx = if man > 0.0 {
                (self.fail_cycles.saturating_sub(2)) / 2
            } else {
                self.fail_cycles
            };
            self.rs = cands[idx % cands.len()];
            self.rs_measured = self.rs;
        }
        self.rs_nominal = self.rs;
        if !(self.rs >= 0.5e6 && self.rs <= self.fs * 0.95) {
            self.note = "symbol rate not usable for this input rate".into();
            self.fail_cycles += 1;
            return;
        }
        self.start_front();
        let m = format!(
            "carrier {:+.1} kHz, width {:.3} MHz, symbol rate line {:.4} Msym/s, using {:.4} Msym/s{}",
            self.cfo_coarse / 1e3,
            self.width / 1e6,
            self.rs_measured / 1e6,
            self.rs / 1e6,
            if self.used_manual { " (manual)" } else { "" }
        );
        self.log(m);
        self.stage = Stage::Cma;
        self.stage_syms = 0;
    }

    fn start_front(&mut self) {
        let beta = if self.annex_c { 0.13 } else { 0.15 };
        self.sps = self.fs / self.rs;
        self.k = (8.0f64 * self.sps).ceil() as usize;
        let l = 2 * self.k;
        self.taps = vec![0f32; PHASES * l];
        for p in 0..PHASES {
            for j in 0..l {
                self.taps[p * l + j] = rrc(
                    (p as f64 / PHASES as f64 + self.k as f64 - 1.0 - j as f64) / self.sps,
                    beta,
                ) as f32;
            }
        }
        self.nco_step = -2.0 * PI * self.cfo_coarse / self.fs;
        self.hb.clear();
        self.tau = self.k as f64;
        self.tnu = 0.0;
        self.strobe = true;
        self.agc_p = 0.0;
        self.agc_n = 0;
        self.u = [Complex32::new(0.0, 0.0); 2 * TAPS];
        self.upos = 0;
        self.w = [Complex32::new(0.0, 0.0); TAPS];
        self.w[MAIN] = Complex32::new(1.0, 0.0);
        self.zbuf.clear();
        self.ph_buf.clear();
        self.theta = 0.0;
        self.nu = 0.0;
    }

    fn back_to_acq(&mut self) {
        self.fail_cycles += 1;
        self.reacq += 1;
        self.stage = Stage::Acq;
        self.acq.clear();
        self.ph_buf.clear();
        self.zbuf.clear();
        self.epoch += 1;
    }

    // ---------------------------------------------------------------- per symbol
    fn on_symbol(&mut self, out: &mut Vec<RxOut>) {
        let win = &self.u[self.upos..self.upos + TAPS];
        let mut z = Complex32::new(0.0, 0.0);
        for (a, b) in self.w.iter().zip(win) {
            z += a * b;
        }
        self.stage_syms += 1;
        let mu = if self.stage_syms < 120_000 {
            4e-4f32
        } else if self.stage_syms < 250_000 {
            1e-4
        } else {
            3e-5
        };
        if self.stage == Stage::Cma || self.stage == Stage::Freq {
            if self.stage == Stage::Cma {
                let e = z * (z.norm_sqr() - 1.36) * mu;
                for (w, x) in self.w.iter_mut().zip(win) {
                    *w -= e * x.conj();
                }
                if self.stage_syms >= CMA_SYMS {
                    self.stage = Stage::Freq;
                    self.stage_syms = 0;
                    self.zbuf.clear();
                }
            } else {
                self.zbuf.push(z);
                if self.zbuf.len() == FREQ_B * FREQ_N {
                    self.estimate_freq();
                }
            }
            return;
        }
        // decision directed
        let rot = Complex32::new(self.theta.cos() as f32, -(self.theta.sin() as f32));
        let zr = z * rot;
        let c = self.cn();
        let d = c.pts[c.decide(zr)];
        let err = zr - d;
        let locked = self.stage == Stage::Locked;
        let mud = if locked { 1.5e-4f32 } else { 3e-4 };
        let eb = err * rot.conj();
        self.adapt_tick = !self.adapt_tick;
        if !locked || self.adapt_tick {
            let step = eb * if locked { 2.0 * mud } else { mud };
            for (w, x) in self.w.iter_mut().zip(win) {
                *w -= step * x.conj();
            }
        }
        let ph = (zr * d.conj()).im as f64 / (d.norm_sqr() as f64 + 1e-9);
        self.theta = wrap(self.theta + self.nu + 0.01 * ph);
        self.nu += 1e-5 * ph;
        self.ph_buf.push(zr);
        if self.ph_buf.len() >= PH_BLOCK + 2 * PH_MARGIN {
            self.smooth_phase(out);
        }
    }

    /// The phase of every symbol measured again from its neighbours' decisions (both sides, itself left out), three
    /// times over, before the symbols are decided for the outer decoder (phase noise of real tuners).
    fn smooth_phase(&mut self, out: &mut Vec<RxOut>) {
        let c = self.cn();
        let n = self.ph_buf.len();
        let p = std::mem::take(&mut self.ph_buf);
        let mut o = p.clone();
        let mut g = vec![Complex32::new(0.0, 0.0); n];
        let h = PH_KW.len();
        for _ in 0..3 {
            for i in 0..n {
                let d = c.pts[c.decide(o[i])];
                g[i] = p[i] * d.conj();
            }
            for i in 0..n {
                let mut a = Complex32::new(0.0, 0.0);
                for k in 1..=h {
                    if i >= k {
                        a += g[i - k] * PH_KW[k - 1];
                    }
                    if i + k < n {
                        a += g[i + k] * PH_KW[k - 1];
                    }
                }
                let a2 = a.norm_sqr();
                o[i] = if a2 > 0.0 {
                    p[i] * a.conj() / a2.sqrt()
                } else {
                    p[i]
                };
            }
        }
        let epoch = self.epoch;
        for &zr in &o[PH_MARGIN..PH_MARGIN + PH_BLOCK] {
            self.decided(zr, out);
            if self.epoch != epoch {
                return; // a stage change dropped the block
            }
        }
        self.ph_buf = p;
        self.ph_buf.drain(..PH_BLOCK);
    }

    fn decided(&mut self, zr: Complex32, out: &mut Vec<RxOut>) {
        let c = self.cn();
        let sym = c.decide(zr);
        let d = c.pts[sym];
        self.err_p = 0.999 * self.err_p + 0.001 * (zr - d).norm_sqr() as f64;
        self.sig_p = 0.999 * self.sig_p + 0.001 * d.norm_sqr() as f64;
        if self.cells.len() < 2048 {
            self.cells.push(zr);
        } else {
            self.cells[self.cell_pos] = zr;
            self.cell_pos = (self.cell_pos + 1) % 2048;
        }
        match self.stage {
            Stage::Trial => {
                if self.stage_syms > DD_SYMS {
                    self.dm[0].push(sym, &mut self.tb[0]);
                    self.dm[1].push(c.decide(zr.conj()), &mut self.tb[1]);
                    if self.tb[0].len() >= 8 * 204 * (SYNC_BLOCKS + 2) {
                        self.trial_check();
                    }
                }
            }
            Stage::Locked => {
                let s = if self.inv { c.decide(zr.conj()) } else { sym };
                self.dm[0].push(s, &mut self.bits);
                if self.bits.len() >= 8 * 204 * 12 {
                    self.outer(out);
                }
            }
            _ => {}
        }
    }

    fn estimate_freq(&mut self) {
        let mut f = Fft::new(FREQ_N);
        let mut v = vec![Complex32::new(0.0, 0.0); FREQ_N];
        let mut pw = vec![0f32; FREQ_N];
        for b in 0..FREQ_B {
            for i in 0..FREQ_N {
                let a = self.zbuf[b * FREQ_N + i] * self.zbuf[b * FREQ_N + i];
                v[i] = a * a;
            }
            f.forward(&mut v);
            for i in 0..FREQ_N {
                pw[i] += v[i].norm_sqr();
            }
        }
        let mut bi = 0;
        let mut bv = 0f32;
        for (i, &p) in pw.iter().enumerate() {
            if p > bv {
                bv = p;
                bi = i;
            }
        }
        let a = pw[(bi + FREQ_N - 1) % FREQ_N].sqrt() as f64;
        let m = pw[bi].sqrt() as f64;
        let cc = pw[(bi + 1) % FREQ_N].sqrt() as f64;
        let dd = 0.5 * (a - cc) / (a - 2.0 * m + cc);
        let k = if bi > FREQ_N / 2 {
            bi as f64 - FREQ_N as f64
        } else {
            bi as f64
        } + dd;
        self.nu0 = 2.0 * PI * k / FREQ_N as f64 / 4.0;
        let mut acc = Complex32::new(0.0, 0.0);
        let o = (FREQ_B - 1) * FREQ_N;
        for i in 0..FREQ_N {
            let a2 = self.zbuf[o + i] * self.zbuf[o + i];
            acc += a2 * a2 * Complex32::from_polar(1.0, (-4.0 * self.nu0 * i as f64) as f32);
        }
        self.theta0 = (acc.arg() as f64 - PI) / 4.0 + self.nu0 * FREQ_N as f64;
        if !self.nu0.is_finite() || !self.theta0.is_finite() {
            self.back_to_acq();
            return;
        }
        // move the frequency into the mixer
        {
            let dhz = self.nu0 * self.rs / (1.0 + self.tnu) / (2.0 * PI);
            let dw = -2.0 * PI * dhz / self.fs;
            let n0 = self.tau.floor().max(0.0) as usize;
            for k in n0..self.hb.len() {
                self.hb[k] *= Complex32::from_polar(1.0, (dw * (k - n0) as f64) as f32);
            }
            self.nco_ph =
                (self.nco_ph + dw * (self.hb.len().saturating_sub(n0)) as f64).rem_euclid(2.0 * PI);
            self.cfo_coarse += dhz;
            self.nco_step = -2.0 * PI * self.cfo_coarse / self.fs;
            self.nu0 = 0.0;
        }
        self.w_cma = self.w;
        self.zbuf.clear();
        self.trial_orders = match self.qam_set {
            Some(q) => vec![q],
            None => vec![4, 2, 0, 3, 1],
        };
        self.trial_idx = 0;
        self.start_trial();
    }

    fn start_trial(&mut self) {
        self.qam = self.trial_orders[self.trial_idx];
        self.w = self.w_cma;
        self.theta = self.theta0;
        self.nu = self.nu0;
        self.dm = [Demapper::new(self.qam), Demapper::new(self.qam)];
        self.tb[0].clear();
        self.tb[1].clear();
        self.err_p = 0.0;
        self.sig_p = 1.0;
        self.ph_buf.clear();
        self.epoch += 1;
        self.stage = Stage::Trial;
        self.stage_syms = 0;
    }

    fn trial_check(&mut self) {
        for v in 0..2 {
            let Some(off) = find_sync(&self.tb[v]) else {
                continue;
            };
            self.inv = v == 1;
            self.bits = self.tb[v][off..].to_vec();
            self.tb[0].clear();
            self.tb[1].clear();
            self.dm[0] = self.dm[v].clone();
            self.restart_outer();
            self.stage = Stage::Locked;
            self.fail_cycles = 0;
            self.note.clear();
            let m = format!(
                "{} locked{}, {:.4} Msym/s, MER {:.1} dB",
                qam_name(self.qam),
                if self.inv { " (spectrum inverted)" } else { "" },
                self.rs / (1.0 + self.tnu) / 1e6,
                self.mer()
            );
            self.log(m);
            return;
        }
        let m = format!(
            "no sync as {}: MER {:.1} dB, clock {:+.0} ppm, carrier {:+.0} Hz",
            qam_name(self.qam),
            self.mer(),
            -self.tnu * 1e6,
            self.nu * self.rs / (2.0 * PI)
        );
        self.log(m);
        self.trial_idx += 1;
        if self.trial_idx < self.trial_orders.len() {
            self.start_trial();
            return;
        }
        self.back_to_acq();
    }

    fn restart_outer(&mut self) {
        self.deint = ConvInterleaver::new(true);
        self.warm = 12;
        self.have_group = false;
        self.after.clear();
        self.consec_bad = 0;
        self.resync = false;
        self.rs_bits.clear();
    }

    fn outer(&mut self, out: &mut Vec<RxOut>) {
        if self.resync {
            self.rs_bits.append(&mut self.bits);
            if self.rs_bits.len() < 8 * 204 * (SYNC_BLOCKS + 4) {
                return;
            }
            self.resync = false;
            let Some(off) = find_sync(&self.rs_bits) else {
                self.rs_bits.clear();
                self.lost = true;
                return;
            };
            self.bits = self.rs_bits[off..].to_vec();
            self.rs_bits.clear();
            self.restart_outer();
            self.bad_resyncs += 1;
            if self.bad_resyncs > 3 {
                self.lost = true;
                return;
            }
            self.log("bytes re-aligned without losing the lock".into());
            out.push(RxOut::Loss);
        }
        let nb = self.bits.len() / 8 / 12 * 12;
        if nb == 0 {
            return;
        }
        let mut by = vec![0u8; nb];
        for (i, b) in by.iter_mut().enumerate() {
            let mut v = 0u8;
            for k in 0..8 {
                v = (v << 1) | self.bits[8 * i + k];
            }
            *b = v;
        }
        self.bits.drain(..nb * 8);
        self.deint.process(&mut by);
        self.after.extend_from_slice(&by);
        let ks = dispersal();
        let mut pos = 0;
        let (mut fixed, mut blocks_now) = (0u64, 0u64);
        while self.after.len() - pos >= 204 {
            let mut blk = [0u8; 204];
            blk.copy_from_slice(&self.after[pos..pos + 204]);
            pos += 204;
            if self.warm > 0 {
                self.warm -= 1;
                continue;
            }
            let r = RS.decode(&mut blk, true);
            blocks_now += 1;
            let mut pkt = [0u8; 188];
            pkt.copy_from_slice(&blk[..188]);
            if r < 0 {
                self.rs_fail += 1;
                self.consec_bad += 1;
            } else {
                self.consec_bad = 0;
                self.bad_resyncs = 0;
                if r == 0 {
                    self.rs_clean += 1;
                } else {
                    self.rs_corr += 1;
                    fixed += r as u64;
                }
            }
            if r >= 0 && pkt[0] == 0xB8 {
                self.group_idx = 0;
                self.have_group = true;
            } else if self.have_group {
                self.group_idx = (self.group_idx + 1) % 8;
            }
            if self.have_group && self.consec_bad < 8 {
                let key = &ks[self.group_idx];
                pkt[0] = 0x47;
                for j in 1..188 {
                    pkt[j] ^= key[j];
                }
                if r < 0 {
                    pkt[1] |= 0x80;
                    self.packets_bad += 1;
                }
                self.packets += 1;
                out.push(RxOut::Packet(pkt));
            }
            if self.consec_bad >= RESYNC_BAD && !self.resync {
                // the frame position has probably moved: look for it before giving the lock up
                self.resync = true;
                self.rs_bits.clear();
                self.bits.clear();
                self.after.clear();
                self.have_group = false;
                return;
            }
        }
        self.after.drain(..pos);
        if blocks_now > 0 {
            self.byte_err = 0.9 * self.byte_err + 0.1 * (fixed as f64 / (blocks_now * 204) as f64);
        }
    }

    fn handle_lost(&mut self, out: &mut Vec<RxOut>) {
        self.lost = false;
        self.log("lost the stream, searching again".into());
        self.reacq += 1;
        self.bits.clear();
        self.after.clear();
        self.have_group = false;
        self.resync = false;
        self.bad_resyncs = 0;
        self.rs_bits.clear();
        self.stage = Stage::Cma;
        self.stage_syms = 0;
        self.ph_buf.clear();
        self.epoch += 1;
        out.push(RxOut::Loss);
    }

    /// Feed input samples; packets go to `out`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<RxOut>) {
        let mut i = 0;
        while i < x.len() {
            if self.stage == Stage::Acq {
                let need = ACQ_N * ACQ_BLOCKS - self.acq.len();
                let take = need.min(x.len() - i);
                self.acq.extend(x[i..i + take].iter().map(|v| clean(*v)));
                i += take;
                self.processed += take as u64;
                if self.acq.len() == ACQ_N * ACQ_BLOCKS {
                    self.analyse();
                    self.acq.clear();
                }
                continue;
            }
            if self.lost && self.stage == Stage::Locked {
                self.handle_lost(out);
            }
            let take = (x.len() - i).min(16384);
            let (sr, si) = (self.nco_step.cos(), self.nco_step.sin());
            let (mut pr, mut pi) = (self.nco_ph.cos(), self.nco_ph.sin());
            const DC_A: f64 = 1e-4;
            for (k, v) in x[i..i + take].iter().enumerate() {
                let v = clean(*v);
                self.dc.0 += DC_A * (v.re as f64 - self.dc.0);
                self.dc.1 += DC_A * (v.im as f64 - self.dc.1);
                let xd = Complex32::new(
                    (v.re as f64 - self.dc.0) as f32,
                    (v.im as f64 - self.dc.1) as f32,
                );
                self.hb.push(xd * Complex32::new(pr as f32, pi as f32));
                let nr = pr * sr - pi * si;
                pi = pr * si + pi * sr;
                pr = nr;
                if k & 255 == 255 {
                    let g = 1.0 / (pr * pr + pi * pi).sqrt();
                    pr *= g;
                    pi *= g;
                }
            }
            self.nco_ph = pi.atan2(pr);
            i += take;
            self.processed += take as u64;
            let l = 2 * self.k;
            while self.stage != Stage::Acq && self.tau + self.k as f64 + 1.0 < self.hb.len() as f64
            {
                let fl = self.tau.floor();
                let p = (((self.tau - fl) * PHASES as f64) as usize).min(PHASES - 1);
                let h = &self.taps[p * l..p * l + l];
                let s0 = fl as usize + 1 - self.k;
                let s = &self.hb[s0..s0 + l];
                let (mut re, mut im) = (0f32, 0f32);
                for (a, b) in h.iter().zip(s) {
                    re += a * b.re;
                    im += a * b.im;
                }
                let mut y = Complex32::new(re, im);
                let pw = y.norm_sqr() as f64;
                self.agc_n += 1;
                self.agc_p = if self.agc_n < 1000 {
                    self.agc_p + (pw - self.agc_p) / self.agc_n as f64
                } else {
                    self.agc_p + 2e-5 * (pw - self.agc_p)
                };
                y *= (1.0 / (self.agc_p + 1e-20).sqrt()) as f32;
                self.u[self.upos] = y;
                self.u[self.upos + TAPS] = y;
                self.upos = (self.upos + 1) % TAPS;
                let mut adv = self.sps / 2.0 * (1.0 + self.tnu);
                if self.strobe {
                    let e = ((y - self.prev_strobe) * self.mid.conj()).re;
                    if !e.is_finite() || !self.agc_p.is_finite() {
                        self.log("the signal overflowed the loops: starting again".into());
                        self.reset();
                        break;
                    }
                    self.prev_strobe = y;
                    adv = (adv - 0.01 * e as f64 * self.sps / 2.0).max(0.1 * self.sps);
                    self.tnu = (self.tnu - 3e-7 * e as f64).clamp(-3e-3, 3e-3);
                    self.on_symbol(out);
                } else {
                    self.mid = y;
                }
                self.strobe = !self.strobe;
                self.tau += adv;
                if self.stage == Stage::Acq {
                    break;
                }
            }
            if self.stage == Stage::Acq {
                self.hb.clear();
                continue;
            }
            let drop = (self.tau.floor() - self.k as f64 - 4.0).max(0.0) as usize;
            if drop > 32768 {
                self.hb.drain(..drop);
                self.tau -= drop as f64;
            }
        }
        if self.lost && self.stage == Stage::Locked {
            self.handle_lost(out);
        }
    }

    pub fn status(&self) -> DvbcStatus {
        let rs_now = self.rs / (1.0 + self.tnu);
        let dd = matches!(self.stage, Stage::Trial | Stage::Locked);
        DvbcStatus {
            state: match self.stage {
                Stage::Locked => 2,
                Stage::Acq => 0,
                _ => 1,
            },
            cfo_hz: self.cfo_coarse
                + if dd {
                    self.nu * rs_now / (2.0 * PI)
                } else {
                    0.0
                },
            mer_db: if dd { self.mer() } else { 0.0 },
            qam: dd.then_some(self.qam),
            symbol_rate: if self.stage == Stage::Acq {
                0.0
            } else {
                rs_now
            },
            symbol_rate_measured: self.rs_measured,
            symbol_rate_manual: self.used_manual,
            width_hz: self.width,
            inverted: self.inv && self.stage == Stage::Locked,
            clock_ppm: if self.rs_nominal > 0.0 {
                (rs_now / self.rs_nominal - 1.0) * 1e6
            } else {
                0.0
            },
            rs_clean: self.rs_clean,
            rs_corrected: self.rs_corr,
            rs_failed: self.rs_fail,
            packets: self.packets,
            packets_bad: self.packets_bad,
            reacquisitions: self.reacq,
            pre_rs_byte_err: self.byte_err,
            note: self.note.clone(),
        }
    }
}
