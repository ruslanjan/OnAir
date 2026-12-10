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
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_dvbt::dvbt::core::{ConvInterleaver, RS, dispersal};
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

mod analyse;
mod outer;
