// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAVB frame receiver, ported from `core/src/kavb/kavb_rx.cpp`. Input at 4 samples per symbol; carrier offsets within about +-0.025
//! symbol rates. Per frame: matched filter and a two-half preamble correlation (timing, coarse offset); the header tried on a grid of residual
//! frequencies (CRC-16 decides); a maximum-likelihood linear phase fit on the preamble and pilots; removal of the V-sweep (known from the sweep
//! index) before a second matched filter pass; a symbol-domain residual sweep cancellation; soft demapping, deinterleaving, LDPC and CRC-16 per
//! block; when a block fails, the residual sweep against the re-encoded output and a 7-tap decision-directed equaliser, each kept only if more
//! blocks pass.

use super::phy::*;
use crate::kris::{self, Demapper};
use num_complex::{Complex32, Complex64};
use std::f64::consts::TAU;
use std::sync::OnceLock;

const HALF: usize = RRC_SPAN * SPS / 2;
const DETECT_TH: f64 = 0.40;
/// Samples kept at most (a frame of profile A is under 40 000 samples).
const MAX_BUF: usize = 1 << 20;

#[derive(Clone, Debug, Default)]
pub struct RxBlock {
    pub ok: bool,
    pub bytes: Vec<u8>,
}

#[derive(Clone, Debug)]
pub struct RxFrame {
    pub hdr: FrameHeader,
    pub prof: Profile,
    pub blocks: Vec<RxBlock>,
    pub all_ok: bool,
    pub esn0_db: f64,
    pub cfo_hz: f64,
    pub eq_passes: usize,
    pub data_syms: Vec<Complex32>,
}

enum St {
    NeedMore,
    Reject,
    Ok(Box<RxFrame>, f64),
}

pub struct FrameRx {
    expected_sym_rate: f64,
    buf: Vec<Complex32>,
    mf: Vec<Complex32>,
    mf_done: usize,
    scan: usize,
    pub header_rejects: u64,
}

impl FrameRx {
    /// `expected_sym_rate` > 0: frames of another symbol rate are ignored.
    pub fn new(expected_sym_rate: f64) -> Self {
        FrameRx {
            expected_sym_rate,
            buf: Vec::new(),
            mf: Vec::new(),
            mf_done: 0,
            scan: 0,
            header_rejects: 0,
        }
    }

    fn compute_mf(&mut self) {
        let len = self.buf.len();
        self.mf.resize(len, Complex32::new(0.0, 0.0));
        let to = self.mf_done.max(len.saturating_sub(HALF));
        filter_range(&self.buf, &mut self.mf, self.mf_done, to);
        self.mf_done = to;
    }

    fn metric_at(&self, n: usize) -> (f64, Complex32, Complex32) {
        let zc = preamble();
        let (mut c1, mut c2) = (Complex32::new(0.0, 0.0), Complex32::new(0.0, 0.0));
        let mut e = 0f64;
        for (k, z) in zc.iter().enumerate() {
            let y = self.mf[n + k * SPS];
            e += f64::from(y.norm_sqr());
            if k < PREAMBLE_SYMS / 2 {
                c1 += y * z.conj();
            } else {
                c2 += y * z.conj();
            }
        }
        if e.is_nan() || e <= 1e-20 || !e.is_finite() {
            return (0.0, c1, c2);
        }
        let s = f64::from(c1.norm()) + f64::from(c2.norm());
        (s * s / (PREAMBLE_SYMS as f64 * e), c1, c2)
    }

    pub fn push(&mut self, iq: &[Complex32], out: &mut Vec<RxFrame>) {
        self.buf.extend(iq.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() && v.norm_sqr() < 1e12 {
                *v
            } else {
                Complex32::new(0.0, 0.0)
            }
        }));
        self.compute_mf();
        let pre_span = PREAMBLE_SYMS * SPS;
        loop {
            let last = self.mf_done.saturating_sub(pre_span + 16);
            let mut n0 = self.scan;
            let mut found = false;
            while n0 < last {
                if self.metric_at(n0).0 >= DETECT_TH {
                    found = true;
                    break;
                }
                n0 += 1;
            }
            if !found {
                self.scan = self.scan.max(last);
                break;
            }
            let (mut best, mut bm) = (n0, 0.0);
            for q in n0..=n0 + 8 {
                let m = self.metric_at(q).0;
                if m > bm {
                    bm = m;
                    best = q;
                }
            }
            let (m0, c1, c2) = self.metric_at(best);
            let mm = if best > 0 {
                self.metric_at(best - 1).0
            } else {
                0.0
            };
            let mp = self.metric_at(best + 1).0;
            let den = mm - 2.0 * m0 + mp;
            let dl = if den < -1e-9 {
                (0.5 * (mm - mp) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let t0 = best as f64 + dl;
            let f0 = f64::from((c2 * c1.conj()).arg()) / (TAU * (PREAMBLE_SYMS / 2) as f64);
            match self.try_frame(t0, f0) {
                St::NeedMore => {
                    self.scan = n0;
                    break;
                }
                St::Reject => {
                    self.header_rejects += 1;
                    self.scan = best + 16;
                }
                St::Ok(f, end) => {
                    out.push(*f);
                    self.scan = self.scan.max((end as usize).saturating_sub(16));
                }
            }
        }
        // drop what is behind; never keep more than MAX_BUF (a frame that never completes)
        let mut drop = self.scan.saturating_sub(400);
        if self.buf.len() > MAX_BUF {
            drop = drop.max(self.buf.len() - MAX_BUF / 2);
        }
        let drop = drop.min(self.mf_done);
        if drop > 0 {
            self.buf.drain(..drop);
            self.mf.drain(..drop);
            self.mf_done -= drop;
            self.scan = self.scan.saturating_sub(drop);
        }
    }
}

mod decode;
mod dsp;

use dsp::{cexpj, filter_range, interp, pilot_fit, solve};
