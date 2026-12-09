// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FY-3 AHRPT and MPT receiver (port of core/src/fy3/fy3_rx.cpp). The channel coding and the
// instrument frame layouts follow SatDump's fengyun3 plug-in (GPL-3.0-or-later); see THIRD_PARTY.md.
//
// Chain: the symbol rate measured when it is not set (the line at the symbol rate in the spectrum of
// the signal's power), the QPSK demodulator (crate::demod), two independent K = 7 Viterbi decoders
// whose pair alignment and polarity are found from the path metrics, the differential decoder, the
// sync word under the eight arrangements of the rails (all eight keep watching, so a quarter-turn
// slip of the carrier costs a few frames), Reed-Solomon, virtual channels, instruments, pictures.

use super::*;

/// The lowest input rate a symbol rate runs at (below the whole width of the signal the skirts are cut).
pub fn work_rate(rs: f64) -> f64 {
    rs * 1.06
}

pub(super) fn presets(product: u8) -> &'static [Preset] {
    if product == 1 {
        &MPT_PRESETS
    } else {
        &AHRPT_PRESETS
    }
}

/// The candidate symbol rates (and roll-offs) of the automatic search that the sample rate fits.
pub(super) fn candidates(product: u8, rate: f64) -> Vec<(f64, f64)> {
    let mut v: Vec<(f64, f64)> = Vec::new();
    for p in presets(product) {
        if rate >= work_rate(p.rs) && !v.iter().any(|c| c.0 == p.rs) {
            v.push((p.rs, p.alpha));
        }
    }
    v
}

impl RateMeter {
    pub(super) fn new() -> Self {
        RateMeter {
            fft: FftPlanner::<f32>::new().plan_fft_forward(RATE_N),
            buf: Vec::with_capacity(RATE_N),
            psd: vec![0.0; RATE_N / 2],
            fill: 0,
            blocks: 0,
        }
    }
    /// One sample; true when enough blocks are summed.
    pub(super) fn push(&mut self, x: Complex32) -> bool {
        self.buf.push(Complex::new(x.norm_sqr(), 0.0));
        self.fill += 1;
        if self.fill < RATE_N {
            return false;
        }
        self.fill = 0;
        let mean = self.buf.iter().map(|c| c.re as f64).sum::<f64>() / RATE_N as f64;
        for (i, c) in self.buf.iter_mut().enumerate() {
            let w = 0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / RATE_N as f64).cos();
            *c = Complex::new(((c.re as f64 - mean) * w) as f32, 0.0);
        }
        self.fft.process(&mut self.buf);
        for (p, c) in self.psd.iter_mut().zip(&self.buf) {
            let v = c.norm_sqr() as f64;
            if v.is_finite() {
                *p += v;
            }
        }
        self.buf.clear();
        self.blocks += 1;
        self.blocks >= RATE_BLOCKS
    }
    /// The candidate whose line stands clearest (ratio over the floor > 2.5): its rate (snapped to the
    /// candidate within 0.3 %), its roll-off and the ratio.
    pub(super) fn result(&self, rate: f64, cands: &[(f64, f64)]) -> Option<(f64, f64, f64)> {
        let bin = rate / RATE_N as f64;
        let half = RATE_N / 2;
        let mut best: Option<(f64, f64, f64)> = None;
        for &(r, a) in cands {
            if rate < 1.1 * r || r * 1.05 >= rate / 2.0 {
                continue;
            }
            let lo = ((r * 0.97 / bin).floor() as usize).max(2);
            let hi = ((r * 1.03 / bin).ceil() as usize).min(half - 2);
            if hi <= lo + 2 {
                continue;
            }
            let (mut pk, mut pv) = (lo, -1.0);
            for k in lo..=hi {
                if self.psd[k] > pv {
                    pv = self.psd[k];
                    pk = k;
                }
            }
            let fl0 = ((r * 0.5 / bin) as usize).max(2);
            let fl1 = ((r * 1.4 / bin) as usize).min(half - 1);
            let ex = ((r * 0.05 / bin) as usize).max(3);
            let (mut fl, mut cnt) = (0.0, 0usize);
            for k in fl0..=fl1 {
                if k.abs_diff(pk) > ex {
                    fl += self.psd[k];
                    cnt += 1;
                }
            }
            if cnt < 8 {
                continue;
            }
            let ratio = pv / (fl / cnt as f64).max(1e-30);
            let (l, m, u) = (self.psd[pk - 1], self.psd[pk], self.psd[pk + 1]);
            let den = l - 2.0 * m + u;
            let frac = if den < 0.0 {
                (0.5 * (l - u) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let meas = (pk as f64 + frac) * bin;
            let rs = if (meas - r).abs() < 0.003 * r {
                r
            } else {
                meas
            };
            if ratio > 2.5 && best.is_none_or(|b| ratio > b.2) {
                best = Some((rs, a, ratio));
            }
        }
        best
    }
}

impl Img {
    pub(super) fn new(inst: Inst) -> Self {
        Img {
            inst,
            pic: Picture::new(inst.key(), inst.name(), inst.width(), inst.kept(), MAX_ROWS),
            have_line: false,
            last_ms: 0,
            last_idx: 0,
            have_t: false,
            t0: 0.0,
            last_seg: -1,
            cur_scan: None,
        }
    }
    /// The place of a scan (MERSI) or a line (MWRI) from its time, `period` seconds apart.
    pub(super) fn place_by_time(&mut self, time: f64, period: f64) -> i64 {
        let seg = if time > 0.0 && self.have_t {
            let s = ((time - self.t0) / period).round() as i64;
            if s <= self.last_seg || s > self.last_seg + 400 {
                self.last_seg + 1
            } else {
                s
            }
        } else {
            if time > 0.0 {
                self.have_t = true;
                self.t0 = time - (self.last_seg + 1) as f64 * period;
            }
            self.last_seg + 1
        };
        self.last_seg = seg;
        seg
    }
}
