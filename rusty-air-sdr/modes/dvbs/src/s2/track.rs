// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-S2 frame tracker (after `core/src/dvbs/dvbs_s2rx.cpp`): follows the PLFRAMEs of a symbol stream from the
//! header the hunt found. Every header is looked for a few symbols either side of where the frame length puts it
//! (the symbol clock may slip), decoded (the code word of the frame before is the fallback for a noisy one) and its
//! 90 known symbols correct the carrier phase, frequency and amplitude; the data symbols are descrambled and their
//! phase is followed by a decision directed loop that the pilot blocks correct. The data symbols of every frame go
//! out as a [`Job`] for the FEC decoder.
//!
//! Before tracking starts, [`acquire`] fixes the carrier frequency to a few millionths of a radian per symbol: the
//! phase difference of two headers one frame apart gives it up to a multiple of 2 pi / L, and the multiple whose
//! hard decisions satisfy the most LDPC parity checks wins.

use super::hunt::HuntResult;
use super::ldpc::ldpc_for;
use super::phy::{self, Dims};
use rusty_air_sdr_core::Complex32;
use std::f32::consts::FRAC_1_SQRT_2;
use std::sync::Arc;

/// tanh for x >= 0 (a Padé form, error below 2 % of the slope: enough for a loop's soft decision).
#[inline]
fn fast_tanh(x: f32) -> f32 {
    if x >= 3.0 {
        1.0
    } else {
        let x2 = x * x;
        (x * (27.0 + x2) / (27.0 + 9.0 * x2)).min(1.0)
    }
}

/// e^{ja} for the small angles of a carrier loop (Taylor series; `from_polar` past 0.8 rad).
#[inline]
fn rot_small(a: f32) -> Complex32 {
    if a.abs() > 0.8 {
        return Complex32::from_polar(1.0, a);
    }
    let a2 = a * a;
    let c = 1.0 - a2 * (0.5 - a2 * (1.0 / 24.0 - a2 * (1.0 / 720.0)));
    let s = a * (1.0 - a2 * (1.0 / 6.0 - a2 * (1.0 / 120.0 - a2 * (1.0 / 5040.0))));
    Complex32::new(c, s)
}

/// One frame's data symbols, ready for the FEC decoder.
#[derive(Clone, Debug)]
pub struct Job {
    pub seq: u64,
    pub code: u8,
    pub dims: Dims,
    pub pilots: bool,
    /// The XFECFRAME symbols (descrambled, carrier corrected, unit scale).
    pub syms: Vec<Complex32>,
    /// Noise variance per real dimension.
    pub sigma2: f32,
    /// Symbols of the PLFRAME.
    pub frame_symbols: usize,
}

/// Counters of the tracker.
#[derive(Clone, Copy, Debug, Default)]
pub struct TrackStats {
    pub frames: u64,
    pub dummy: u64,
    pub header_bad: u64,
    pub timing_slips: u64,
    pub phase_jumps: u64,
    /// Modulation error ratio of the known symbols, dB.
    pub mer_db: f32,
    /// Carrier offset the loop follows, radians per symbol.
    pub omega: f64,
}

/// Grid lookup of the nearest and second nearest constellation points.
struct Nearest {
    grid: usize,
    lim: f32,
    scale: f32,
    pts: Vec<Complex32>,
    idx: Vec<(u8, u8)>,
}

impl Nearest {
    fn new(pts: &[Complex32]) -> Self {
        let grid = 128;
        let lim = 2.0f32;
        let scale = grid as f32 / (2.0 * lim);
        let mut idx = vec![(0u8, 0u8); grid * grid];
        for iy in 0..grid {
            for ix in 0..grid {
                let x = Complex32::new(
                    (ix as f32 + 0.5) / scale - lim,
                    (iy as f32 + 0.5) / scale - lim,
                );
                let mut d: Vec<(f32, usize)> = pts
                    .iter()
                    .enumerate()
                    .map(|(i, p)| ((x - p).norm_sqr(), i))
                    .collect();
                d.sort_by(|a, b| a.0.total_cmp(&b.0));
                idx[iy * grid + ix] = (d[0].1 as u8, d[1].1 as u8);
            }
        }
        Nearest {
            grid,
            lim,
            scale,
            pts: pts.to_vec(),
            idx,
        }
    }

    /// Index of the nearest point.
    #[inline]
    fn first(&self, x: Complex32) -> usize {
        let g = self.grid as i32;
        let ix = (((x.re + self.lim) * self.scale) as i32).clamp(0, g - 1) as usize;
        let iy = (((x.im + self.lim) * self.scale) as i32).clamp(0, g - 1) as usize;
        self.idx[iy * self.grid + ix].0 as usize
    }

    #[inline]
    fn two(&self, x: Complex32) -> (Complex32, Complex32) {
        let g = self.grid as i32;
        let ix = (((x.re + self.lim) * self.scale) as i32).clamp(0, g - 1) as usize;
        let iy = (((x.im + self.lim) * self.scale) as i32).clamp(0, g - 1) as usize;
        let (a, b) = self.idx[iy * self.grid + ix];
        (self.pts[a as usize], self.pts[b as usize])
    }
}

fn nearest_for(m: usize, rate: usize) -> Arc<Nearest> {
    use std::sync::{Mutex, OnceLock};
    static C: OnceLock<Mutex<Vec<(usize, usize, Arc<Nearest>)>>> = OnceLock::new();
    let key_rate = if m < 2 { 0 } else { rate };
    let c = C.get_or_init(|| Mutex::new(Vec::new()));
    if let Ok(g) = c.lock()
        && let Some(e) = g.iter().find(|e| e.0 == m && e.1 == key_rate)
    {
        return e.2.clone();
    }
    let n = Arc::new(Nearest::new(phy::constellation(m, key_rate)));
    if let Ok(mut g) = c.lock() {
        g.push((m, key_rate, n.clone()));
    }
    n
}

const TAIL: usize = 4;

/// The frame tracker.
pub struct Tracker {
    buf: Vec<Complex32>,
    pos: usize,
    inverted: bool,
    ph: Complex32,
    omega: f64,
    gain: f32,
    sg2: f32,
    code: Option<u8>,
    last_l: usize,
    hdr_fail: u32,
    rn: Arc<Vec<u8>>,
    kd_ema: f32,
    kd_gain: f32,
    seq: u64,
    cells: Vec<Complex32>,
    cell_pos: usize,
    mer_acc: f64,
    /// Synchronisation was lost: hunt again.
    pub lost: bool,
    pub stats: TrackStats,
    /// The last MODCOD changes seen (VCM / ACM).
    pub vcm: bool,
}

/// Header decoded at a place.
struct Header {
    q: usize,
    code: u8,
    /// phase error of the prediction at the header (radians)
    psi: f32,
    amp: f32,
    err2: f32,
    flywheel: bool,
}

/// Fixes the carrier frequency of a hunt result from two headers one frame apart and the LDPC parity checks of the
/// first frame. Returns the refined result, or `None` when there was no clear answer.
pub fn acquire(h: &HuntResult, win: &[Complex32], pl_code: u32) -> Option<HuntResult> {
    if h.headers < 2 {
        return None;
    }
    let (mc, short, pilots) = phy::pls_split(h.code);
    let (m, rate) = phy::modcod_split(mc)?;
    let d = Dims::new(m, rate, short)?;
    let l = d.frame_symbols(pilots);
    let n = win.len();
    if h.pos + l + 95 > n {
        return None;
    }
    let za = |i: usize| {
        if h.inverted { win[i].conj() } else { win[i] }
    };
    let rf = phy::headers()[h.code as usize];
    let header_sum = |q: usize, w: f64| {
        let mut acc = Complex32::new(0.0, 0.0);
        for k in 0..90 {
            acc += za(q + k) * Complex32::from_polar(1.0, -((w * k as f64) as f32)) * rf[k].conj();
        }
        acc
    };
    let w0 = h.phi;
    let mut pq = [0usize; 2];
    for t in 0..2 {
        let c = if t == 0 {
            h.pos as i64
        } else {
            (pq[0] + l) as i64
        };
        let r = if t == 0 { 2 } else { 8 };
        let mut bm = -1f32;
        let mut bq = c;
        for dd in -r..=r {
            let q = c + dd;
            if q < 0 || q as usize + 95 > n {
                continue;
            }
            let a = header_sum(q as usize, w0).norm();
            if a > bm {
                bm = a;
                bq = q;
            }
        }
        pq[t] = bq as usize;
    }
    let dd = (pq[1] - pq[0]) as f64;
    let s1 = header_sum(pq[0], w0);
    let s2 = header_sum(pq[1], w0);
    if s1.norm() < 90.0 * 0.15 || s2.norm() < 90.0 * 0.15 {
        return None;
    }
    let psi = (s2 * s1.conj()).arg() as f64;
    // the hunt's frequency from 90-symbol headers is off by up to ~0.008 rad/symbol near 0 dB
    let span = if h.snr_db < 1.0 {
        0.012
    } else if h.snr_db < 4.0 {
        0.008
    } else {
        0.0045
    };
    let step = 2.0 * std::f64::consts::PI / dd;
    let mmin = (((w0 - span) - psi / dd) / step).ceil() as i64;
    let mmax = (((w0 + span) - psi / dd) / step).floor() as i64;
    let ldpc = ldpc_for(short, rate)?;
    let near = nearest_for(m, rate);
    let rn = phy::scrambling_rn(pl_code);
    let bps = m + 2;
    let mut best = (2.0f64, 2.0f64, w0, h.theta);
    let mut any = false;
    let mut sgn = vec![0f32; d.xfec_symbols * bps];
    let mut de = Vec::new();
    for mm in mmin..=mmax {
        let w = psi / dd + mm as f64 * step;
        let s = header_sum(pq[0], w);
        let th = s.arg() as f64;
        let gain = (s.norm() / 90.0).clamp(0.2, 3.0);
        // hard decisions of the frame derotated with th + w k
        let stp = Complex32::from_polar(1.0, -(w as f32));
        let mut rot = Complex32::from_polar(1.0, -((th + w * 90.0) as f32));
        let mut si = 0;
        for i in 0..l - 90 {
            let x = za(pq[0] + 90 + i) * rot / gain;
            rot *= stp;
            if i & 255 == 255 {
                rot /= rot.norm();
            }
            if pilots && i % 1476 >= 1440 {
                continue;
            }
            if si >= d.xfec_symbols {
                break;
            }
            let y = phy::rotate(x, (4 - rn[i]) & 3);
            let lab = near.first(y);
            for b in 0..bps {
                sgn[si * bps + b] = if (lab >> (bps - 1 - b)) & 1 == 1 {
                    -1.0
                } else {
                    1.0
                };
            }
            si += 1;
        }
        if si != d.xfec_symbols {
            continue;
        }
        phy::bit_deinterleave_llr(&sgn, m, rate, &mut de);
        let f = ldpc.syndrome_fraction(&de);
        any = true;
        if f < best.0 {
            best = (f, best.0, w, th);
        } else if f < best.1 {
            best.1 = f;
        }
    }
    if !any {
        return None;
    }
    let sd = 0.5 / ((d.nldpc - d.kldpc) as f64).sqrt();
    if best.0 > 0.5 - 10.0 * sd || best.1 - best.0 < (6.0 * sd).max(0.3 * (0.5 - best.0)) {
        return None;
    }
    let mut out = *h;
    out.pos = pq[0];
    out.phi = best.2;
    out.theta = best.3;
    out.amp = (header_sum(pq[0], best.2).norm() / 90.0).clamp(0.2, 3.0);
    Some(out)
}

mod tracker;
