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
use onair_core::Complex32;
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

impl Tracker {
    /// Starts at the header `h` found at index `h.pos` of `win` (the hunt window; its symbols are kept).
    pub fn new(h: &HuntResult, win: &[Complex32], pl_code: u32) -> Self {
        let sg2 = if h.snr_db > -5.0 && h.snr_db < 40.0 {
            0.5 * 10f32.powf(-h.snr_db / 10.0)
        } else {
            0.1
        };
        Tracker {
            buf: win[h.pos.min(win.len())..]
                .iter()
                .map(|v| if h.inverted { v.conj() } else { *v })
                .collect(),
            pos: 0,
            inverted: h.inverted,
            ph: Complex32::from_polar(1.0, -(h.theta as f32)),
            omega: h.phi,
            gain: if h.amp > 0.2 && h.amp < 5.0 {
                h.amp
            } else {
                1.0
            },
            sg2: sg2.clamp(1e-3, 2.0),
            code: None,
            last_l: 0,
            hdr_fail: 0,
            rn: phy::scrambling_rn(pl_code),
            kd_ema: 1.0,
            kd_gain: 1.0,
            seq: 0,
            cells: vec![Complex32::new(0.0, 0.0); 1024],
            cell_pos: 0,
            mer_acc: 0.0,
            lost: false,
            stats: TrackStats::default(),
            vcm: false,
        }
    }

    pub fn inverted(&self) -> bool {
        self.inverted
    }

    /// Noise variance per real dimension of the known symbols.
    pub fn sigma2(&self) -> f32 {
        self.sg2
    }

    /// Recent data symbols after carrier recovery.
    pub fn cells(&self) -> &[Complex32] {
        &self.cells
    }

    /// Es/N0 from the known symbols, dB.
    pub fn snr_db(&self) -> f32 {
        10.0 * (1.0 / (2.0 * self.sg2.max(1e-6))).log10()
    }

    /// The MODCOD of the frame being followed.
    pub fn code(&self) -> Option<u8> {
        self.code
    }

    /// Takes symbols (conjugated when the spectrum is inverted) and makes the jobs of every complete frame.
    pub fn push(&mut self, z: &[Complex32], jobs: &mut Vec<Job>) {
        if self.lost {
            return;
        }
        if self.inverted {
            self.buf.extend(z.iter().map(|v| v.conj()));
        } else {
            self.buf.extend_from_slice(z);
        }
        while !self.lost && self.try_frame(jobs) {}
        if self.pos > 1 << 16 {
            let d = self.pos - TAIL;
            self.buf.drain(..d);
            self.pos -= d;
        }
        // bounded memory: a frame never needs more than this
        if self.buf.len() > 1 << 22 {
            self.lost = true;
        }
    }

    fn rot(&self, k: f64) -> Complex32 {
        Complex32::from_polar(1.0, -((self.omega * k) as f32))
    }

    fn find_header(&self) -> Option<Header> {
        let need = self.pos + TAIL + 90;
        if self.buf.len() < need {
            return None;
        }
        let ig = 1.0 / self.gain;
        let sof = phy::sof_symbols();
        let prev = self.code.map(|c| phy::headers()[c as usize]);
        let (cnt, rf): (usize, &[Complex32]) = match &prev {
            Some(h) => (90, &h[..]),
            None => (26, &sof[..]),
        };
        let mut best = (-1f32, 0i64);
        let mut m0 = 0f32;
        let st = self.rot(1.0);
        for d in -(TAIL as i64)..=TAIL as i64 {
            let q = self.pos as i64 + d;
            if q < 0 {
                continue;
            }
            let q = q as usize;
            let mut r = self.ph * self.rot(d as f64);
            let mut acc = Complex32::new(0.0, 0.0);
            for k in 0..cnt {
                acc += self.buf[q + k] * r * rf[k].conj();
                r *= st;
            }
            let m = acc.norm() * ig;
            if d == 0 {
                m0 = m;
            }
            if m > best.0 {
                best = (m, d);
            }
        }
        let mut d = best.1;
        if d != 0 && !(best.0 > 1.5 * m0 && best.0 > cnt as f32 * 0.25) {
            d = 0;
        }
        let q = (self.pos as i64 + d) as usize;
        let mut u = [Complex32::new(0.0, 0.0); 90];
        let mut r = self.ph * self.rot(d as f64);
        for k in 0..90 {
            u[k] = self.buf[q + k] * r * ig;
            r *= st;
        }
        let mut acc = Complex32::new(0.0, 0.0);
        for k in 0..26 {
            acc += u[k] * sof[k].conj();
        }
        let psi = if acc.norm() > 1e-3 { acc.arg() } else { 0.0 };
        let der = Complex32::from_polar(1.0, -psi);
        for v in u.iter_mut() {
            *v *= der;
        }
        let sof_score = acc.norm() / 26.0;
        let pr = phy::pls_decode(&u[26..]);
        let mut good = sof_score > 0.25
            && pr.score > 0.30
            && pr.score - pr.second > 0.12
            && phy::pls_kind(pr.code).is_some();
        let mut code = pr.code;
        let mut flywheel = false;
        if !good
            && sof_score > 0.25
            && let Some(c) = self.code
        {
            let sp = phy::pls_score(&u[26..], c);
            if sp > 0.30 && sp >= pr.score - 0.10 {
                code = c;
                good = true;
            }
        }
        if !good {
            let c = self.code?;
            code = c;
            flywheel = true;
        }
        let known = &phy::headers()[code as usize];
        let mut a2 = Complex32::new(0.0, 0.0);
        for k in 0..90 {
            a2 += u[k] * known[k].conj();
        }
        let g = a2.norm() / 90.0;
        let rot = if a2.norm() > 1e-6 {
            a2 / a2.norm()
        } else {
            Complex32::new(1.0, 0.0)
        };
        let mut e2 = 0f32;
        for k in 0..90 {
            e2 += (u[k] * rot.conj() / g.max(0.2) - known[k]).norm_sqr();
        }
        let mut psi_full = psi + if flywheel { 0.0 } else { a2.arg() };
        if psi_full > std::f32::consts::PI {
            psi_full -= 2.0 * std::f32::consts::PI;
        }
        if psi_full < -std::f32::consts::PI {
            psi_full += 2.0 * std::f32::consts::PI;
        }
        Some(Header {
            q,
            code,
            psi: psi_full,
            amp: g,
            err2: e2 / 90.0,
            flywheel,
        })
    }

    fn data_bn(&self, m: usize, rate: usize, short: bool, dummy: bool) -> f64 {
        let esdb = 10.0 * (1.0 / (2.0 * self.sg2 as f64)).log10();
        let margin = if dummy {
            0.0
        } else {
            esdb - phy::qef_esn0(m, rate, short)
        };
        let (base, cap) = match m {
            0 => (0.0015, 0.008),
            1 => (0.001, 0.006),
            _ => (0.001, 0.005),
        };
        (base * (1.0 + 0.7 * (margin - 2.0).max(0.0))).min(cap)
    }

    /// One frame when it is all in the buffer. False: wait for more symbols (or lost).
    fn try_frame(&mut self, jobs: &mut Vec<Job>) -> bool {
        let Some(h) = self.find_header() else {
            if self.buf.len() >= self.pos + TAIL + 90 {
                // no header and nothing to fall back on
                self.lost = true;
            }
            return false;
        };
        let l = phy::pls_frame_symbols(h.code);
        if l < 90 {
            self.lost = true;
            return false;
        }
        if self.buf.len() < h.q + l + TAIL {
            return false;
        }
        // commit the header
        if h.flywheel {
            self.hdr_fail += 1;
            self.stats.header_bad += 1;
            if self.hdr_fail > 3 {
                self.lost = true;
                return false;
            }
        } else {
            self.hdr_fail = 0;
        }
        let d = h.q as i64 - self.pos as i64;
        if d != 0 {
            self.stats.timing_slips += 1;
        }
        self.ph *= self.rot(d as f64);
        if !h.flywheel {
            if h.psi.abs() > 0.35 {
                self.stats.phase_jumps += 1;
            } else if self.last_l > 0 {
                self.omega += 0.6 * h.psi as f64 / self.last_l as f64;
            }
            self.ph *= Complex32::from_polar(1.0, -h.psi);
            if h.amp > 0.2 && h.amp < 5.0 {
                self.gain *= h.amp.powf(0.7);
            }
            let s = (h.err2 * 0.5).clamp(1e-4, 2.0);
            self.sg2 = if self.stats.frames == 0 {
                s
            } else {
                self.sg2 + 0.15 * (s - self.sg2)
            };
        }
        if let Some(c) = self.code
            && c != h.code
            && phy::pls_kind(h.code) == Some(true)
            && phy::pls_kind(c) == Some(true)
        {
            self.vcm = true;
        }
        if phy::pls_kind(h.code) == Some(true) {
            self.code = Some(h.code);
        } else if self.code.is_none() {
            // a dummy frame first: keep its code as the fallback until a data frame comes
            self.code = Some(h.code);
        }
        self.last_l = l;
        // the header symbols advance the phase
        self.ph *= self.rot(90.0);
        let (mc, short, pilots) = phy::pls_split(h.code);
        let dims = phy::modcod_split(mc).and_then(|(m, r)| Dims::new(m, r, short));
        let dummy = dims.is_none();
        let (m, rate) = dims.map_or((0, 0), |d| (d.modulation, d.rate));
        let bn = self.data_bn(m, rate, short, dummy);
        let zeta = 2.0;
        let th = bn / (zeta + 1.0 / (4.0 * zeta));
        let den = 1.0 + 2.0 * zeta * th + th * th;
        let kp = (4.0 * zeta * th / den) as f32;
        let ki = (4.0 * th * th / den) as f32;
        let kpi = kp + ki;
        let near = dims.map(|d| nearest_for(d.modulation, d.rate));
        let mut syms = Vec::with_capacity(dims.map_or(0, |d| d.xfec_symbols));
        let ig = 1.0 / self.gain;
        let inv_sg2 = 1.0 / self.sg2.max(1e-3);
        let tanh_s = FRAC_1_SQRT_2 * inv_sg2;
        let mut pilot_acc = Complex32::new(0.0, 0.0);
        let mut da_err = 0f64;
        let mut da_n = 0usize;
        let mut ph = self.ph;
        let mut omega = self.omega;
        let pil_ref = phy::PILOT;
        for i in 90..l {
            let k = i - 90;
            let z = phy::rotate(self.buf[h.q + i] * ig, (4 - self.rn[k]) & 3);
            let x = z * ph;
            let is_pilot = dummy || (pilots && k % 1476 >= 1440);
            let err: f32 = if is_pilot {
                da_err += (x - pil_ref).norm_sqr() as f64;
                da_n += 1;
                if !dummy {
                    pilot_acc += x * pil_ref.conj();
                }
                x.im * pil_ref.re - x.re * pil_ref.im
            } else {
                syms.push(x);
                if syms.len() & 7 == 0 {
                    self.cells[self.cell_pos] = x;
                    self.cell_pos = (self.cell_pos + 1) % self.cells.len();
                }
                let (er, ei) = if m == 0 {
                    let a = FRAC_1_SQRT_2;
                    (
                        (a * fast_tanh(x.re.abs() * tanh_s)).copysign(x.re),
                        (a * fast_tanh(x.im.abs() * tanh_s)).copysign(x.im),
                    )
                } else if let Some(nr) = &near {
                    let (c1, c2) = nr.two(x);
                    let d1 = (x - c1).norm_sqr();
                    let d2 = (x - c2).norm_sqr();
                    let e = (-(d2 - d1) * 0.5 * inv_sg2).max(-30.0).exp();
                    let iw = 1.0 / (1.0 + e);
                    ((c1.re + e * c2.re) * iw, (c1.im + e * c2.im) * iw)
                } else {
                    (0.0, 0.0)
                };
                self.kd_ema += (x.re * er + x.im * ei - self.kd_ema) * (1.0 / 512.0);
                if syms.len() & 15 == 0 {
                    self.kd_gain = 1.0 / self.kd_ema.clamp(0.3, 1.0);
                }
                (x.im * er - x.re * ei) * self.kd_gain
            };
            let de = if err.is_finite() {
                err.clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let kap = kpi * de;
            ph *= rot_small(-(omega as f32 + kap));
            omega += (ki * de) as f64;
            if pilots && !dummy && k % 1476 == 1475 {
                let a = pilot_acc.norm();
                if a > 36.0 * 0.3 {
                    let psi = pilot_acc.arg();
                    if psi.abs() > 0.6 {
                        ph *= Complex32::from_polar(1.0, -psi);
                        self.stats.phase_jumps += 1;
                    } else {
                        ph *= Complex32::from_polar(1.0, -0.5 * psi);
                    }
                }
                pilot_acc = Complex32::new(0.0, 0.0);
            }
            if k & 63 == 63 {
                ph /= ph.norm().max(1e-6);
            }
        }
        if !ph.re.is_finite() || !ph.im.is_finite() || !omega.is_finite() {
            self.lost = true;
            return false;
        }
        self.ph = ph / ph.norm().max(1e-6);
        self.omega = omega;
        self.stats.omega = omega;
        let known_err = (h.err2 as f64 * 90.0 + da_err) / (90 + da_n) as f64;
        self.mer_acc = if self.stats.frames == 0 {
            known_err
        } else {
            self.mer_acc + 0.1 * (known_err - self.mer_acc)
        };
        self.stats.mer_db = (-10.0 * self.mer_acc.max(1e-6).log10()) as f32;
        self.pos = h.q + l;
        self.stats.frames += 1;
        match dims {
            Some(d) if syms.len() == d.xfec_symbols => {
                jobs.push(Job {
                    seq: self.seq,
                    code: h.code,
                    dims: d,
                    pilots,
                    syms,
                    sigma2: self.sg2,
                    frame_symbols: l,
                });
                self.seq += 1;
            }
            _ => self.stats.dummy += 1,
        }
        true
    }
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
