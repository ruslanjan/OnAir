// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The VDL Mode 2 receiver: every 25 kHz channel of a list at once. Each channel is mixed to 0 Hz and decimated to 105 kHz (10
//! samples per symbol); a training-sequence detector runs on a burst-search filter, a found burst is demodulated (fine timing on the
//! training symbols, a decision-directed phase loop and a Gardner timing loop over the burst), the header is decoded (single error
//! correction), then the body (Reed-Solomon, HDLC, FCS) and the frames (AVLC, X.25 / CLNP, XID, ACARS, ADS-C). The C++ `vdl2_rx.cpp`.

use super::acars::{Fed, Msg, Reassembler, parse_frame};
use super::frame::{HEADER_BITS, PREAMBLE};
use crate::common::{Channelizer, channels_text, dist_nm, parse_channels, pos_plausible_within};
use crate::d8psk::{GRAY_BITS, SYMBOL_RATE};
use onair_core::{Complex32, Decode, Hz, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
use onair_dsp::fir::{Window, lowpass_taps_with};
use onair_vdl2::bits::{header_decode, layout, scramble};
use std::f64::consts::PI;

/// Input rate: 525 kHz holds the European channels (136.675 to 136.975 MHz around 136.825).
pub const RATE: f64 = 525_000.0;
/// Channel rate: 10 samples per symbol.
const FS1: f64 = 105_000.0;
const T: f64 = FS1 / SYMBOL_RATE;
const RING: usize = 1 << 16;
const MASK: u64 = (RING - 1) as u64;
const PRE: usize = 16;
/// Default tuning: between two channels, so the DC spike of a radio falls on none.
pub const DEFAULT_CENTER: f64 = 136.85e6;

/// The channels in use in Europe now.
pub fn europe() -> Vec<f64> {
    vec![
        136.675e6, 136.725e6, 136.775e6, 136.825e6, 136.850e6, 136.875e6, 136.900e6, 136.975e6,
    ]
}
/// Europe from 2027: 136.700 to 136.975 MHz in 25 kHz steps.
pub fn europe2027() -> Vec<f64> {
    (0..12).map(|k| 136.700e6 + 25e3 * k as f64).collect()
}
/// Every VDL2 channel in use worldwide.
pub fn world() -> Vec<f64> {
    vec![
        131.250e6, 131.425e6, 131.450e6, 131.475e6, 131.525e6, 131.550e6, 131.725e6, 131.825e6,
        136.650e6, 136.675e6, 136.700e6, 136.725e6, 136.750e6, 136.775e6, 136.800e6, 136.825e6,
        136.850e6, 136.875e6, 136.900e6, 136.925e6, 136.950e6, 136.975e6,
    ]
}

#[derive(Clone, Default)]
struct ChanInfo {
    bursts: u64,
    good: u64,
    bad: u64,
    frames: u64,
    last_heard: f64,
    level_db: f32,
    snr_db: f32,
    cfo_hz: f32,
}

struct Chan {
    freq: f64,
    off: f64,
    in_band: bool,
    cz: Channelizer,
    x1: Vec<Complex32>,
    x2: Vec<Complex32>,
    n1: u64,
    n2: u64,
    floor: f32,
    blk: f64,
    blk_n: u32,
    search_at: u64,
    peak_on: bool,
    peak_m: f32,
    peak_at: u64,
    peak_end: u64,
    peak_d: (f64, f64),
    state: u8,
    b_at: u64,
    b_cfo: f64,
    b_need: u64,
    b_syms: usize,
    info: ChanInfo,
}

struct DemodOut {
    bits: Vec<u8>,
    snr_db: f32,
    level_db: f32,
    cfo_hz: f64,
}

#[derive(Clone, Default)]
struct Aircraft {
    icao: u32,
    reg: String,
    flight: String,
    messages: u32,
    freq: f64,
    last: f64,
    level_db: f32,
    on_ground: bool,
    station: u32,
    pos: Option<(f64, f64, f64)>,
    alt_ft: Option<i32>,
    pos_kind: String,
    rejects: u32,
    pos_coarse: bool,
    kin: Option<(f64, f64)>,
    kin_adsc: bool,
    track_pts: Vec<(f64, f64, f64)>,
}

#[derive(Clone, Default)]
struct Station {
    addr: u32,
    kind: i32,
    messages: u32,
    freq: f64,
    last: f64,
    level_db: f32,
    pos: Option<(f64, f64)>,
    airports: String,
}

const MAX_AIRCRAFT: usize = 500;
const MAX_STATIONS: usize = 200;
const STALE_SEC: f64 = 600.0;

/// The receiver.
pub struct Vdl2Rx {
    center: f64,
    offset: f64,
    tune_err: f64,
    pending_tune: Option<f64>,
    track: bool,
    want: Vec<f64>,
    rebuild: bool,
    ch: Vec<Chan>,
    h2: Vec<f32>,
    h3: Vec<f32>,
    dec_taps: Vec<f32>,
    n_in: u64,
    scratch: Vec<Complex32>,
    reasm: Reassembler,
    aircraft: Vec<Aircraft>,
    stations: Vec<Station>,
    decodes: u64,
    fcs_bad: u64,
    rs_fixed: u64,
    last_good: f64,
    last_snr: f32,
    next_table: f64,
    dirty: bool,
}

fn cmul(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}

impl Default for Vdl2Rx {
    fn default() -> Self {
        Self::new()
    }
}

impl Vdl2Rx {
    pub fn new() -> Vdl2Rx {
        let h2 = lowpass_taps_with((15e3 / FS1) as f32, (6e3 / FS1) as f32, Window::Blackman);
        let h3 = lowpass_taps_with((6.5e3 / FS1) as f32, (4e3 / FS1) as f32, Window::Blackman);
        // first stage: pass 15 kHz, stop where the alias of a neighbour would fall into the channel (105 - 15 kHz)
        let dec_taps = lowpass_taps_with(
            (52.5e3 / RATE) as f32,
            (75e3 / RATE) as f32,
            Window::Kaiser { atten_db: 60.0 },
        );
        Vdl2Rx {
            center: DEFAULT_CENTER,
            offset: 0.0,
            tune_err: 0.0,
            pending_tune: None,
            track: true,
            want: europe(),
            rebuild: true,
            ch: Vec::new(),
            h2,
            h3,
            dec_taps,
            n_in: 0,
            scratch: Vec::new(),
            reasm: Reassembler::default(),
            aircraft: Vec::new(),
            stations: Vec::new(),
            decodes: 0,
            fcs_bad: 0,
            rs_fixed: 0,
            last_good: -1e9,
            last_snr: 0.0,
            next_table: 0.0,
            dirty: false,
        }
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / RATE
    }

    fn setup(&mut self) {
        self.rebuild = false;
        let c = self.center + self.offset;
        let half = RATE * 0.4 - 12.5e3;
        self.ch = self
            .want
            .iter()
            .map(|&f| {
                let off = f - c;
                let in_band = off.abs() < half;
                Chan {
                    freq: f,
                    off,
                    in_band,
                    cz: Channelizer::new(
                        RATE,
                        FS1,
                        off + self.tune_err,
                        Some(self.dec_taps.clone()),
                    ),
                    x1: if in_band {
                        vec![Complex32::default(); RING]
                    } else {
                        Vec::new()
                    },
                    x2: if in_band {
                        vec![Complex32::default(); RING]
                    } else {
                        Vec::new()
                    },
                    n1: 0,
                    n2: 0,
                    floor: 0.0,
                    blk: 0.0,
                    blk_n: 0,
                    search_at: 0,
                    peak_on: false,
                    peak_m: 0.0,
                    peak_at: 0,
                    peak_end: 0,
                    peak_d: (0.0, 0.0),
                    state: 0,
                    b_at: 0,
                    b_cfo: 0.0,
                    b_need: 0,
                    b_syms: 0,
                    info: ChanInfo::default(),
                }
            })
            .collect();
    }

    fn retune(&mut self) {
        for k in &mut self.ch {
            let x1 = std::mem::take(&mut k.x1);
            let x2 = std::mem::take(&mut k.x2);
            let n = k.n1;
            k.cz = Channelizer::new(
                RATE,
                FS1,
                k.off + self.tune_err,
                Some(self.dec_taps.clone()),
            );
            k.x1 = x1;
            k.x2 = x2;
            k.n1 = n;
        }
    }

    // ---------------------------------------------------------------- sample path

    fn push(k: &mut Chan, h2: &[f32], v: Complex32) {
        k.x1[(k.n1 & MASK) as usize] = v;
        k.n1 += 1;
        let l = h2.len() as u64;
        if k.n1 >= l {
            let i = k.n1 - 1 - l / 2;
            let b0 = k.n1 - l;
            let mut a2 = Complex32::default();
            for (j, &h) in h2.iter().enumerate() {
                a2 += k.x1[((b0 + j as u64) & MASK) as usize] * h;
            }
            k.x2[(i & MASK) as usize] = a2;
            k.n2 = i + 1;
            k.blk += a2.norm_sqr() as f64;
            k.blk_n += 1;
            if k.blk_n == 512 {
                let m = (k.blk / 512.0) as f32;
                if k.floor <= 0.0 {
                    k.floor = m;
                } else if m < k.floor {
                    k.floor = 0.7 * k.floor + 0.3 * m;
                } else {
                    k.floor *= 1.003;
                }
                k.blk = 0.0;
                k.blk_n = 0;
            }
        }
    }

    // ---------------------------------------------------------------- burst search

    fn search(k: &mut Chan, h3_len: usize) {
        let span = (15.0 * T).ceil() as u64 + 1;
        const DET_THR: f32 = 0.56;
        while k.state == 0 && k.search_at + span < k.n2 {
            let t = k.search_at;
            if (t as f64) < 10.0 * T + h3_len as f64 {
                k.search_at += 1;
                continue;
            }
            if k.n2 - t > RING as u64 - 4096 {
                k.search_at = k.n2 - 1024;
                k.peak_on = false;
                continue;
            }
            let mut s = [Complex32::default(); PRE];
            let mut e = 0.0f64;
            for (q, sq) in s.iter_mut().enumerate() {
                *sq = k.x2[((t + (q as f64 * T).round() as u64) & MASK) as usize];
                e += sq.norm_sqr() as f64;
            }
            e /= PRE as f64;
            let (mut eh, mut et) = (0.0f64, 0.0f64);
            for q in 0..4 {
                eh += s[q].norm_sqr() as f64;
                et += s[PRE - 1 - q].norm_sqr() as f64;
            }
            let ener = k.floor > 0.0 && e > 3.0 * k.floor as f64 && eh.min(et) > 4.0 * 0.45 * e;
            let mut m = 0.0f32;
            let mut d = (0.0f64, 0.0f64);
            if ener {
                for q in 0..PRE - 1 {
                    let dp = (PREAMBLE[q + 1] as f64 - PREAMBLE[q] as f64) * PI / 4.0;
                    let a = (s[q + 1].re as f64, s[q + 1].im as f64);
                    let b = (s[q].re as f64, -s[q].im as f64);
                    let p = cmul(cmul(a, b), (dp.cos(), -dp.sin()));
                    d.0 += p.0;
                    d.1 += p.1;
                }
                m = ((d.0 * d.0 + d.1 * d.1).sqrt() / (e * (PRE - 1) as f64)) as f32;
            }
            if ener && m >= DET_THR && (!k.peak_on || m >= k.peak_m) {
                if !k.peak_on {
                    k.peak_end = t + ((PRE as f64 + 2.0) * T).ceil() as u64;
                }
                k.peak_on = true;
                k.peak_m = m;
                k.peak_at = t;
                k.peak_d = d;
            }
            // the whole window is searched: a burst's own training sequence can follow a weaker find on its ramp or in the noise
            // before it (the C++ ended the window early when the metric dropped, and so kept the false find)
            if k.peak_on && t + 1 >= k.peak_end {
                k.peak_on = false;
                if k.peak_m >= DET_THR {
                    k.state = 1;
                    k.b_at = k.peak_at;
                    k.b_cfo = k.peak_d.1.atan2(k.peak_d.0) * SYMBOL_RATE / (2.0 * PI);
                    k.b_need = k.b_at + ((PRE as f64 + 10.0) * T).ceil() as u64 + h3_len as u64 + 8;
                    k.info.bursts += 1;
                }
            }
            k.search_at += 1;
        }
    }

    // ---------------------------------------------------------------- demodulation

    fn segment(k: &Chan, h3: &[f32], a: u64, n: usize, cfo: f64) -> Vec<Complex32> {
        let l = h3.len();
        let m = l / 2;
        let w = -2.0 * PI * cfo / FS1;
        let z: Vec<Complex32> = (0..n + l)
            .map(|i| {
                let idx = (a + i as u64).wrapping_sub(m as u64);
                let ph = w * (i as f64 - m as f64);
                k.x1[(idx & MASK) as usize] * Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        (0..n)
            .map(|i| {
                let mut acc = Complex32::default();
                for (j, &h) in h3.iter().enumerate() {
                    acc += z[i + j] * h;
                }
                acc
            })
            .collect()
    }

    fn interp(y: &[Complex32], t: f64) -> Complex32 {
        let i = t.floor() as i64;
        let f = (t - i as f64) as f32;
        if i < 1 || i + 2 >= y.len() as i64 {
            return Complex32::default();
        }
        let i = i as usize;
        let (a, b, c, d) = (y[i - 1], y[i], y[i + 1], y[i + 2]);
        let c0 = -f * (f - 1.0) * (f - 2.0) / 6.0;
        let c1 = (f + 1.0) * (f - 1.0) * (f - 2.0) / 2.0;
        let c2 = -(f + 1.0) * f * (f - 2.0) / 2.0;
        let c3 = (f + 1.0) * f * (f - 1.0) / 6.0;
        a * c0 + b * c1 + c * c2 + d * c3
    }

    /// Demodulates `nsym` symbols after the training sequence; None when the training sequence does not fit well enough.
    fn demod(k: &Chan, h3: &[f32], nsym: usize) -> Option<DemodOut> {
        let pre = 6.0;
        let a = k.b_at.checked_sub((pre * T).ceil() as u64)?;
        let n = ((pre + PRE as f64 + nsym as f64 + 3.0) * T).ceil() as usize;
        let y = Self::segment(k, h3, a, n, k.b_cfo);
        let t0 = (k.b_at - a) as f64;
        let refs: Vec<Complex32> = PREAMBLE
            .iter()
            .map(|&p| {
                let ph = p as f64 * PI / 4.0;
                Complex32::new(ph.cos() as f32, -ph.sin() as f32)
            })
            .collect();
        let (mut best_t, mut best_v) = (t0, -1.0f32);
        let mut d = -3.0;
        while d <= 3.0001 {
            let mut acc = Complex32::default();
            for (q, r) in refs.iter().enumerate() {
                acc += Self::interp(&y, t0 + d + q as f64 * T) * r;
            }
            if acc.norm_sqr() > best_v {
                best_v = acc.norm_sqr();
                best_t = t0 + d;
            }
            d += 0.125;
        }
        let mut z = [(0.0f64, 0.0f64); PRE];
        let mut e = 0.0;
        for (q, r) in refs.iter().enumerate() {
            let v = Self::interp(&y, best_t + q as f64 * T) * r;
            z[q] = (v.re as f64, v.im as f64);
            e += z[q].0 * z[q].0 + z[q].1 * z[q].1;
        }
        let mut dd = (0.0, 0.0);
        for q in 0..PRE - 1 {
            let p = cmul(z[q + 1], (z[q].0, -z[q].1));
            dd.0 += p.0;
            dd.1 += p.1;
        }
        let dr = dd.1.atan2(dd.0);
        let mut pp = (0.0, 0.0);
        for (q, zq) in z.iter().enumerate() {
            let p = cmul(*zq, ((-dr * q as f64).cos(), (-dr * q as f64).sin()));
            pp.0 += p.0;
            pp.1 += p.1;
        }
        if (dd.0 * dd.0 + dd.1 * dd.1).sqrt() < 0.5 * e {
            return None;
        }
        let amp = (pp.0 * pp.0 + pp.1 * pp.1).sqrt() / PRE as f64;
        let mut out = DemodOut {
            bits: Vec::with_capacity(nsym * 3),
            snr_db: 0.0,
            level_db: 0.0,
            cfo_hz: k.b_cfo + dr * SYMBOL_RATE / (2.0 * PI),
        };
        let (mut th, mut om, mut tau) = (pp.1.atan2(pp.0), dr, best_t);
        let (ka, kb, kt) = (0.12, 0.004, 0.02);
        let mut prev_idx = 0i32;
        let (mut sig, mut err2) = (0.0, 0.0);
        let mut prev_s = Self::interp(&y, tau - T);
        for q in 0..PRE + nsym {
            let tq = tau + q as f64 * T;
            let sv = Self::interp(&y, tq);
            let r = cmul((sv.re as f64, sv.im as f64), (th.cos(), -th.sin()));
            let idx = if q < PRE {
                PREAMBLE[q] as i32
            } else {
                ((r.1.atan2(r.0) / (PI / 4.0)).round() as i32).rem_euclid(8)
            };
            let dec = ((idx as f64 * PI / 4.0).cos(), (idx as f64 * PI / 4.0).sin());
            let c = cmul(r, (dec.0, -dec.1));
            let pe = c.1.atan2(c.0);
            om += kb * pe;
            th += om + ka * pe;
            sig += r.0 * r.0 + r.1 * r.1;
            err2 += (r.0 - amp * dec.0).powi(2) + (r.1 - amp * dec.1).powi(2);
            let mid = Self::interp(&y, tq - T * 0.5);
            let diff = prev_s - sv;
            let ge = (diff * mid.conj()).re as f64;
            if q > 2 {
                tau += (kt * ge / (amp * amp).max(1e-12)).clamp(-0.05, 0.05) * T * 0.1;
            }
            prev_s = sv;
            if q >= PRE {
                let stp = (idx - prev_idx).rem_euclid(8) as usize;
                let b = GRAY_BITS[stp];
                out.bits
                    .extend_from_slice(&[(b >> 2) & 1, (b >> 1) & 1, b & 1]);
            }
            prev_idx = idx;
        }
        out.snr_db = (10.0 * (sig.max(1e-12) / err2.max(1e-12)).log10()) as f32;
        out.level_db = (10.0 * (amp * amp).max(1e-20).log10()) as f32;
        Some(out)
    }

    fn header(bits: &[u8]) -> Option<(u32, bool, onair_vdl2::bits::Layout)> {
        if bits.len() < HEADER_BITS {
            return None;
        }
        let mut b = bits[..HEADER_BITS].to_vec();
        scramble(&mut b);
        let w = b.iter().fold(0u32, |w, &x| (w << 1) | x as u32);
        let h = header_decode(w);
        if !h.ok {
            return None;
        }
        let (l, ok) = layout(h.len);
        if !ok || l.blocks as usize > onair_vdl2::burst::MAX_BLOCKS {
            return None;
        }
        Some((h.len, h.corrected, l))
    }

    fn fail(k: &mut Chan, counted: bool) {
        if counted {
            k.info.bad += 1;
        }
        k.state = 0;
        k.search_at = k
            .search_at
            .max(k.b_at + ((PRE as f64 + 4.0) * T).ceil() as u64);
        k.peak_on = false;
    }

    /// The channel's state machine; returns the decoded messages of a finished burst.
    fn step(&mut self, ci: usize, out: &mut Vec<(Msg, f64, f32, f32, f64, f64)>) {
        let h3 = std::mem::take(&mut self.h3);
        let k = &mut self.ch[ci];
        Self::search(k, h3.len());
        if k.state == 1 && k.n1 >= k.b_need {
            let hdr = Self::demod(k, &h3, 9).and_then(|o| Self::header(&o.bits));
            match hdr {
                None => Self::fail(k, false),
                Some((_, _, l)) => {
                    let bits = HEADER_BITS + 8 * (l.data_oct + l.fec_oct) as usize;
                    k.b_syms = bits.div_ceil(3);
                    k.b_need = k.b_at
                        + ((PRE + k.b_syms + 4) as f64 * T).ceil() as u64
                        + h3.len() as u64
                        + 8;
                    if (k.b_need - k.b_at) as f64 > RING as f64 - 8192.0 {
                        Self::fail(k, false);
                    } else {
                        k.state = 2;
                    }
                }
            }
        }
        if k.state == 2 && k.n1 >= k.b_need {
            let t_sec = k.b_at as f64 / FS1;
            let result = Self::demod(k, &h3, k.b_syms).and_then(|o| {
                let (len, corr, l) = Self::header(&o.bits)?;
                let mut b = o.bits.clone();
                scramble(&mut b);
                let body = b.get(HEADER_BITS..)?;
                if body.len() < 8 * (l.data_oct + l.fec_oct) as usize {
                    return None;
                }
                let mut data = vec![0u8; len as usize];
                let (n, fixed) = onair_vdl2::burst::burst_data(body, &l, len, &mut data);
                let n = n?;
                data.truncate(n);
                Some((o, corr, fixed, data))
            });
            let Some((o, _corr, fixed, data)) = result else {
                Self::fail(k, true);
                self.h3 = h3;
                return;
            };
            let mut good = 0;
            let mut bad = 0;
            for f in crate::common::hdlc_frames(&data) {
                if f.len() < 11 || !onair_vdl2::burst::fcs_ok(&f) {
                    bad += 1;
                    continue;
                }
                match parse_frame(&f[..f.len() - 2]) {
                    Some(m) => {
                        good += 1;
                        out.push((
                            m,
                            k.freq,
                            o.level_db,
                            o.snr_db,
                            o.cfo_hz + self.tune_err,
                            t_sec,
                        ));
                    }
                    None => bad += 1,
                }
            }
            self.fcs_bad += bad;
            if good == 0 {
                Self::fail(k, true);
                self.h3 = h3;
                return;
            }
            self.rs_fixed += fixed.max(0) as u64;
            k.info.good += 1;
            k.info.frames += good;
            k.info.last_heard = t_sec;
            k.info.level_db = o.level_db;
            k.info.snr_db = o.snr_db;
            k.info.cfo_hz = (o.cfo_hz + self.tune_err) as f32;
            self.last_good = t_sec;
            self.last_snr = o.snr_db;
            if self.track {
                self.pending_tune = Some(self.tune_err + 0.3 * o.cfo_hz.clamp(-6000.0, 6000.0));
            }
            k.state = 0;
            k.search_at = k.b_at + ((PRE + k.b_syms) as f64 * T).floor() as u64;
            k.peak_on = false;
        }
        self.h3 = h3;
    }

    // ---------------------------------------------------------------- bookkeeping

    fn add_message(
        &mut self,
        m: Msg,
        freq: f64,
        lvl: f32,
        snr: f32,
        cfo: f64,
        t: f64,
        out: &mut RxOutput,
    ) {
        if m.acars && m.acars_crc_ok {
            match self.reasm.feed(m, t) {
                Fed::Held => {}
                Fed::Single(m) | Fed::Joined(m) => self.finish(*m, freq, lvl, snr, cfo, t, out),
            }
            return;
        }
        self.finish(m, freq, lvl, snr, cfo, t, out);
    }

    #[allow(clippy::too_many_arguments)]
    fn finish(
        &mut self,
        m: Msg,
        freq: f64,
        lvl: f32,
        snr: f32,
        cfo: f64,
        t: f64,
        out: &mut RxOutput,
    ) {
        self.dirty = true;
        let src_air = m.src_type == 1;
        let dst_air = m.dst_type == 1;
        let ground = |k: i32| k == 4 || k == 5;
        let mut shown_pos = None;
        if src_air || dst_air {
            let a = if src_air { m.src } else { m.dst };
            let mut c = match self.aircraft.iter().position(|x| x.icao == a) {
                Some(i) => self.aircraft.remove(i),
                None => Aircraft {
                    icao: a,
                    ..Aircraft::default()
                },
            };
            c.messages += 1;
            c.freq = freq;
            c.last = t;
            if src_air {
                c.level_db = lvl;
                c.on_ground = m.on_ground;
                if ground(m.dst_type) {
                    c.station = m.dst;
                }
            } else if ground(m.src_type) {
                c.station = m.src;
            }
            if !m.reg.is_empty() {
                c.reg = m.reg.clone();
            }
            if !m.flight.is_empty() && src_air {
                c.flight = m.flight.clone();
            }
            if m.has_kin && src_air {
                c.kin = Some((m.ground_kt, m.track_deg));
                c.kin_adsc = true;
            }
            if m.has_pos && src_air {
                // a position that needs an impossible speed from the last one is a bad decode: ignored (twice at most, then
                // the new place is believed, so a real jump of a track does not lock the aircraft out)
                // an XID location is given to a tenth of a degree: it is only a coarse reference, and never replaces a finer fix
                let coarse = m.pos_kind.starts_with("XID");
                let slack = if coarse || c.pos_coarse { 4.0 } else { 0.0 };
                let implausible = c.pos.is_some_and(|(la, lo, pt)| {
                    !pos_plausible_within(la, lo, pt, m.lat, m.lon, t, slack)
                });
                if coarse && c.pos.is_some_and(|p| !c.pos_coarse && t - p.2 < 300.0) {
                    shown_pos = None;
                } else if implausible && c.rejects < 2 {
                    c.rejects += 1;
                } else {
                    c.rejects = 0;
                    c.pos = Some((m.lat, m.lon, t));
                    c.pos_coarse = coarse;
                    if m.has_alt {
                        c.alt_ft = Some(m.alt_ft);
                    }
                    c.pos_kind = m.pos_kind.clone();
                    if !coarse {
                        c.track_pts.push((m.lat, m.lon, t));
                    }
                    if c.track_pts.len() > 24 {
                        c.track_pts.remove(0);
                    }
                    if !c.kin_adsc && c.track_pts.len() >= 2 {
                        let p0 = c.track_pts[c.track_pts.len() - 2];
                        let p1 = c.track_pts[c.track_pts.len() - 1];
                        let seg = p1.2 - p0.2;
                        if seg > 3.0 && seg < 7200.0 {
                            let kt = dist_nm(p0.0, p0.1, p1.0, p1.1) / (seg / 3600.0);
                            if kt >= 15.0 {
                                let (_, brg) =
                                    crate::common::dist_bearing_km(p0.0, p0.1, p1.0, p1.1);
                                c.kin = Some((kt, brg));
                            }
                        }
                    }
                    shown_pos = Some((m.lat, m.lon));
                }
            }
            self.aircraft.insert(0, c);
            self.aircraft.truncate(MAX_AIRCRAFT);
        }
        if ground(m.src_type) || ground(m.dst_type) {
            let src = ground(m.src_type);
            let a = if src { m.src } else { m.dst };
            let mut g = match self.stations.iter().position(|x| x.addr == a) {
                Some(i) => self.stations.remove(i),
                None => Station {
                    addr: a,
                    ..Station::default()
                },
            };
            g.kind = if src { m.src_type } else { m.dst_type };
            g.last = t;
            if src {
                g.messages += 1;
                g.freq = freq;
                g.level_db = lvl;
                if m.has_pos && m.pos_kind == "XID ground station location" {
                    g.pos = Some((m.lat, m.lon));
                    shown_pos = Some((m.lat, m.lon));
                }
                if let Some(at) = m.detail.find("airport coverage ") {
                    let rest = &m.detail[at + 17..];
                    g.airports = rest.lines().next().unwrap_or("").to_string();
                }
            }
            self.stations.insert(0, g);
            self.stations.truncate(MAX_STATIONS);
        }
        // XID locations of aircraft: shown as given
        if shown_pos.is_none() && m.has_pos && !src_air && !ground(m.src_type) {
            shown_pos = Some((m.lat, m.lon));
        }
        self.decodes += 1;
        let mut d = Decode::new(
            super::ID,
            format!("{:06X} > {:06X} {}", m.src, m.dst, m.summary),
        )
        .field("freq_mhz", format!("{:.3}", freq / 1e6))
        .field("src", format!("{:06X}", m.src))
        .field("src_type", onair_vdl2::avlc::addr_type_name(m.src_type))
        .field("dst", format!("{:06X}", m.dst))
        .field("dst_type", onair_vdl2::avlc::addr_type_name(m.dst_type))
        .field("frame", &m.frame_name)
        .field("proto", &m.proto)
        .field("level_db", format!("{lvl:.1}"))
        .field("snr_db", format!("{snr:.1}"))
        .field("cfo_hz", format!("{cfo:.0}"))
        .field("time_s", format!("{t:.3}"));
        if !m.reg.is_empty() {
            d = d.field("reg", &m.reg);
        }
        if !m.flight.is_empty() {
            d = d.field("flight", &m.flight);
        }
        if !m.label.is_empty() {
            d = d.field("label", &m.label);
        }
        if m.acars_blocks > 1 || m.acars_incomplete {
            d = d
                .field("blocks", m.acars_blocks)
                .field("incomplete", m.acars_incomplete);
        }
        if m.has_pos {
            d = d.field("pos_kind", &m.pos_kind);
            if m.has_alt {
                d = d.field("alt_ft", m.alt_ft);
            }
        }
        d = d.field("detail", m.detail.trim_end());
        if let Some((la, lo)) = shown_pos {
            d = d.at(la, lo);
        }
        out.decodes.push(d);
    }

    fn expire(&mut self, now: f64) {
        self.aircraft.retain(|a| now - a.last <= STALE_SEC);
        self.stations.retain(|g| now - g.last <= STALE_SEC);
    }

    fn tables(&self, now: f64, out: &mut RxOutput) {
        let opt = |v: Option<String>| v.unwrap_or_default();
        let rows = self
            .aircraft
            .iter()
            .map(|a| {
                vec![
                    format!("{:06X}", a.icao),
                    a.reg.clone(),
                    a.flight.clone(),
                    format!("{:.3}", a.freq / 1e6),
                    opt(a.pos.map(|p| format!("{:.4}", p.0))),
                    opt(a.pos.map(|p| format!("{:.4}", p.1))),
                    opt(a.alt_ft.map(|v| v.to_string())),
                    opt(a.kin.map(|k| format!("{:.0}", k.0))),
                    opt(a.kin.map(|k| format!("{:.0}", k.1))),
                    if a.station != 0 {
                        format!("{:06X}", a.station)
                    } else {
                        String::new()
                    },
                    a.messages.to_string(),
                    format!("{:.1}", a.level_db),
                    format!("{:.0}", now - a.last),
                    if a.on_ground {
                        "ground".into()
                    } else {
                        "air".into()
                    },
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "vdl2_aircraft".into(),
            title: "VDL2 aircraft".into(),
            columns: [
                "ICAO", "Reg", "Flight", "MHz", "Lat", "Lon", "Alt ft", "GS kt", "Track",
                "Station", "Msgs", "dB", "Age s", "State",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        let rows = self
            .stations
            .iter()
            .map(|g| {
                vec![
                    format!("{:06X}", g.addr),
                    onair_vdl2::avlc::addr_type_name(g.kind).to_string(),
                    format!("{:.3}", g.freq / 1e6),
                    opt(g.pos.map(|p| format!("{:.1}", p.0))),
                    opt(g.pos.map(|p| format!("{:.1}", p.1))),
                    g.airports.clone(),
                    g.messages.to_string(),
                    format!("{:.0}", now - g.last),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "vdl2_stations".into(),
            title: "VDL2 ground stations".into(),
            columns: [
                "Address", "Type", "MHz", "Lat", "Lon", "Airports", "Msgs", "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        let rows = self
            .ch
            .iter()
            .map(|k| {
                vec![
                    format!("{:.3}", k.freq / 1e6),
                    if k.in_band {
                        "yes".into()
                    } else {
                        "outside the capture".into()
                    },
                    k.info.bursts.to_string(),
                    k.info.good.to_string(),
                    k.info.bad.to_string(),
                    k.info.frames.to_string(),
                    format!("{:.1}", k.info.snr_db),
                    format!("{:.0}", k.info.cfo_hz),
                    if k.floor > 0.0 {
                        format!("{:.1}", 10.0 * k.floor.log10())
                    } else {
                        String::new()
                    },
                    if k.info.last_heard > 0.0 && now - k.info.last_heard < 2.0 {
                        "active".into()
                    } else {
                        String::new()
                    },
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "vdl2_channels".into(),
            title: "VDL2 channels".into(),
            columns: [
                "MHz", "In band", "Bursts", "Good", "Bad", "Frames", "SNR dB", "CFO Hz",
                "Noise dB", "",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
    }
}

impl Receiver for Vdl2Rx {
    fn mode(&self) -> onair_core::ModeId {
        super::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.rebuild {
            self.setup();
        }
        if let Some(p) = self.pending_tune
            && self.ch.iter().all(|k| k.state == 0)
        {
            self.tune_err = p;
            self.pending_tune = None;
            self.retune();
        }
        let mut found = Vec::new();
        // in slices, so a burst's decode is not held back by a huge block and the rings never overflow
        for part in iq.chunks(32768) {
            for ci in 0..self.ch.len() {
                if !self.ch[ci].in_band {
                    continue;
                }
                let mut buf = std::mem::take(&mut self.scratch);
                self.ch[ci].cz.process(part, &mut buf);
                for &v in &buf {
                    let v = if v.re.is_finite() && v.im.is_finite() {
                        v
                    } else {
                        Complex32::default()
                    };
                    Self::push(&mut self.ch[ci], &self.h2, v);
                }
                self.scratch = buf;
                for _ in 0..10_000 {
                    let (at, st) = (self.ch[ci].search_at, self.ch[ci].state);
                    self.step(ci, &mut found);
                    if self.ch[ci].state == st && self.ch[ci].search_at == at {
                        break;
                    }
                }
            }
        }
        found.sort_by(|a, b| a.5.total_cmp(&b.5));
        for (m, f, l, s, c, t) in found {
            self.add_message(m, f, l, s, c, t, out);
        }
        self.n_in += iq.len() as u64;
        let now = self.now();
        for m in self.reasm.flush(now) {
            self.finish(m, 0.0, 0.0, 0.0, 0.0, now, out);
        }
        self.expire(now);
        if now >= self.next_table {
            self.next_table = now + 1.0;
            if self.dirty || !self.ch.is_empty() {
                self.tables(now, out);
                self.dirty = false;
            }
        }
    }

    fn status(&self) -> RxStatus {
        let now = self.now();
        let inb = self.ch.iter().filter(|k| k.in_band).count();
        RxStatus {
            locked: now - self.last_good < 30.0,
            level_db: self
                .ch
                .iter()
                .filter(|k| k.floor > 0.0)
                .map(|k| 10.0 * k.floor.log10())
                .fold(-120.0, f32::max),
            snr_db: if self.decodes > 0 {
                Some(self.last_snr)
            } else {
                None
            },
            text: format!(
                "{inb} of {} channels in the capture, {} aircraft, {} ground stations, tuning error {:.0} Hz, {} bad FCS",
                self.ch.len().max(self.want.len()),
                self.aircraft.len(),
                self.stations.len(),
                self.tune_err,
                self.fcs_bad
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.rebuild = true;
        self.reasm.clear();
        self.last_good = -1e9;
        self.pending_tune = None;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::text(
                "channels",
                "Channels (MHz, or europe / europe2027 / world)",
                &channels_text(&self.want),
            ),
            Param::bool("track", "Follow the tuning error", self.track),
            Param::float(
                "tune_error",
                "Tuning error (Hz)",
                self.tune_err,
                -20_000.0,
                20_000.0,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = |w: &str| Err(onair_core::Error::Format(format!("\"{value}\": {w}")));
        match key {
            "channels" => {
                let v = match value.trim().to_ascii_lowercase().as_str() {
                    "europe" => europe(),
                    "europe2027" => europe2027(),
                    "world" => world(),
                    s => match parse_channels(s, 117.975, 137.0) {
                        Some(v) => v,
                        None => return bad("a list of frequencies between 118 and 137 MHz"),
                    },
                };
                self.want = v;
                self.rebuild = true;
            }
            "track" => match value {
                "true" => self.track = true,
                "false" => self.track = false,
                _ => return bad("true or false"),
            },
            "tune_error" => match value.trim().parse::<f64>() {
                Ok(v) if v.is_finite() && v.abs() <= 20_000.0 => self.pending_tune = Some(v),
                _ => return bad("a number of Hz within 20 kHz"),
            },
            _ => {
                return Err(onair_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        if center.is_finite()
            && offset.is_finite()
            && center > 0.0
            && (center != self.center || offset != self.offset)
        {
            self.center = center;
            self.offset = offset;
            self.rebuild = true;
        }
    }
}

#[cfg(test)]
mod exp {
    use super::*;
    use crate::common::{Rng, add_noise};
    use crate::d8psk::{PulseTable, Wave};

    #[test]
    #[ignore]
    fn ser() {
        let table = PulseTable::new();
        for snr in [20.0, 15.0, 12.0, 10.0] {
            let mut errs = 0;
            let mut tot = 0;
            let mut hdr_ok = 0;
            let mut rng = Rng::new(9);
            for trial in 0..40 {
                let bits: Vec<u8> = (0..600).map(|_| rng.below(2) as u8).collect();
                let mut w = Wave::new(&PREAMBLE, &bits);
                w.start = 23000.0 + rng.uni() * 10.0;
                w.amp = 0.08;
                w.car_hz = 200.0 * (rng.uni() - 0.5) + 0.0;
                w.phase = rng.uni() * 6.0;
                let mut x = vec![Complex32::default(); 50000];
                let sigma = (0.08f64 * 0.08 * 0.85 / 10f64.powf(snr / 10.0) * (RATE / SYMBOL_RATE)
                    / 2.0)
                    .sqrt() as f32;
                add_noise(&mut x, sigma, &mut rng);
                w.render(&table, &mut x, 0, RATE);
                let mut rx = Vdl2Rx::new();
                rx.set_tuning(DEFAULT_CENTER, 0.0);
                rx.want = vec![DEFAULT_CENTER];
                rx.setup();
                let k = &mut rx.ch[0];
                let mut buf = Vec::new();
                k.cz.process(&x, &mut buf);
                for &v in &buf {
                    Vdl2Rx::push(k, &rx.h2, v);
                }
                Vdl2Rx::search(k, rx.h3.len());
                if k.state != 1 {
                    eprintln!("trial {trial}: no detect");
                    continue;
                }
                let exp_at = (w.start / 5.0) as i64;
                let o = Vdl2Rx::demod(k, &rx.h3, 200);
                let Some(o) = o else {
                    eprintln!("demod none at {} vs {}", k.b_at, exp_at);
                    continue;
                };
                if (k.b_at as i64 - exp_at).abs() > 3 {
                    eprintln!("at {} vs {}", k.b_at, exp_at);
                }
                for (a, b) in o.bits.iter().zip(&bits) {
                    tot += 1;
                    if a != b {
                        errs += 1;
                    }
                }
                let _ = trial;
                if o.bits[..25] == bits[..25] {
                    hdr_ok += 1;
                }
            }
            eprintln!(
                "snr {snr}: BER {:.4} hdr exact {hdr_ok}/40",
                errs as f64 / tot.max(1) as f64
            );
        }
    }
}
