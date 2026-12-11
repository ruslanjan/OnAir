// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DTMB demodulator: matched filter and resampling to the symbol rate, frame search from the PN headers, tracking (timing,
//! carrier offset, channel from the headers), header leakage removal and equalisation of the body (multi-carrier or single
//! carrier), system information, then the channel decoder. Transport packets come out as [`TsEvent`]s.
use crate::chain::{ChainStats, FecChain};
use crate::defs::*;
use crate::demod::{BodyEqualizer, HeaderEstimator, SingleCarrierEqualizer, Taps, si_scores};
use crate::fft::Fft;
use crate::front::{HISTORY, SrrcResampler};
use crate::map::decision_error;
use crate::sync::{ACQ_BLOCK, AcqResult, Acquirer};
use rusty_air_sdr_core::Complex32;

type C64 = num_complex::Complex<f64>;

const PEAK_NOISE_RATIO: f32 = 25.0; // a header counts when its strongest tap stands this far above the estimation noise
const MAX_SILENT_FRAMES: u32 = 3200;
const LOST_FRAMES: u32 = 12;
const MAX_LOST: usize = 200; // frames a relock after lost samples looks across
const FLUSH_FRAMES: u32 = 16; // frames between decoding runs of the channel decoder

/// What comes out of the demodulator.
pub enum TsEvent {
    /// Good packets (a multiple of 188 bytes).
    Packets(Vec<u8>),
    /// A codeword failed or frames were erased.
    Loss,
}

/// System information of one hypothesis of the carrier mode, accumulated over frames.
#[derive(Default)]
struct SiTracker {
    acc: [f32; 22],
    count: u32,
    cand: i32,
    run: u32,
    score: f32,
}

impl SiTracker {
    fn reset(&mut self) {
        *self = SiTracker {
            cand: -1,
            ..Default::default()
        };
    }

    /// The index (3 .. 24) once it has led clearly in three frames in a row.
    fn update(&mut self, si: &[Complex32], sivar: &[f32]) -> Option<usize> {
        let w: Vec<f32> = sivar.iter().map(|&v| 1.0 / v.max(1e-12)).collect();
        let sc = si_scores(si, &w);
        for i in 0..22 {
            self.acc[i] = 0.7 * self.acc[i] + 0.3 * sc[i];
        }
        self.count = (self.count + 1).min(30);
        let (mut best, mut second) = (0usize, 1usize);
        if self.acc[1] > self.acc[0] {
            std::mem::swap(&mut best, &mut second);
        }
        for i in 2..22 {
            if self.acc[i] > self.acc[best] {
                second = best;
                best = i;
            } else if self.acc[i] > self.acc[second] {
                second = i;
            }
        }
        let norm = (1.0 - 0.7f32.powi(self.count as i32)).max(0.3);
        self.score = self.acc[best] / norm;
        let margin = (self.acc[best] - self.acc[second]) / norm;
        if self.score > 0.45 && margin > 0.35 {
            if best as i32 == self.cand {
                self.run = (self.run + 1).min(40);
            } else {
                self.cand = best as i32;
                self.run = 1;
            }
        } else {
            self.run = 0;
        }
        (self.run >= 3).then_some(best + 3)
    }
}

/// The gain of the body against the header: the median of the last 15 frames.
#[derive(Default)]
struct GainState {
    hist: [f32; 15],
    count: usize,
}

impl GainState {
    fn update(&mut self, g: f64) -> f64 {
        self.hist[self.count % 15] = g as f32;
        self.count += 1;
        let n = self.count.min(15);
        let mut t = self.hist[..n].to_vec();
        t.sort_by(|a, b| a.total_cmp(b));
        t[n / 2] as f64
    }
}

#[derive(Default)]
struct Body {
    si: Vec<Complex32>,
    data: Vec<Complex32>,
    sivar: Vec<f32>,
    dvar: Vec<f32>,
    gain: GainState,
    tracker: SiTracker,
}

/// A snapshot for the display.
#[derive(Clone, Debug, Default)]
pub struct Telemetry {
    /// 0 searching, 1 frames tracked, 2 transport stream flowing.
    pub state: u8,
    pub header: Option<Header>,
    pub rotates: bool,
    /// 3780 or 1 once the system information is known.
    pub carriers: usize,
    pub profile: Option<Profile>,
    pub si_index: usize,
    pub si_score: f32,
    pub cfo_hz: f64,
    pub snr_pn_db: f32,
    pub mer_db: f32,
    pub clock_ppm: f64,
    pub echo_span_us: f32,
    pub peak_offset_us: f32,
    pub frames: u64,
    pub frame_loss_pct: f32,
    pub net_mbps: f32,
    pub stats: ChainStats,
    pub ts_lock: bool,
    pub mirrored: bool,
}

pub struct DtmbCore {
    in_rate: f64,
    rate_ok: bool,
    pub sym_rate: f64,
    front: SrrcResampler,
    tmp: Vec<Complex32>,
    buf: Vec<Complex32>,
    base: i64,
    cfo_hz: f64,
    derot_phase: f64,
    acq: Acquirer,
    hyp: usize,
    since_attempt: i64,
    block: Vec<Complex32>,
    state: u8,
    hdr: Header,
    rotates: bool,
    s: i64,
    fnum: i64,
    est: HeaderEstimator,
    est_wide: HeaderEstimator,
    raw_a: Taps,
    raw_b: Taps,
    clean_a: Taps,
    clean_b: Taps,
    raw_w: Taps,
    clean_w: Taps,
    have_a: bool,
    have_wide: bool,
    eq: BodyEqualizer,
    eq1: SingleCarrierEqualizer,
    bins: Vec<Complex32>,
    var: Vec<f32>,
    sym1: Vec<Complex32>,
    var1: Vec<f32>,
    body: [Body; 2],
    carriers: usize,
    si_lost: u32,
    frames: u64,
    lost_run: u32,
    silent_run: u32,
    loss_avg: f64,
    snr_pn: f64,
    mer_avg: f64,
    frame_err: f64,
    snr_init: bool,
    time_jump_run: u32,
    pending_jump: i64,
    takeover_run: u32,
    echo_span_us: f32,
    peak_off_us: f32,
    window_pre: usize,
    window_post: usize,
    wide_max_pre: usize,
    wide_post: usize,
    since_wide: u32,
    si_index: usize,
    si_ok: bool,
    profile: Profile,
    chain: Option<FecChain>,
    since_flush: u32,
    last_good_at: i64,
    stats_keep: ChainStats,
    relocks: u64,
    mirror: bool,
    flips: u32,
    flip_req: bool,
    /// Equalised data cells of the last frame (every second one).
    pub cells: Vec<Complex32>,
    /// Channel impulse response in dB below the strongest tap, one value per symbol, from lag `cir_first`.
    pub cir: Vec<f32>,
    pub cir_first: i32,
    /// Events for the log.
    pub log: Vec<String>,
    /// Transport stream out.
    pub events: Vec<TsEvent>,
}

impl Default for DtmbCore {
    fn default() -> Self {
        Self::new()
    }
}

/// The gain of the body against the header, taken out of the symbols and their variances.
fn normalise(b: &mut Body) {
    let mut p = 0f64;
    let mut nv = 0f64;
    for (d, v) in b.data.iter().zip(b.dvar.iter()) {
        p += d.norm_sqr() as f64;
        nv += v.min(4.0) as f64;
    }
    p /= DATA_SYMBOLS as f64;
    nv /= DATA_SYMBOLS as f64;
    let x = (p - nv).max(0.05).sqrt();
    let g = b.gain.update(if x.is_finite() { x } else { 1.0 });
    let gi = (1.0 / g) as f32;
    let gi2 = gi * gi;
    for (d, v) in b.data.iter_mut().zip(b.dvar.iter_mut()) {
        *d *= gi;
        *v = (*v * gi2).max(1e-6);
    }
    for (d, v) in b.si.iter_mut().zip(b.sivar.iter_mut()) {
        *d *= gi;
        *v = (*v * gi2).max(1e-6);
    }
}

/// Where the channel of b sits against that of a moved by `shift` symbols: the best match (1 = the same shape) of the tap
/// powers (summed over three taps) over offsets of up to r symbols, and that offset to a fraction of a symbol.
fn shape_offset(a: &Taps, b: &Taps, shift: i32, r: i32) -> (f64, f64) {
    let smooth = |t: &Taps| -> Vec<f64> {
        let l = t.v.len() as i64;
        (0..l)
            .map(|k| {
                (-1..=1)
                    .filter(|d| k + d >= 0 && k + d < l)
                    .map(|d| t.v[(k + d) as usize].norm_sqr() as f64)
                    .sum()
            })
            .collect()
    };
    let pa = smooth(a);
    let pb = smooth(b);
    let ea: f64 = pa.iter().map(|x| x * x).sum();
    let eb: f64 = pb.iter().map(|x| x * x).sum();
    let r = r.clamp(0, 4);
    let mut c = [0f64; 9];
    for d in -r..=r {
        let mut num = 0.0;
        for (k, &x) in pa.iter().enumerate() {
            let k2 = k as i64 - a.pre as i64 + b.pre as i64 + shift as i64 + d as i64;
            if k2 >= 0 && (k2 as usize) < pb.len() {
                num += x * pb[k2 as usize];
            }
        }
        c[(d + r) as usize] = num / (ea * eb).max(1e-30).sqrt();
    }
    let mut bi = 0usize;
    for i in 1..=(2 * r) as usize {
        if c[i] > c[bi] {
            bi = i;
        }
    }
    let mut off = bi as f64 - r as f64;
    if bi > 0 && bi < (2 * r) as usize {
        let den = c[bi - 1] - 2.0 * c[bi] + c[bi + 1];
        if den.abs() > 1e-12 {
            off += (0.5 * (c[bi - 1] - c[bi + 1]) / den).clamp(-0.5, 0.5);
        }
    }
    (c[bi], off)
}

/// Measures the occupied width of the input (8 or 6 MHz) from its average spectrum.
pub struct WidthMeter {
    rate: f64,
    fft: Fft,
    buf: Vec<Complex32>,
    pow: Vec<f64>,
    frames: u32,
    voted: u32,
    votes: u32,
    /// The width found (8 or 6), 0 while not measured.
    pub found: u32,
}

const WN: usize = 4096;

impl WidthMeter {
    pub fn new(rate: f64) -> Self {
        WidthMeter {
            rate,
            fft: Fft::new(WN),
            buf: Vec::with_capacity(WN),
            pow: vec![0.0; WN],
            frames: 0,
            voted: 0,
            votes: 0,
            found: 0,
        }
    }

    pub fn reset(&mut self) {
        self.buf.clear();
        self.pow.iter_mut().for_each(|p| *p = 0.0);
        self.frames = 0;
        self.votes = 0;
        self.found = 0;
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        if self.rate < 8.5e6 {
            return;
        }
        for &v in x {
            self.buf.push(v);
            if self.buf.len() < WN {
                continue;
            }
            for (k, b) in self.buf.iter_mut().enumerate() {
                *b *=
                    (0.5 - 0.5 * (2.0 * std::f64::consts::PI * k as f64 / WN as f64).cos()) as f32;
            }
            self.fft.forward(&mut self.buf);
            for (p, b) in self.pow.iter_mut().zip(self.buf.iter()) {
                *p += b.norm_sqr() as f64;
            }
            self.buf.clear();
            self.frames += 1;
            if self.frames < 16 {
                continue;
            }
            self.frames = 0;
            let mut s = self.pow.clone();
            s.rotate_left(WN / 2);
            let mut sorted = s.clone();
            sorted.sort_by(|a, b| a.total_cmp(b));
            let fl = sorted[WN / 10].max(1e-30);
            let top = sorted[WN * 9 / 10];
            self.pow.iter_mut().for_each(|p| *p = 0.0);
            if !(top >= fl * 8.0) {
                self.votes = 0;
                continue;
            }
            let thr = (fl * top).sqrt();
            let lo = s.iter().position(|&v| v > thr);
            let hi = s.iter().rposition(|&v| v > thr);
            let (Some(lo), Some(hi)) = (lo, hi) else {
                continue;
            };
            let w_mhz = (hi - lo + 1) as f64 * self.rate / WN as f64 / 1e6;
            let v = if w_mhz > 6.8 { 8 } else { 6 };
            if v == self.voted {
                self.votes += 1;
            } else {
                self.voted = v;
                self.votes = 1;
            }
            if self.votes >= 3 {
                self.found = v;
            }
        }
    }
}

mod new;
mod process_frame;
mod relock;
