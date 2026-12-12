// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T2 demodulator, after `core/src/t2/t2rx_*.cpp`, frame by frame: P1 detection (the C-A-B correlation) and
//! decoding (S1, S2, the carrier offset over +-17 hypotheses of 1/542 T), guard interval detection from the cyclic
//! prefix, the fine carrier offset from the cyclic prefixes of the frame, the integer offset checked on the P2 pilots,
//! common phase and timing slope from the pilots that two neighbouring symbols share, channel estimation (P2
//! pilots; in the data symbols every known pilot of a carrier on the scattered grid, linear in time, then windowed
//! sinc in frequency), L1-pre and L1-post, the frequency, cell and time de-interleavers, demapping, LDPC (blocks in
//! parallel), BCH, the BB descrambler and the BB frames to transport packets. Samples at the native rate in.
use super::fec::{
    PlpFec, bb_randomiser, bch_for, bit_map, cell_deinterleave, dims, qam_demap_block,
};
use super::l1::{self, L1Post, L1Pre};
use super::ldpc::{LdpcWork, ldpc_for};
use super::modulator::{P1_A, P1_B, P1_C, P1_LEN, p1_randomiser};
use super::ofdm::*;
use super::tables::*;
use crate::dvbt::fec::FecOut;
use crate::fft::Fft;
use crate::ofdm::{GridInterp, rotate};
use rusty_air_sdr_core::Complex32;

/// Direction of the fractional timing correction of [`T2Demod::symbol`].
const TIMING_SIGN: f64 = 1.0;
use rayon::prelude::*;
use rusty_air_sdr_mode_tvcore::bbunpack::BbUnpacker;
use rusty_air_sdr_mode_tvcore::ts::{TS_PACKET, TsSink};
use std::f64::consts::PI;

const P1_THRESHOLD: f64 = 0.30;
const PEAK_HALF: i64 = 700;
const P1_MIN_CONF: f64 = 0.40;
const MAX_BUF: usize = 6_000_000;
/// Partial band: P1 decodes a second at most (a T2 frame lasts 50 to 250 ms).
const NARROW_P1_TRIES: f64 = 15.0;

/// What the T2 receiver has found.
#[derive(Clone, Debug, Default)]
pub struct T2Status {
    /// 0 searching, 1 P1 found, 2 L1 decoded, 3 transport stream flowing.
    pub level: u8,
    pub s1: u8,
    pub fft_name: &'static str,
    pub gi: Option<u8>,
    pub pre: Option<L1Pre>,
    pub post: Option<L1Post>,
    pub plp: Option<PlpFec>,
    pub plp_id: Option<u32>,
    pub snr_db: f32,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub frames: u64,
    pub blocks_ok: u64,
    pub blocks_failed: u64,
    pub packets: u64,
    pub note: String,
    /// Partial band: the P1s decoded in a row with the same S1 / S2, and their spacing (seconds, the frame length).
    pub p1_count: u32,
    pub p1_spacing_s: Option<f64>,
    /// False when the S1 field was not in the band the radio passes.
    pub s1_seen: bool,
    /// Partial band: frames in a row whose P1 was followed by symbols with a cyclic prefix at the FFT size P1 gives;
    /// the guard interval last measured from them; L1-pre decoded and failed (frames).
    pub cp_frames: u32,
    pub gi_seen: Option<u8>,
    pub l1_ok: u64,
    pub l1_failed: u64,
}

struct Collect<'a>(&'a mut Vec<FecOut>, &'a mut u64);

impl TsSink for Collect<'_> {
    fn push_packet(&mut self, p: &[u8; TS_PACKET]) {
        *self.1 += 1;
        self.0.push(FecOut::Packet(*p));
    }
    fn mark_loss(&mut self) {
        self.0.push(FecOut::Loss);
    }
}

#[derive(Clone, Copy, Debug)]
struct P1Info {
    pos: i64,
    s1: u8,
    /// False when no S1 carrier was in the band the radio passes (S1 read as SISO).
    s1_seen: bool,
    s2: u8,
    cfo: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    /// Search the whole buffer for a P1.
    Search,
    /// Search a window around an expected P1 position.
    Expect(f64),
    /// A P1 at this position: process its frame.
    Frame(f64),
}

pub struct T2Demod {
    fs: f64,
    buf: Vec<Complex32>,
    base: i64,
    scan_pos: i64,
    phase: Phase,
    misses: usize,
    // signal
    p1: Option<P1Info>,
    fft_code: u8,
    n: usize,
    g: usize,
    gi: Option<u8>,
    n_p2: usize,
    cfo: f64,
    sro: f64,
    frame_syms: usize,
    last_p1: Option<f64>,
    pre: Option<L1Pre>,
    post: Option<L1Post>,
    pm: Option<PilotMap>,
    want_plp: Option<u32>,
    // work
    fft: Option<Fft>,
    p1fft: Fft,
    interp: GridInterp,
    bb: BbUnpacker,
    out: Vec<FecOut>,
    // stats
    frames: u64,
    blocks_ok: u64,
    blocks_failed: u64,
    packets: u64,
    snr_db: f32,
    /// Half-width (symbols) of the channel's time smoothing in the last frame; 0 linear interpolation.
    smooth: usize,
    level: u8,
    plp: Option<PlpFec>,
    plp_id: Option<u32>,
    note: String,
    l1_fails: usize,
    /// The band the radio passes (Hz relative to the tuned frequency) when it is narrower than the channel.
    narrow: Option<(f64, f64)>,
    p1_count: u32,
    p1_spacing: Option<f64>,
    last_p1_pos: Option<i64>,
    /// Partial band: P1 decodes still allowed (refilled at `NARROW_P1_TRIES` a second).
    p1_budget: f64,
    cp_frames: u32,
    gi_seen: Option<u8>,
    /// The P1 whose guard interval was checked last (partial band: every frame is checked).
    gi_checked: Option<f64>,
    l1_ok: u64,
    l1_failed: u64,
}

fn wrap_pi(v: f64) -> f64 {
    if !v.is_finite() {
        return 0.0;
    }
    let t = 2.0 * PI;
    v - t * ((v + PI) / t).floor()
}

/// The middle of three observations `d` symbols apart against their mean, over the symbols from `from`:
/// (sum of squared residuals, sum of the middles' power, count).
fn second_difference(obs: &[Vec<(usize, Complex32)>], d: usize, from: usize) -> (f64, f64, usize) {
    let (mut e, mut sp, mut cnt) = (0f64, 0f64, 0usize);
    if d == 0 {
        return (e, sp, cnt);
    }
    for o in obs {
        // observations are in symbol order; a and c are found by walking two cursors
        let (mut ia, mut ic) = (0usize, 0usize);
        for &(sb, b) in o {
            if sb < from + d {
                continue;
            }
            while ia < o.len() && o[ia].0 < sb - d {
                ia += 1;
            }
            while ic < o.len() && o[ic].0 < sb + d {
                ic += 1;
            }
            if ia < o.len() && o[ia].0 == sb - d && ic < o.len() && o[ic].0 == sb + d {
                let r = b - (o[ia].1 + o[ic].1) * 0.5;
                e += r.norm_sqr() as f64;
                sp += b.norm_sqr() as f64;
                cnt += 1;
            }
        }
    }
    (e, sp, cnt)
}

/// A straight line fitted to the observations within `half` symbols of `s`, at `s`.
fn local_linear(o: &[(usize, Complex32)], s: usize, half: usize) -> Complex32 {
    let lo = o.partition_point(|x| x.0 + half < s);
    let hi = o.partition_point(|x| x.0 <= s + half);
    if hi <= lo {
        // nothing near: the nearest observation
        let i = lo.min(o.len() - 1);
        return o[i].1;
    }
    let (mut n, mut st, mut stt) = (0f64, 0f64, 0f64);
    let (mut sv, mut stv) = (Complex32::new(0.0, 0.0), Complex32::new(0.0, 0.0));
    for &(t, v) in &o[lo..hi] {
        let t = t as f64 - s as f64;
        n += 1.0;
        st += t;
        stt += t * t;
        sv += v;
        stv += v * t as f32;
    }
    let den = n * stt - st * st;
    if den.abs() < 1e-9 {
        return sv / n as f32;
    }
    let slope = (stv * n as f32 - sv * st as f32) / den as f32;
    // the line at t = 0 (symbol s)
    (sv - slope * st as f32) / n as f32
}

mod data_symbols;
mod decode_l1;
mod narrow;
mod search;
