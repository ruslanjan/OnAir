// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FLEX receiver (after the FLEX part of core/src/pager/pager_rx.cpp).
//!
//! Channel filter (about +-10 kHz: the 4-level speeds need it) and FM discriminator, kept as a running sum in a ring, so the mean frequency
//! over any symbol window is one subtraction. The searcher looks at every sample for the 32-bit marker in the middle of sync 1 (1600 baud,
//! either polarity) and reads the 16-bit sync code A before it, which gives the speed. Locked, it reads the complement of code A, the
//! complement of the marker's first half and the frame information word (FIW, BCH-checked and with its own checksum), switches to the data
//! rate, takes the centre and the outer amplitude from the dotting of sync 2, then reads the 11 blocks of each phase (2 or 4 levels, one,
//! two or four interleaved phases). Code words the BCH code alone cannot repair get a soft (Chase) repair from the symbol reliabilities;
//! the phase decoding (block information word, addresses, vectors, pages) is `rusty_air_sdr_pager::flex`. The symbol clock follows the data
//! (early-late on the symbol means).

use super::signal::speed_name;
use crate::util;
use rusty_air_sdr_core::{Complex32, Decode, ModeId, RxOutput, RxStatus};
use rusty_air_sdr_dsp::{ComplexFir, fir};
use rusty_air_sdr_pager::bch::{correct_word, encode_word, rev21};
use rusty_air_sdr_pager::flex::{
    self, MODES as SPEEDS, Mode, PHASE_BITS, PHASE_WORDS, Page, PhaseStat, T_ALPHA, T_BINARY,
    T_NUMERIC, T_SECURE, T_TONE, decode_phase, fiw_check, mode_for_code,
};

const WORK: f64 = 48_000.0;
const RING: usize = 16384;
const MASK: usize = RING - 1;
/// rad/sample: the smallest mean deviation of a sync (the full 4.8 kHz is 0.63).
const MIN_AMP: f64 = 0.2;
const TIMING_GAIN: f64 = 0.02;
/// Soft repair of message and vector words: any of the least reliable bits may be overruled (a wrong one only damages a text).
const DOUBT_TEXT: f32 = 1.5;
/// Soft repair of the FIW, BIW and address words: only bits nearer the threshold than 0.6 of the outer amplitude.
const DOUBT: f32 = 0.6;
const MARKER: u32 = super::signal::MARKER;
/// Bit errors allowed in the 32-bit marker. Four, not three: the first frame after a transmitter keys up has its sync 1 bent by
/// the carrier settling (seen on an off-air 6400/4 recording, where a fourth error cost the frame from about 40 dB SNR down). The
/// sync code, its complement and the FIW checks reject a wrong lock.
const MARKER_ERRORS: u32 = 4;

/// Soft-decision repair of a code word (Chase): when the BCH code cannot repair the hard decisions, flip each combination of up to three of
/// the six least reliable bits and repair again. Of the code words found, the one whose changed bits are the least reliable wins; it must
/// differ from the hard decisions in at most `max_err` bits, all below `doubt`. `rel[k]`: reliability of transmitted bit k (bit 31 - k).
/// Returns the word to hand on (which the plain repair then accepts), or `w` unchanged.
pub fn chase_word(w: u32, rel: &[f32; 32], doubt: f32, max_err: u32) -> u32 {
    if correct_word(w).ok {
        return w;
    }
    let mut order: [usize; 32] = std::array::from_fn(|k| k);
    order.sort_by(|&a, &b| rel[a].total_cmp(&rel[b]));
    let idx = &order[..6];
    let mut best_w = w;
    let mut best_m = f32::INFINITY;
    for mask in 1u32..64 {
        if mask.count_ones() > 3 {
            continue;
        }
        let mut flip = 0u32;
        for (i, &k) in idx.iter().enumerate() {
            if mask & (1 << i) != 0 {
                flip |= 1 << (31 - k);
            }
        }
        let f = correct_word(w ^ flip);
        if !f.ok {
            continue;
        }
        let e = w ^ encode_word(f.data);
        if e.count_ones() > max_err {
            continue;
        }
        let mut m = 0.0;
        let mut sure = false;
        for (k, &r) in rel.iter().enumerate() {
            if e & (1 << (31 - k)) != 0 {
                m += r;
                sure |= r >= doubt;
            }
        }
        if sure || m >= best_m {
            continue;
        }
        best_m = m;
        best_w = w ^ flip;
    }
    best_w
}

#[derive(Clone, Copy, Default)]
struct Hit {
    score: f64,
    mean: f64,
    pol: f64,
    code: u16,
    at: i64,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Stage {
    /// The complement of the sync code.
    NotCode,
    /// The complement of the marker's first half.
    NotMarker,
    Fiw,
    /// Sync 2: dotting at the data rate.
    Sync2,
    Data,
}

struct Lock {
    mode: Mode,
    pol: f64,
    m: f64,
    amp: f64,
    sps: f64,
    w: i64,
    delta: i64,
    t_next: f64,
    stage: Stage,
    cnt: usize,
    acc: u32,
    rel: [f32; 32],
    /// Sums of the straight-line fit of the known symbols after the marker (see `fit_known`): direction d, value x, d*d, d*x, count;
    /// and the number of them on the wrong side of the centre.
    fit: [f64; 5],
    fit_wrong: u32,
    sx: f64,
    sa: f64,
    sn: usize,
    cycle: i32,
    frame: i32,
    data_idx: usize,
    data_total: usize,
}

pub struct FlexReceiver {
    id: ModeId,
    chan: ComplexFir,
    prev: Complex32,
    ring: Vec<f64>,
    acc: f64,
    /// Index of the newest sample (-1 before the first).
    cur: i64,
    peak: Option<(Hit, i32)>,
    lock: Option<Lock>,
    fb: [Vec<u8>; 4],
    fr: [Vec<f32>; 4],
    // status
    power: f64,
    np: u64,
    level: f32,
    pages: u64,
    frames: u64,
    words_ok: u64,
    words_fixed: u64,
    words_failed: u64,
    last_speed: i32,
    snr: Option<f32>,
}

impl Default for FlexReceiver {
    fn default() -> Self {
        Self::new(super::ID)
    }
}

mod sym;

impl FlexReceiver {
    pub fn new(id: ModeId) -> Self {
        // +-4.8 kHz plus half the 3200 baud symbol rate, with room for a tuning error
        let taps = fir::lowpass_taps(10_000.0 / WORK as f32, 4_000.0 / WORK as f32);
        FlexReceiver {
            id,
            chan: ComplexFir::new(taps),
            prev: Complex32::default(),
            ring: vec![0.0; RING],
            acc: 0.0,
            cur: -1,
            peak: None,
            lock: None,
            fb: Default::default(),
            fr: Default::default(),
            power: 0.0,
            np: 0,
            level: -200.0,
            pages: 0,
            frames: 0,
            words_ok: 0,
            words_fixed: 0,
            words_failed: 0,
            last_speed: 0,
            snr: None,
        }
    }

    /// Mean discriminator value of the `w` samples ending at (and including) sample `idx`.
    fn v(&self, idx: i64, w: i64) -> f64 {
        if w <= 0 || idx < w || idx > self.cur || idx - w <= self.cur - RING as i64 {
            return 0.0;
        }
        (self.ring[idx as usize & MASK] - self.ring[(idx - w) as usize & MASK]) / w as f64
    }

    fn eval_flex(&self) -> Option<Hit> {
        let cur = self.cur;
        // the marker's 32 symbols and the 16 of the code before them, 30 samples each
        if cur < (48 * 30 + 2) as i64 {
            return None;
        }
        let mut x = [0f64; 32];
        let mut mean = 0.0;
        for (k, xk) in x.iter_mut().enumerate() {
            *xk = self.v(cur - ((31 - k) * 30) as i64, 30);
            mean += *xk;
        }
        mean /= 32.0;
        let mut word = 0u32;
        for &xk in &x {
            word = (word << 1) | u32::from(xk < mean);
        }
        let mism = (word ^ MARKER).count_ones();
        let pol = if mism <= MARKER_ERRORS {
            1.0
        } else if mism >= 32 - MARKER_ERRORS {
            -1.0
        } else {
            return None;
        };
        let mut score = 0.0;
        for (k, &xk) in x.iter().enumerate() {
            let s = if (MARKER >> (31 - k)) & 1 != 0 {
                -1.0
            } else {
                1.0
            };
            score += s * (xk - mean);
        }
        score *= pol / 32.0;
        if score < MIN_AMP {
            return None;
        }
        let mut code = 0u16;
        for j in 0..16 {
            let xv = self.v(cur - ((32 + 15 - j) * 30) as i64, 30);
            let b = if pol > 0.0 { xv < mean } else { xv > mean };
            code = (code << 1) | u16::from(b);
        }
        mode_for_code(code, 3)?;
        Some(Hit {
            score,
            mean,
            pol,
            code,
            at: cur,
        })
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let x = util::clean(x);
            self.power += f64::from(x.norm_sqr());
            self.np += 1;
            if self.np >= 12_000 {
                self.level = util::db(self.power / self.np as f64);
                self.power = 0.0;
                self.np = 0;
            }
            let y = self.chan.process_sample(x);
            let d = y * self.prev.conj();
            self.prev = y;
            let f = if d.norm_sqr() > 1e-30 {
                f64::from(d.im).atan2(f64::from(d.re))
            } else {
                0.0
            };
            self.acc += if f.is_finite() { f } else { 0.0 };
            if !self.acc.is_finite() || self.acc.abs() > 1e12 {
                // keep the running sum bounded; the windows straddling this sample are lost, nothing else
                self.acc = 0.0;
            }
            self.cur += 1;
            self.ring[self.cur as usize & MASK] = self.acc;
            self.step(out);
        }
    }

    fn step(&mut self, out: &mut RxOutput) {
        if self.lock.is_some() {
            self.advance(out);
            return;
        }
        if let Some((best, hold)) = self.peak {
            let mut best = best;
            if let Some(h) = self.eval_flex()
                && h.score > best.score
            {
                best = h;
            }
            if hold <= 1 {
                self.peak = None;
                self.start_lock(best);
            } else {
                self.peak = Some((best, hold - 1));
            }
            return;
        }
        if let Some(h) = self.eval_flex() {
            self.peak = Some((h, 18));
        }
    }

    fn start_lock(&mut self, hit: Hit) {
        let Some(mi) = mode_for_code(hit.code, 3) else {
            return;
        };
        self.lock = Some(Lock {
            mode: SPEEDS[mi],
            pol: hit.pol,
            m: hit.mean,
            amp: hit.score.max(0.1),
            sps: 30.0,
            w: 30,
            delta: 8,
            t_next: hit.at as f64 + 30.0,
            stage: Stage::NotCode,
            cnt: 0,
            acc: 0,
            rel: [0.0; 32],
            fit: [0.0; 5],
            fit_wrong: 0,
            sx: 0.0,
            sa: 0.0,
            sn: 0,
            cycle: -1,
            frame: -1,
            data_idx: 0,
            data_total: 0,
        });
    }

    fn advance(&mut self, out: &mut RxOutput) {
        loop {
            let Some(l) = self.lock.as_ref() else { return };
            let idx = l.t_next.round() as i64;
            if idx + l.delta > self.cur {
                return;
            }
            if idx - l.delta - l.w < self.cur - RING as i64 + 8 {
                self.lock = None; // fell too far behind
                return;
            }
            let (w, delta, m, amp, sps) = (l.w, l.delta, l.m, l.amp, l.sps);
            let x = self.v(idx, w);
            let e = ((self.v(idx + delta, w) - m).abs() - (self.v(idx - delta, w) - m).abs())
                / amp.max(0.05);
            let adj = (TIMING_GAIN * e * sps * 0.5).clamp(-1.0, 1.0);
            let t_cur = l.t_next;
            let rebased = self.symbol(x, t_cur, out);
            if let Some(l) = self.lock.as_mut()
                && !rebased
            {
                l.t_next = t_cur + l.sps + adj;
            }
        }
    }

    pub fn status(&self) -> RxStatus {
        let speed = self
            .lock
            .as_ref()
            .map(|l| l.mode.speed)
            .unwrap_or(self.last_speed);
        RxStatus {
            locked: self.lock.is_some(),
            level_db: self.level,
            snr_db: self.snr,
            text: format!(
                "FLEX{}{}: {} frames, {} pages; code words {} ok, {} repaired, {} lost",
                if speed > 0 { " " } else { "" },
                if speed > 0 { speed_name(speed) } else { "" },
                self.frames,
                self.pages,
                self.words_ok,
                self.words_fixed,
                self.words_failed
            ),
            decodes: self.pages,
        }
    }
}
