// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GSM: a TDMA carrier of 200 kHz whose bursts come in 0.577 ms timeslots,
//! eight to a 4.615 ms frame.
//!
//! The usual measurements miss it. A downlink carrier that sends every slot
//! has a near-constant envelope with a dip between bursts, and the GMSK of
//! 270.833 kBd has no clean symbol line in a 2 Msps capture: weak cells read
//! "AM", strong ones "QAM", a single call (one slot in eight) "QAM bursts"
//! and four carriers side by side "OFDM, Tu 4615 us", the frame itself.
//!
//! What gives it away is time, not shape. A slot that carries nothing has a
//! dummy burst, the same 148 bits every time, so the samples repeat one slot
//! and one frame later; a traffic carrier with one call repeats its slot's
//! training sequence a frame later. The correlation of the signal with
//! itself 4.615 ms later stands far over its correlation at lags that are no
//! multiple of a slot (a plain carrier correlates at every lag and fails).

use super::*;

/// One GSM timeslot: 156.25 symbols of 6 / 1625 ms.
pub(super) const SLOT_SEC: f64 = 156.25 * 6.0 / 1.625e6;
/// One TDMA frame: eight slots.
pub(super) const FRAME_SEC: f64 = 8.0 * SLOT_SEC;
/// The symbol rate.
pub(super) const GSM_RATE: f64 = 1.625e6 / 6.0;

/// Lags that are no multiple of a slot (in slots): the level any signal
/// correlates at by its own shape.
const REF_SLOTS: [f64; 3] = [0.61, 1.43, 2.71];

/// The frame correlation a GSM carrier reaches at least, how far over the
/// reference lags (difference and ratio), and the widths it may have.
const MIN_FRAME: f64 = 0.08;
const MIN_OVER: f64 = 0.06;
const MIN_RATIO: f64 = 3.0;
const MIN_WIDTH: f64 = 120e3;
const MAX_WIDTH: f64 = 2.5e6;

/// The normalised correlation of `y` with itself `lag_sec` later
/// (a fractional lag, linearly interpolated).
fn self_corr(y: &[Complex32], fs: f64, lag_sec: f64) -> f64 {
    let lag = lag_sec * fs;
    let l0 = lag.floor() as usize;
    let fr = (lag - l0 as f64) as f32;
    if y.len() < l0 + 2 + 1024 {
        return 0.0;
    }
    let n = y.len() - l0 - 1;
    let (mut acc, mut p) = (Complex32::default(), 0.0f64);
    for i in 0..n {
        let d = y[i + l0] * (1.0 - fr) + y[i + l0 + 1] * fr;
        acc += d * y[i].conj();
        p += y[i].norm_sqr() as f64;
    }
    if p <= 0.0 {
        return 0.0;
    }
    acc.norm() as f64 / p
}

/// The correlation one frame and one slot later when the signal repeats
/// like GSM, else None. `sig_w` is the signal's width (several carriers side
/// by side count as one signal).
pub(super) fn gsm_test(w: &Work, sig_w: f64) -> Option<(f64, f64)> {
    // the slot needs resolving to a fraction of a symbol
    if !(MIN_WIDTH..=MAX_WIDTH).contains(&sig_w) || w.fsd < 0.8 * GSM_RATE {
        return None;
    }
    // two seconds are plenty and keep a wide capture quick
    let y = &w.y[..w.y.len().min((2.0 * w.fsd) as usize)];
    if (y.len() as f64) < 20.0 * FRAME_SEC * w.fsd {
        return None;
    }
    let frame = self_corr(y, w.fsd, FRAME_SEC);
    if frame < MIN_FRAME {
        return None;
    }
    let refc = REF_SLOTS
        .iter()
        .map(|k| self_corr(y, w.fsd, k * SLOT_SEC))
        .fold(0.0, f64::max);
    if frame - refc < MIN_OVER || frame < MIN_RATIO * refc {
        return None;
    }
    Some((frame, self_corr(y, w.fsd, SLOT_SEC)))
}
