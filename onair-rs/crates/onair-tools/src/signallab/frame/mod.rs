// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Stage 5a: preamble, sync word and frame length. Bursty input: the bursts
//! are aligned at the end of their preamble and the leading bits they all
//! agree on are the sync word. Continuous input: the commonest non-trivial
//! window, grown to the pattern its occurrences share, and the bit-stream
//! autocorrelation for the frame period.

use super::Bits;
use super::linecode::invert;
use crate::util::{fft, next_pow2};
use num_complex::Complex64;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

mod preamble;
mod sync;

use preamble::{add_variants, agree, longest_preamble, trivial};
pub use preamble::{bit_autocorr, find_pattern, preamble_length};
pub use sync::{find_frames, find_sync_candidates, frames_for};

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct SyncCandidate {
    pub pattern: Bits,
    pub score: f64,
    pub hits: usize,
    pub inverted: bool,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct FrameInfo {
    /// Alternating bits before the sync word (typical).
    pub preamble_bits: usize,
    /// The best sync word.
    pub sync: SyncCandidate,
    pub sync_candidates: Vec<SyncCandidate>,
    /// Payload bits after the sync word, or the shortest when they vary.
    pub frame_bits: usize,
    pub variable_length: bool,
    /// Continuous streams: lags of the autocorrelation peaks.
    pub autocorr_peaks: Vec<usize>,
    /// The payloads after the sync word, aligned.
    pub frames: Vec<Bits>,
    /// Where each one started (bit index in its stream).
    pub frame_start: Vec<usize>,
    /// Which input stream.
    pub frame_stream: Vec<usize>,
}

/// Scores a sync pattern at a start: (score, hits).
type RateFn<'a> = &'a dyn Fn(i64, &[u8]) -> (f64, usize);
