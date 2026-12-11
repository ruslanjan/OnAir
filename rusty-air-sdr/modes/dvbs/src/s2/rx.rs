// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-S2 receiver at the symbol level: timing recovered symbols (one per symbol, about unit power) in, decoded
//! BBFRAMEs out. It hunts for frames, fixes the carrier frequency, follows the frames and decodes them (LDPC and
//! BCH, frames in parallel with rayon), in order.

use super::fec::{DecodeWork, decode_frame};
use super::hunt::{HuntResult, hunt};
use super::phy::Dims;
use super::track::{Job, TrackStats, Tracker, acquire};
use rusty_air_sdr_core::Complex32;
use rayon::prelude::*;

const HUNT_KEEP: usize = 294_912;
const HUNT_WINDOW: usize = 262_144;
const HUNT_MIN: usize = 100_000;

/// One decoded (or failed) frame.
#[derive(Clone, Debug)]
pub struct DecodedFrame {
    /// Frame counter since the tracker started.
    pub seq: u64,
    pub dims: Dims,
    pub pilots: bool,
    /// The BBFRAME (`kbch / 8` bytes: the 10 header bytes, the data field, padding), BB descrambled, when LDPC
    /// and BCH succeeded.
    pub bbframe: Option<Vec<u8>>,
    pub iterations: usize,
    /// Bits the LDPC decoder corrected (a stand-in for the bit error rate before it).
    pub raw_errors: usize,
    /// Symbols of the PLFRAME (for the signal time).
    pub frame_symbols: usize,
}

/// Counters.
#[derive(Clone, Copy, Debug, Default)]
pub struct S2Stats {
    pub hunts: u64,
    pub locks: u64,
    pub fec_ok: u64,
    pub fec_bad: u64,
    pub ldpc_iter_avg: f32,
    pub ber_pre: f64,
    pub track: TrackStats,
}

/// The receiver.
pub struct S2SymbolRx {
    pl_code: u32,
    max_iter: usize,
    hunt_buf: Vec<Complex32>,
    since_try: usize,
    tracker: Option<Tracker>,
    jobs: Vec<Job>,
    /// The last hunt result that started the tracker.
    pub last_hunt: Option<HuntResult>,
    pub stats: S2Stats,
}

impl Default for S2SymbolRx {
    fn default() -> Self {
        Self::new(0)
    }
}

impl S2SymbolRx {
    /// `pl_code`: the physical layer scrambling code number (0 for broadcast).
    pub fn new(pl_code: u32) -> Self {
        S2SymbolRx {
            pl_code,
            max_iter: 40,
            hunt_buf: Vec::new(),
            since_try: usize::MAX / 2,
            tracker: None,
            jobs: Vec::new(),
            last_hunt: None,
            stats: S2Stats::default(),
        }
    }

    pub fn set_pl_code(&mut self, n: u32) {
        self.pl_code = n;
        self.reset();
    }

    pub fn set_max_iterations(&mut self, n: usize) {
        self.max_iter = n.clamp(1, 200);
    }

    pub fn reset(&mut self) {
        self.hunt_buf.clear();
        self.since_try = usize::MAX / 2;
        self.tracker = None;
        self.jobs.clear();
    }

    /// True while frames are being followed.
    pub fn tracking(&self) -> bool {
        self.tracker.is_some()
    }

    pub fn tracker(&self) -> Option<&Tracker> {
        self.tracker.as_ref()
    }

    /// Symbols waiting for the hunt.
    pub fn hunt_len(&self) -> usize {
        self.hunt_buf.len()
    }

    /// Pushes symbols; decoded frames are appended to `out`.
    pub fn push(&mut self, z: &[Complex32], out: &mut Vec<DecodedFrame>) {
        if let Some(t) = &mut self.tracker {
            // pipelined: the frames the last call cut out are decoded while the tracker works on these symbols
            let prev = std::mem::take(&mut self.jobs);
            let max_iter = self.max_iter;
            let mut fresh = Vec::new();
            let (_, done) = rayon::join(|| t.push(z, &mut fresh), || decode_jobs(&prev, max_iter));
            self.jobs = fresh;
            self.stats.track = t.stats;
            let lost = t.lost;
            self.account(&done);
            out.extend(done);
            if lost {
                log::info!("DVB-S2: frame synchronisation lost");
                self.tracker = None;
                self.hunt_buf.clear();
                self.since_try = usize::MAX / 2;
                self.decode(out);
            }
            return;
        }
        self.hunt_buf.extend_from_slice(z);
        self.since_try = self.since_try.saturating_add(z.len());
        if self.hunt_buf.len() > 2 * HUNT_KEEP {
            let d = self.hunt_buf.len() - HUNT_KEEP;
            self.hunt_buf.drain(..d);
        }
        if self.hunt_buf.len() >= HUNT_MIN && self.since_try >= 65536 {
            self.since_try = 0;
            self.try_hunt(out);
        }
        self.decode(out);
    }

    /// Runs the hunt now on what is buffered (end of a recording).
    pub fn flush(&mut self, out: &mut Vec<DecodedFrame>) {
        if self.tracker.is_none() && self.hunt_buf.len() >= 4000 {
            self.try_hunt(out);
        }
        self.decode(out);
    }

    fn try_hunt(&mut self, out: &mut Vec<DecodedFrame>) {
        self.stats.hunts += 1;
        let n = self.hunt_buf.len().min(HUNT_WINDOW);
        let start = self.hunt_buf.len() - n;
        let h = hunt(&self.hunt_buf[start..]);
        if !h.ok {
            return;
        }
        let a = acquire(&h, &self.hunt_buf[start..], self.pl_code).unwrap_or(h);
        log::info!(
            "DVB-S2: frames found, PLS code {}, {:.4} rad/symbol, Es/N0 {:.1} dB{}",
            a.code,
            a.phi,
            a.snr_db,
            if a.inverted {
                ", spectrum inverted"
            } else {
                ""
            }
        );
        self.stats.locks += 1;
        self.last_hunt = Some(a);
        let mut t = Tracker::new(&a, &self.hunt_buf[start..], self.pl_code);
        t.push(&[], &mut self.jobs);
        self.tracker = Some(t);
        self.hunt_buf.clear();
        self.decode(out);
    }

    /// Decodes the frames waiting.
    fn decode(&mut self, out: &mut Vec<DecodedFrame>) {
        if self.jobs.is_empty() {
            return;
        }
        let jobs = std::mem::take(&mut self.jobs);
        let res = decode_jobs(&jobs, self.max_iter);
        self.account(&res);
        out.extend(res);
    }

    fn account(&mut self, res: &[DecodedFrame]) {
        for f in res {
            if f.bbframe.is_some() {
                self.stats.fec_ok += 1;
                self.stats.ldpc_iter_avg += (f.iterations as f32 - self.stats.ldpc_iter_avg) * 0.05;
                let ber = f.raw_errors as f64 / f.dims.nldpc as f64;
                self.stats.ber_pre += (ber - self.stats.ber_pre) * 0.05;
            } else {
                self.stats.fec_bad += 1;
            }
        }
    }
}

/// LDPC and BCH of the frames, in parallel.
fn decode_jobs(jobs: &[Job], max_iter: usize) -> Vec<DecodedFrame> {
    if jobs.is_empty() {
        return Vec::new();
    }
    let one = |w: &mut DecodeWork, j: &Job| {
        let r = decode_frame(&j.syms, &j.dims, j.sigma2, max_iter, w);
        DecodedFrame {
            seq: j.seq,
            dims: j.dims,
            pilots: j.pilots,
            bbframe: r.bb,
            iterations: r.iterations,
            raw_errors: r.raw_errors,
            frame_symbols: j.frame_symbols,
        }
    };
    if jobs.len() == 1 {
        return vec![one(&mut DecodeWork::default(), &jobs[0])];
    }
    jobs.par_iter().map_init(DecodeWork::default, one).collect()
}
