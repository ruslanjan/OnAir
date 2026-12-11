// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The identifier's capture (port of the C++ `sigid::Capture`): an engine
//! tap that, when armed, copies source IQ until it has enough, then runs
//! [`sigid::identify`] (one region) or identifies every signal of the span
//! on a thread of its own. While not armed the tap copies nothing.

use crate::sigid::{self, IdResult, Region};
use rusty_air_sdr_core::{Complex32, Hz};
use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, TapMask, Tuning};
use std::sync::{Arc, Mutex};

/// Most samples one capture keeps (32 MB).
pub const MAX_SAMPLES: usize = 4 << 20;

/// What to capture.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Job {
    /// One signal: the region (Hz from the span centre); lo == hi: the strongest.
    One { lo_hz: f64, hi_hz: f64 },
    /// The signal at `hz` (from the span centre), however wide it is; a
    /// channel of `width_hz` around `hz` when there is none.
    At { hz: f64, width_hz: f64 },
    /// Every signal of the span (at most `max_n`).
    All { max_n: usize },
}

/// The state of the capture.
#[derive(Debug, Clone, Default)]
pub enum CaptureState {
    #[default]
    Idle,
    /// Collecting: the share collected (0 ..= 1).
    Collecting(f32),
    Working,
    /// The result of the last job.
    Done(Arc<CaptureResult>),
}

/// The result of a job.
#[derive(Debug, Clone, Default)]
pub struct CaptureResult {
    /// The span: centre and rate.
    pub center: Hz,
    pub rate: f64,
    /// One result per signal (one for [`Job::One`]).
    pub found: Vec<(Region, IdResult)>,
    pub seq: u64,
}

#[derive(Default)]
struct Inner {
    job: Option<Job>,
    /// Seconds to collect (0: the C++ rule).
    secs: f64,
    /// Samples to collect (0: not known before the first block).
    want: usize,
    buf: Vec<Complex32>,
    center: Hz,
    rate: f64,
    /// The part of the span with real signal (`Tuning::valid_span`).
    span: (Hz, Hz),
    state: CaptureState,
    seq: u64,
}

/// The handle (cheap to clone): start a job, read the state.
#[derive(Clone, Default)]
pub struct Capture {
    inner: Arc<Mutex<Inner>>,
}

impl Capture {
    pub fn new() -> Capture {
        Capture::default()
    }

    /// A tap for an engine that feeds this capture.
    pub fn tap(&self) -> IdentifierTap {
        IdentifierTap {
            inner: self.inner.clone(),
        }
    }

    /// Start a job of `seconds` of signal (0: the C++ rule,
    /// [`sigid::capture_seconds`]). A running job is dropped.
    pub fn start(&self, job: Job, seconds: f64) {
        if let Ok(mut g) = self.inner.lock() {
            g.job = Some(job);
            g.want = 0;
            g.buf.clear();
            g.rate = 0.0;
            g.state = CaptureState::Collecting(0.0);
            g.secs = if seconds > 0.0 && seconds.is_finite() {
                seconds
            } else {
                0.0
            };
        }
    }

    /// Do a job on samples that are already there (a recording, a test),
    /// on this thread; the state is `Done` after it.
    pub fn run_now(&self, job: Job, x: &[Complex32], center: Hz, rate: f64) {
        let res = run(job, x, center, rate, (-rate, rate), 0);
        if let Ok(mut g) = self.inner.lock() {
            g.job = None;
            g.state = CaptureState::Done(Arc::new(res));
        }
    }

    pub fn cancel(&self) {
        if let Ok(mut g) = self.inner.lock() {
            g.job = None;
            g.buf = Vec::new();
            g.state = CaptureState::Idle;
        }
    }

    pub fn state(&self) -> CaptureState {
        self.inner
            .lock()
            .map(|g| g.state.clone())
            .unwrap_or_default()
    }

    fn feed(inner: &Arc<Mutex<Inner>>, x: &[Complex32], t: &Tuning) {
        let (center, rate, span) = (t.center, t.source_rate, t.valid_span());
        // try_lock: the engine thread never waits for the panel
        let Ok(mut g) = inner.try_lock() else { return };
        let Some(job) = g.job else { return };
        if !(rate > 0.0) {
            return;
        }
        if g.rate != rate || g.center != center || g.span != span {
            // a new span (or the first block): start again
            g.buf.clear();
            g.rate = rate;
            g.center = center;
            g.span = span;
            let secs = if g.secs > 0.0 {
                g.secs
            } else {
                sigid::capture_seconds(rate)
            };
            g.want = ((secs * rate) as usize).clamp(4096, MAX_SAMPLES);
        }
        let room = g.want.saturating_sub(g.buf.len());
        let take = room.min(x.len());
        g.buf.extend_from_slice(&x[..take]);
        let done = g.buf.len() >= g.want;
        g.state = CaptureState::Collecting(g.buf.len() as f32 / g.want.max(1) as f32);
        if !done {
            return;
        }
        g.job = None;
        g.state = CaptureState::Working;
        g.seq += 1;
        let seq = g.seq;
        let buf = std::mem::take(&mut g.buf);
        drop(g);
        let inner = inner.clone();
        let spawned = std::thread::Builder::new()
            .name("rusty-air-sdr-sigid".into())
            .spawn(move || {
                let res = std::panic::catch_unwind(|| run(job, &buf, center, rate, span, seq));
                if let Ok(mut g) = inner.lock()
                    && g.seq == seq
                {
                    g.state = match res {
                        Ok(r) => CaptureState::Done(Arc::new(r)),
                        Err(_) => CaptureState::Idle,
                    };
                }
            });
        if spawned.is_err() {
            log::warn!("wide: cannot start the identifier thread");
        }
    }
}

/// Identify. `span`: the part of the span with real signal; a region
/// outside it (the wrapped edge of tune beside) is not identified.
fn run(
    job: Job,
    x: &[Complex32],
    center: Hz,
    rate: f64,
    span: (Hz, Hz),
    seq: u64,
) -> CaptureResult {
    let mut found = Vec::new();
    let (lo_ok, hi_ok) = span;
    let whole = lo_ok <= -rate / 2.0 && hi_ok >= rate / 2.0;
    match job {
        Job::At { hz, width_hz } => {
            // the tuned mode's width is not the signal's: a 25 kHz carrier
            // under a 12.5 kHz or a 200 kHz mode is measured whole
            let reg = sigid::region_at(x, rate, hz, width_hz.max(rate / 4096.0 * 8.0));
            let pad = (reg.bw_hz * 0.15).max(rate / 4096.0 * 2.0);
            let one = Job::One {
                lo_hz: reg.lo_hz - pad,
                hi_hz: reg.hi_hz + pad,
            };
            return run(one, x, center, rate, span, seq);
        }
        Job::One { lo_hz, hi_hz } if !whole => {
            // the strongest (lo == hi): only in the valid part
            let (lo, hi) = if lo_hz == hi_hz {
                (lo_ok, hi_ok)
            } else {
                (lo_hz.max(lo_ok), hi_hz.min(hi_ok))
            };
            if lo < hi {
                return run(
                    Job::One {
                        lo_hz: lo,
                        hi_hz: hi,
                    },
                    x,
                    center,
                    rate,
                    (-rate, rate),
                    seq,
                );
            }
        }
        Job::One { lo_hz, hi_hz } => {
            let o = sigid::Options {
                rf_hz: center,
                lo_hz,
                hi_hz,
            };
            let r = sigid::identify_verified(x, rate, &o, sigid::MAX_TRIES);
            let reg = Region {
                lo_hz,
                hi_hz,
                centre_hz: r.f.centre_hz,
                bw_hz: r.f.obw_hz,
                snr_db: r.f.snr_db,
                power_db: r.f.power_db,
            };
            found.push((reg, r));
        }
        Job::All { max_n } => {
            let inside = |r: &Region| r.lo_hz >= lo_ok && r.hi_hz <= hi_ok;
            for reg in sigid::find_regions(x, rate, max_n, 8.0)
                .into_iter()
                .filter(inside)
            {
                let pad = (reg.bw_hz * 0.1).max(rate / 4096.0 * 2.0);
                let o = sigid::Options {
                    rf_hz: center,
                    lo_hz: reg.lo_hz - pad,
                    hi_hz: reg.hi_hz + pad,
                };
                // two decoders per signal: a span may hold a dozen
                found.push((reg, sigid::identify_verified(x, rate, &o, 2)));
            }
        }
    }
    CaptureResult {
        center,
        rate,
        found,
        seq,
    }
}

/// The engine tap of a [`Capture`]. (Not `rusty_air_sdr_tools::CaptureTap`: that tap sends blocks to a buffer; this one
/// collects a fixed length for the identifier and copies nothing while it is not armed.)
pub struct IdentifierTap {
    inner: Arc<Mutex<Inner>>,
}

impl Tap for IdentifierTap {
    fn name(&self) -> &str {
        "wide identifier"
    }
    fn wants(&self) -> TapMask {
        TapMask::IQ
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        if let TapEvent::Iq { samples, tuning } = ev {
            Capture::feed(&self.inner, samples, tuning);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_core::ModeId;
    use rusty_air_sdr_engine::Tuning;
    use std::time::{Duration, Instant};

    #[test]
    fn capture_a_tone_and_identify_it() {
        let cap = Capture::new();
        assert!(matches!(cap.state(), CaptureState::Idle));
        let mut tap = cap.tap();
        let fs = 250e3;
        let t = Tuning {
            mode: ModeId("fm"),
            center: 100e6,
            offset: 0.0,
            source_rate: fs,
            channel_rate: 48e3,
            dc_shift: 0.0,
        };
        let mut seed = 12345u64;
        let mut rnd = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 40) as f32 / (1u64 << 24) as f32 - 0.5
        };
        let blk: Vec<Complex32> = (0..250_000)
            .map(|i| {
                let a = std::f64::consts::TAU * 40e3 * i as f64 / fs;
                Complex32::new(a.cos() as f32, a.sin() as f32) * 0.3
                    + Complex32::new(rnd(), rnd()) * 0.003
            })
            .collect();
        let mut ctx = TapCtx::default();
        // not armed: nothing kept
        tap.event(
            &TapEvent::Iq {
                samples: &blk,
                tuning: &t,
            },
            &mut ctx,
        );
        assert!(matches!(cap.state(), CaptureState::Idle));
        // 1 s: a carrier goes down to 4 kHz, and 2048 samples at that rate are needed
        cap.start(Job::All { max_n: 4 }, 1.0);
        for ch in blk.chunks(16_384) {
            tap.event(
                &TapEvent::Iq {
                    samples: ch,
                    tuning: &t,
                },
                &mut ctx,
            );
        }
        let end = Instant::now() + Duration::from_secs(30);
        let res = loop {
            if let CaptureState::Done(r) = cap.state() {
                break r;
            }
            assert!(Instant::now() < end, "{:?}", cap.state());
            std::thread::sleep(Duration::from_millis(10));
        };
        assert_eq!(res.found.len(), 1);
        assert!((res.found[0].0.centre_hz - 40e3).abs() < 1e3);
        assert_eq!(
            res.found[0].1.f.module,
            sigid::Mod::Carrier,
            "{}",
            sigid::to_text(&res.found[0].1)
        );
        cap.cancel();
        assert!(matches!(cap.state(), CaptureState::Idle));
    }
}
