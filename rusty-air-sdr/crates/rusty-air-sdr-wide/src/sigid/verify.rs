// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The proof: the decoders of the best candidates are run on the capture.
//!
//! The measurements of [`identify`] say what a signal looks like; many
//! modes look alike (4FSK at 4800 Bd is DMR, P25, NXDN, YSF or M17), and a
//! misread modulation class sinks the right row. A decoder that reads
//! frames out of the capture settles it. A decoder that reads nothing
//! proves nothing (a capture of a second holds no frame of a slow mode),
//! so it does not count against a candidate.
//!
//! Not every receiver's output is proof: a meter, a tone decoder or an
//! analogue demodulator reports on any carrier. The control is the same
//! capture played backwards: a frame with a sync word and a checksum is
//! not there any more, a measurement still is. Only a decoder that reads
//! the capture and not its mirror counts.

use super::*;
use std::time::{Duration, Instant};

/// Receivers tried at most per signal.
pub const MAX_TRIES: usize = 4;

/// Samples a receiver is given at most (at its own rate).
const MAX_FEED: usize = 6 << 20;

/// The time all the tries of one signal may take.
const BUDGET: Duration = Duration::from_secs(4);

/// [`identify`], then the decoders of the best `tries` candidates on the
/// same samples ([`verify`]).
pub fn identify_verified(x: &[Complex32], fs: f64, o: &Options, tries: usize) -> IdResult {
    let t0 = Instant::now();
    let mut r = identify_impl(x, fs, o);
    verify(x, fs, &mut r, tries);
    r.ms = t0.elapsed().as_secs_f64() * 1e3;
    r
}

/// Run the decoder of each of the first `tries` candidates that have one
/// on `x` (the samples `r` was made from). A candidate whose decoder reads
/// frames goes to the top with the count in its evidence; the confidences,
/// the verdict and the headline follow.
pub fn verify(x: &[Complex32], fs: f64, r: &mut IdResult, tries: usize) {
    if !r.f.valid || tries == 0 || !(fs > 0.0 && fs.is_finite()) {
        return;
    }
    let t0 = Instant::now();
    let x = &x[..x.len().min(4 << 20)];
    let mut base: Option<Vec<Complex32>> = None;
    let mut tried: Vec<(ModeId, usize)> = Vec::new();
    // receivers that report on the mirrored capture too
    let mut unsure: Vec<ModeId> = Vec::new();
    let centre = r.f.centre_hz;
    let rf = r.f.rf_hz;
    for i in 0..r.cands.len() {
        let Some(mode) = r.cands[i].mode else {
            continue;
        };
        if let Some(&(_, n)) = tried.iter().find(|t| t.0 == mode) {
            r.cands[i].decodes = Some(n);
            continue;
        }
        if tried.len() >= tries.min(MAX_TRIES) || t0.elapsed() > BUDGET {
            break;
        }
        let Some(info) = rusty_air_sdr_modes::registry::info(mode) else {
            continue;
        };
        let rate = info.sample_rate;
        // a receiver far wider than the capture cannot be fed from it
        if !(rate > 0.0 && rate <= 4.0 * fs) || x.len() as f64 * rate / fs > MAX_FEED as f64 {
            continue;
        }
        let b = base.get_or_insert_with(|| {
            let mut m = Vec::new();
            rusty_air_sdr_dsp::Mixer::new(fs, -centre).process(x, &mut m);
            m
        });
        let n = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            decode_count(mode, b, fs, rate, rf)
        }))
        .unwrap_or(0);
        let mut n = n;
        if n > 0 {
            let mut back = b.clone();
            back.reverse();
            let m = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                decode_count(mode, &back, fs, rate, rf)
            }))
            .unwrap_or(1);
            if m > 0 {
                n = 0;
                unsure.push(mode);
            }
        }
        tried.push((mode, n));
        r.cands[i].decodes = Some(n);
    }
    if tried.is_empty() {
        return;
    }
    let secs = x.len() as f64 / fs;
    let any = tried.iter().any(|t| t.1 > 0);
    for c in &mut r.cands {
        match c.decodes {
            Some(n) if n > 0 => {
                c.evidence.push(format!(
                    "its decoder read {n} frame{} from this capture",
                    if n == 1 { "" } else { "s" }
                ));
                // over every candidate that is only measured; among the
                // decoded the measurements still rank (frame counts of
                // two modes do not compare)
                c.score += 100.0;
            }
            Some(_) if c.mode.is_some_and(|m| unsure.contains(&m)) => c.evidence.push(
                "its receiver reports on this capture, and on its mirror too: no proof".into(),
            ),
            Some(_) => c.evidence.push(format!(
                "its decoder read nothing in {secs:.1} s (a longer capture may)"
            )),
            None => {}
        }
    }
    if !any {
        return;
    }
    r.cands.sort_by(|a, b| b.score.total_cmp(&a.score));
    for c in &mut r.cands {
        c.score = c.score.min(100.0);
    }
    calibrate(r);
    // frames are proof: the decoded candidates share at least 95 %
    let nd = r
        .cands
        .iter()
        .filter(|c| c.decodes.is_some_and(|n| n > 0))
        .count();
    let rest: f64 = r
        .cands
        .iter()
        .filter(|c| !c.decodes.is_some_and(|n| n > 0))
        .map(|c| c.confidence)
        .sum();
    let scale = if rest > 0.05 { 0.05 / rest } else { 1.0 };
    for c in &mut r.cands {
        if c.decodes.is_some_and(|n| n > 0) {
            c.confidence = c.confidence.max((1.0 - rest * scale) / nd as f64);
        } else {
            c.confidence *= scale;
        }
    }
    r.verdict = if nd == 1 {
        Verdict::Likely
    } else {
        Verdict::Ambiguous
    };
    r.headline = headline(r);
}

/// The frames the receiver of `mode` reads from `x` (at `fs`, the signal
/// at the centre).
fn decode_count(mode: ModeId, x: &[Complex32], fs: f64, rate: f64, rf: f64) -> usize {
    let Some(mut rx) = rusty_air_sdr_modes::registry::receiver(mode) else {
        return 0;
    };
    let mut y = Vec::new();
    if (rate / fs - 1.0).abs() < 1e-9 {
        y.extend_from_slice(x);
    } else {
        rusty_air_sdr_dsp::Resampler::new(fs, rate).process(x, &mut y);
    }
    rx.set_tuning(rf, 0.0);
    let mut n = 0;
    for block in y.chunks(16_384) {
        let mut out = rusty_air_sdr_core::RxOutput::default();
        rx.process(block, &mut out);
        n += out.decodes.len();
    }
    n += rx.flush().decodes.len();
    n.max(rx.status().decodes as usize)
}
