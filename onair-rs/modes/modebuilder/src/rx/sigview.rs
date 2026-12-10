// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The Signal view of the receiver (port of `SignalView` and `view()` of
//! core/src/modebuilder/rx.cpp): the symbol-timed values of the last symbols
//! as a histogram (OOK, ASK, FSK, GFSK, GMSK) or as constellation points
//! (PSK), with the measured level centres, the separation of the clusters,
//! the deviation and the carrier offset.

use std::f64::consts::PI;

use super::{Cf, Core, wrap};
use crate::def::Mod;

/// The symbols that the view keeps.
const CAP: usize = 2048;
/// The symbols that are necessary before the view says anything.
const MIN: usize = 64;
/// Bins of the histogram.
pub const BINS: usize = 64;

/// The last symbols at the strobe.
#[derive(Debug, Clone, Default)]
pub(super) struct SigBuf {
    /// FSK: in deviations; envelope: amplitude.
    r: Vec<f32>,
    /// PSK: the point after carrier recovery.
    z: Vec<Cf>,
    lvl: Vec<u8>,
    pos: usize,
    cnt: usize,
    lo: f64,
    hi: f64,
    cfreq: f64,
}

impl SigBuf {
    pub(super) fn clear(&mut self) {
        *self = SigBuf { lo: -1.0, hi: 1.0, ..SigBuf::default() };
    }

    fn push(&mut self, r: f32, z: Cf, level: usize) {
        if self.r.len() < CAP {
            self.r.resize(CAP, 0.0);
            self.z.resize(CAP, Cf::default());
            self.lvl.resize(CAP, 0);
        }
        self.r[self.pos] = r;
        self.z[self.pos] = z;
        self.lvl[self.pos] = level.min(255) as u8;
        self.pos = (self.pos + 1) % CAP;
        self.cnt = (self.cnt + 1).min(CAP);
    }

    /// A symbol of an envelope or frequency receiver, with the slicer levels now.
    pub(super) fn push_level(&mut self, r: f64, level: usize, lo: f64, hi: f64) {
        self.push(r as f32, Cf::default(), level);
        self.lo = lo;
        self.hi = hi;
    }

    /// A symbol of a PSK receiver, with the carrier loop frequency now.
    pub(super) fn push_point(&mut self, z: Cf, idx: usize, cfreq: f64) {
        self.push(0.0, z, idx);
        self.cfreq = cfreq;
    }

    /// Indexes of the kept symbols, oldest first.
    fn order(&self) -> impl Iterator<Item = usize> + '_ {
        let first = (self.pos + CAP - self.cnt) % CAP;
        (0..self.cnt).map(move |i| (first + i) % CAP)
    }
}

/// What the receiver measured on the last symbols.
#[derive(Debug, Clone, PartialEq)]
pub struct SignalView {
    /// Enough symbols (64) to say anything.
    pub have: bool,
    /// The level clusters (PSK: the points) are separate: separation >= 4.
    pub resolved: bool,
    pub modulation: Mod,
    pub levels: usize,
    /// `levels` when resolved, else 0.
    pub clusters: usize,
    /// Symbols in the view.
    pub samples: usize,
    /// Not PSK: 64 bins of the symbol-timed values, x in `unit`.
    pub hist: Vec<f32>,
    pub hist_min: f64,
    pub hist_max: f64,
    /// "Hz", or "" (amplitude, 1 = full scale).
    pub unit: &'static str,
    /// The measured level centres, ascending (empty until resolved).
    pub centres: Vec<f64>,
    /// The decision thresholds of the slicer now (same unit).
    pub thresholds: Vec<f64>,
    /// The midpoints between the measured centres.
    pub measured_thresholds: Vec<f64>,
    /// The distance of the nearest clusters divided by their spread.
    pub separation: f64,
    /// Eye SNR from the cluster spread; PSK: Es/N0 from the EVM.
    pub snr_db: f64,
    /// PSK only.
    pub ebn0_db: f64,
    /// PSK only.
    pub evm_pct: f64,
    /// FSK: the measured deviation of the outer tones.
    pub deviation_hz: f64,
    /// FSK and PSK: the carrier offset that stays after the definition's offset.
    pub offset_hz: f64,
    /// PSK: the last symbol points (the ideal points have radius 1).
    pub points: Vec<[f32; 2]>,
}

impl Default for SignalView {
    fn default() -> Self {
        SignalView {
            have: false,
            resolved: false,
            modulation: Mod::Fsk,
            levels: 2,
            clusters: 0,
            samples: 0,
            hist: Vec::new(),
            hist_min: 0.0,
            hist_max: 1.0,
            unit: "",
            centres: Vec::new(),
            thresholds: Vec::new(),
            measured_thresholds: Vec::new(),
            separation: 0.0,
            snr_db: 0.0,
            ebn0_db: 0.0,
            evm_pct: 0.0,
            deviation_hz: 0.0,
            offset_hz: 0.0,
            points: Vec::new(),
        }
    }
}

impl Core {
    /// The view takes a symbol only while the signal is there: not in the
    /// squelch hang time after a burst, and not while the levels or the
    /// carrier loop settle at the start of a burst.
    pub(super) fn present(&self) -> bool {
        self.open && self.since_open > if self.psk { 48 } else { 24 } && self.pw_s > self.noise * self.thr_lin.max(4.0)
    }

    /// The Signal view of the last symbols.
    pub fn signal_view(&self) -> SignalView {
        let b = &self.sig;
        let m = self.m;
        let mut v = SignalView { modulation: self.d.modulation, levels: m, samples: b.cnt, ..SignalView::default() };
        if b.cnt < MIN {
            return v;
        }
        v.have = true;
        if self.psk { self.view_psk(&mut v) } else { self.view_levels(&mut v) }
        v
    }

    fn view_psk(&self, v: &mut SignalView) {
        let (b, m, n) = (&self.sig, self.m, self.sig.cnt as f64);
        let step = 2.0 * PI / m as f64;
        // Least-squares gain onto the ideal points: the constellation and
        // the EVM do not depend on the level of the AGC.
        let num: f64 = b
            .order()
            .map(|k| {
                let ang = step * f64::from(b.lvl[k]);
                f64::from(b.z[k].re) * ang.cos() + f64::from(b.z[k].im) * ang.sin()
            })
            .sum();
        let gain = if num > 1e-9 { n / num } else { 1.0 };
        let (mut e2, mut p2) = (0.0, 0.0);
        for k in b.order() {
            let ang = step * f64::from(b.lvl[k]);
            let (re, im) = (f64::from(b.z[k].re), f64::from(b.z[k].im));
            let pe = wrap(im.atan2(re) - ang);
            p2 += pe * pe;
            let (dx, dy) = (gain * re - ang.cos(), gain * im - ang.sin());
            e2 += dx * dx + dy * dy;
        }
        let evm = (e2 / n).sqrt();
        v.evm_pct = 100.0 * evm;
        // The decision is made on the phase: the angle between adjacent
        // points divided by the RMS phase error.
        v.separation = (step / (p2 / n).sqrt().max(1e-6)).min(99.0);
        v.snr_db = -20.0 * evm.max(1e-6).log10();
        v.ebn0_db = v.snr_db - 10.0 * (self.bps as f64).log10();
        v.offset_hz = b.cfreq * self.rs / (2.0 * PI);
        v.resolved = v.separation >= 4.0;
        v.clusters = if v.resolved { m } else { 0 };
        let skip = b.cnt.saturating_sub(512);
        v.points = b.order().skip(skip).map(|k| [(f64::from(b.z[k].re) * gain) as f32, (f64::from(b.z[k].im) * gain) as f32]).collect();
    }

    fn view_levels(&self, v: &mut SignalView) {
        let (b, m) = (&self.sig, self.m);
        let sc = if self.fsk { self.dev } else { 1.0 };
        v.unit = if self.fsk { "Hz" } else { "" };
        let x: Vec<f64> = b.order().map(|k| f64::from(b.r[k]) * sc).collect();
        let n = x.len();
        let (mut sum, mut sum2, mut cnt) = (vec![0.0; m], vec![0.0; m], vec![0usize; m]);
        for (xv, k) in x.iter().zip(b.order()) {
            let l = usize::from(b.lvl[k]).min(m - 1);
            sum[l] += xv;
            sum2[l] += xv * xv;
            cnt[l] += 1;
        }
        let mut srt = x.clone();
        srt.sort_by(f64::total_cmp);
        let mut lo = srt[((n - 1) as f64 * 0.005) as usize];
        let mut hi = srt[((n - 1) as f64 * 0.995) as usize];
        for k in 0..m {
            if cnt[k] > 0 {
                let c = sum[k] / cnt[k] as f64;
                lo = lo.min(c);
                hi = hi.max(c);
            }
        }
        let pad = ((hi - lo) * 0.1).max(1e-9);
        v.hist_min = lo - pad;
        v.hist_max = hi + pad;
        v.hist = vec![0.0; BINS];
        for xv in &x {
            let bin = ((xv - v.hist_min) / (v.hist_max - v.hist_min) * BINS as f64).floor();
            if (0.0..BINS as f64).contains(&bin) {
                v.hist[bin as usize] += 1.0;
            }
        }
        // The thresholds of the slicer now.
        v.thresholds = (0..m.saturating_sub(1)).map(|k| (b.lo + (k as f64 + 0.5) * (b.hi - b.lo) / (m - 1) as f64) * sc).collect();
        if cnt.iter().any(|c| *c < 3) {
            return;
        }
        let cen: Vec<f64> = (0..m).map(|k| sum[k] / cnt[k] as f64).collect();
        let var: f64 = (0..m).map(|k| sum2[k] - cnt[k] as f64 * cen[k] * cen[k]).sum();
        let sigma = (var.max(0.0) / n as f64).sqrt().max(1e-12 * (hi - lo).abs().max(1.0));
        let gap = cen.windows(2).map(|w| w[1] - w[0]).fold(f64::MAX, f64::min);
        v.separation = (gap / sigma).min(99.0);
        v.snr_db = 20.0 * (v.separation.max(1e-6) / 2.0).log10();
        v.measured_thresholds = cen.windows(2).map(|w| (w[0] + w[1]) / 2.0).collect();
        v.resolved = gap > 0.0 && v.separation >= 4.0;
        if v.resolved {
            v.clusters = m;
            if self.fsk {
                v.deviation_hz = (cen[m - 1] - cen[0]) / 2.0;
                v.offset_hz = (cen[m - 1] + cen[0]) / 2.0;
            }
            v.centres = cen;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::signal::{GenOptions, Rng, generate, random_frame};
    use crate::{EXAMPLES, parse_definition};

    fn view_of(name: &str, cfo_hz: f64, snr_db: f64) -> SignalView {
        let d = parse_definition(EXAMPLES.iter().find(|e| e.0 == name).unwrap().1).def;
        let mut rng = Rng::new(77);
        let sent: Vec<Vec<u8>> = (0..12).map(|_| random_frame(&d, &mut rng)).collect();
        let iq = generate(&d, &sent, &GenOptions { snr_db, cfo_hz, seed: 5, ..GenOptions::default() });
        let mut core = Core::new(d.clone(), d.sample_rate, 0.0);
        core.feed(&iq);
        core.signal_view()
    }

    #[test]
    fn each_example_gives_separate_clusters() {
        for (name, text) in EXAMPLES {
            let d = parse_definition(text).def;
            let v = view_of(name, 0.0, 30.0);
            assert!(v.have && v.resolved, "{name}: {v:?}");
            assert_eq!((v.modulation, v.clusters), (d.modulation, v.levels), "{name}");
            if d.modulation == Mod::Psk {
                assert!(v.points.len() == 512 && v.evm_pct < 25.0 && v.hist.is_empty(), "{name} {} {} {}", v.points.len(), v.evm_pct, v.hist.len());
                let mean = v.points.iter().map(|p| p[0].hypot(p[1])).sum::<f32>() / 512.0;
                assert!((mean - 1.0).abs() < 0.2, "{name}: mean radius {mean}");
            } else {
                assert_eq!(v.hist.len(), BINS, "{name}");
                // The extreme 1 % of the values can be outside the histogram.
                assert!(v.hist.iter().sum::<f32>() >= v.samples as f32 * 0.98, "{name}");
                assert_eq!((v.centres.len(), v.thresholds.len(), v.measured_thresholds.len()), (v.levels, v.levels - 1, v.levels - 1), "{name}");
                assert!(v.centres.windows(2).all(|w| w[0] < w[1]), "{name}");
            }
        }
    }

    #[test]
    fn the_deviation_and_the_offset_are_measured() {
        let v = view_of("fsk4-telemetry", 300.0, 30.0);
        assert!((v.offset_hz - 300.0).abs() < 60.0, "{}", v.offset_hz);
        assert!((v.deviation_hz - 2400.0).abs() < 250.0, "{}", v.deviation_hz);
        assert_eq!(v.unit, "Hz");
        let v = view_of("bpsk-rs-telemetry", 40.0, 30.0);
        assert!((v.offset_hz - 40.0).abs() < 15.0, "{}", v.offset_hz);
        let v = view_of("ook-433-sensor", 0.0, 30.0);
        assert_eq!((v.unit, v.deviation_hz, v.offset_hz), ("", 0.0, 0.0));
    }

    #[test]
    fn noise_and_a_short_input_give_no_clusters() {
        let d = parse_definition(EXAMPLES[1].1).def;
        let mut core = Core::new(d.clone(), d.sample_rate, 0.0);
        assert!(!core.signal_view().have);
        let mut rng = Rng::new(9);
        let noise: Vec<Cf> = (0..200_000).map(|_| Cf::new(rng.gauss() as f32 * 0.05, rng.gauss() as f32 * 0.05)).collect();
        core.feed(&noise);
        let v = core.signal_view();
        assert!(!v.resolved && v.clusters == 0 && v.centres.is_empty(), "{v:?}");
    }
}
