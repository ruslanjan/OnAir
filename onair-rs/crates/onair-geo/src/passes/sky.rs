// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The sky plot of a pass and the tracking of an armed pass. Port of the
//! sky plot and of "Track this pass" of app/panels/passes_ui.cpp.

use super::{DopplerFollower, Observer, Pass, Satellite, look_at};

/// The position of a direction on the sky plot: the unit circle is the
/// horizon, the centre is the zenith, north is up (y is negative there)
/// and east is to the right. Directions below the horizon are put on it.
pub fn sky_xy(az_deg: f64, el_deg: f64) -> (f64, f64) {
    let r = (90.0 - el_deg.clamp(0.0, 90.0)) / 90.0;
    let a = az_deg.to_radians();
    (r * a.sin(), -r * a.cos())
}

/// The azimuth and elevation along a pass, `n` points from rise to set.
pub fn pass_track(s: &Satellite, o: &Observer, p: &Pass, n: usize) -> Vec<(f64, f64)> {
    let n = n.clamp(2, 2000);
    (0..n)
        .filter_map(|i| {
            let t = p.aos + (p.los - p.aos) * i as f64 / (n - 1) as f64;
            look_at(s, o, t).map(|l| (l.az_deg, l.el_deg))
        })
        .collect()
}

/// What the receiver must do for an armed pass at a time.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TrackStep {
    /// The pass starts in this many seconds.
    Waiting(f64),
    /// The pass started: start the receiver on this frequency (Hz).
    Start(f64),
    /// The Doppler shift moved: tune to this frequency (Hz).
    Retune(f64),
    /// The pass is under way; nothing to do now.
    Hold,
    /// The pass is over.
    Done,
}

/// One armed pass: at the rise the receiver tunes to the downlink, then it
/// follows the Doppler shift until the set.
#[derive(Debug, Clone)]
pub struct PassTracker {
    pub norad: u64,
    pub pass: Pass,
    follower: DopplerFollower,
    started: bool,
}

impl PassTracker {
    pub fn new(norad: u64, pass: Pass, downlink_hz: f64, tolerance_hz: f64) -> Self {
        PassTracker {
            norad,
            pass,
            follower: DopplerFollower::new(downlink_hz, tolerance_hz),
            started: false,
        }
    }

    pub fn started(&self) -> bool {
        self.started
    }

    pub fn retunes(&self) -> u32 {
        self.follower.retunes
    }

    /// Call some times per second.
    pub fn step(&mut self, s: &Satellite, o: &Observer, unix: f64) -> TrackStep {
        if unix >= self.pass.los {
            return TrackStep::Done;
        }
        if unix < self.pass.aos {
            return TrackStep::Waiting(self.pass.aos - unix);
        }
        let first = !self.started;
        self.started = true;
        match self.follower.step(s, o, unix) {
            Some(hz) if first => TrackStep::Start(hz),
            Some(hz) => TrackStep::Retune(hz),
            // no position for this time: start on the downlink itself
            None if first => TrackStep::Start(self.follower.nominal_hz),
            None => TrackStep::Hold,
        }
    }
}
