// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Call follow for whole-span decoding: the main receiver (the one with the
//! audio) goes to the carrier that has a voice call.
//!
//! A trunked system such as DMR Capacity Plus moves each call to a free
//! carrier and does not broadcast the frequencies. The bank has a receiver on
//! every carrier of the span ([`crate::auto`]); each one says if it decodes
//! voice ([`crate::bank::ChannelView::voice`]). [`Follower::pick`] reads that
//! list and gives the frequency to tune to:
//!
//! * a call on the tuned carrier: stay;
//! * no call there for [`FollowCfg::hang_sec`] and a call on another
//!   carrier: go to it (the strongest one);
//! * no call anywhere: stay.
//!
//! The follower has no clock and no radio: the caller gives the time and
//! does the tuning, so the rules have tests.

use rusty_air_sdr_core::Hz;

/// One carrier of the followed mode.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Carrier {
    /// Absolute frequency, Hz.
    pub hz: Hz,
    /// Its receiver decodes a voice call.
    pub voice: bool,
    /// Channel power, dBFS.
    pub level_db: f32,
}

/// Settings of the follower.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FollowCfg {
    /// A carrier this near to the tuned frequency is the tuned carrier, Hz.
    pub near_hz: f64,
    /// Seconds without voice on the tuned carrier before the follower leaves
    /// it (the answer of the other party comes in this time).
    pub hang_sec: f64,
    /// Seconds between two tunes at least.
    pub settle_sec: f64,
}

impl Default for FollowCfg {
    fn default() -> Self {
        FollowCfg {
            near_hz: 6_000.0,
            hang_sec: 1.2,
            settle_sec: 1.0,
        }
    }
}

/// The rules (see the module text).
#[derive(Debug, Clone, Default)]
pub struct Follower {
    pub cfg: FollowCfg,
    /// The time of the last voice on the tuned carrier.
    last_voice: Option<f64>,
    last_tune: Option<f64>,
    /// How many times the follower tuned.
    pub tunes: u64,
}

impl Follower {
    pub fn new(cfg: FollowCfg) -> Follower {
        Follower {
            cfg,
            ..Follower::default()
        }
    }

    /// The carrier to tune to now, if the main receiver must move. `tuned`:
    /// the absolute frequency of the main receiver. `now`: seconds on any
    /// clock that does not go back.
    pub fn pick(&mut self, now: f64, tuned: Hz, carriers: &[Carrier]) -> Option<Hz> {
        let here = |c: &Carrier| (c.hz - tuned).abs() <= self.cfg.near_hz;
        if carriers.iter().any(|c| c.voice && here(c)) {
            self.last_voice = Some(now);
            return None;
        }
        if self.last_voice.is_some_and(|t| now - t < self.cfg.hang_sec)
            || self
                .last_tune
                .is_some_and(|t| now - t < self.cfg.settle_sec)
        {
            return None;
        }
        let best = carriers
            .iter()
            .filter(|c| c.voice && !here(c) && c.hz.is_finite())
            .max_by(|a, b| a.level_db.total_cmp(&b.level_db))?;
        self.last_tune = Some(now);
        self.last_voice = None;
        self.tunes += 1;
        Some(best.hz)
    }

    /// Forget the times (the follow was switched off, the radio moved).
    pub fn reset(&mut self) {
        self.last_voice = None;
        self.last_tune = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn c(mhz: f64, voice: bool, level_db: f32) -> Carrier {
        Carrier {
            hz: mhz * 1e6,
            voice,
            level_db,
        }
    }

    #[test]
    fn goes_to_the_carrier_with_voice() {
        let mut f = Follower::default();
        let rest = 403.2e6;
        // only the rest channel is tuned and no carrier has voice: stay
        assert_eq!(
            f.pick(
                0.0,
                rest,
                &[c(403.2, false, -30.0), c(403.825, false, -40.0)]
            ),
            None
        );
        // a call starts on another carrier: go there
        let v = [c(403.2, false, -30.0), c(403.825, true, -40.0)];
        assert_eq!(f.pick(0.1, rest, &v), Some(403.825e6));
        // tuned to it (300 Hz off the raster): stay while it has voice
        assert_eq!(f.pick(0.2, 403.8253e6, &v), None);
        assert_eq!(f.tunes, 1);
    }

    #[test]
    fn stays_for_the_hang_time_then_moves() {
        let mut f = Follower::default();
        let tuned = 403.825e6;
        assert_eq!(f.pick(10.0, tuned, &[c(403.825, true, -40.0)]), None);
        // the call here stopped and another carrier has a call: wait for the hang time
        let v = [c(403.825, false, -40.0), c(404.025, true, -35.0)];
        assert_eq!(f.pick(10.5, tuned, &v), None);
        assert_eq!(f.pick(11.3, tuned, &v), Some(404.025e6));
    }

    #[test]
    fn two_calls_give_the_strongest_and_no_ping_pong() {
        let mut f = Follower::default();
        let v = [
            c(403.2, true, -50.0),
            c(403.4, true, -30.0),
            c(403.825, false, -20.0),
        ];
        assert_eq!(f.pick(0.0, 403.825e6, &v), Some(403.4e6));
        // on 403.4 with voice: the other call does not pull the receiver away
        for i in 1..50 {
            assert_eq!(f.pick(i as f64 * 0.1, 403.4e6, &v), None);
        }
        // the tune did not take effect yet (the app is slow): no second tune in the settle time
        let mut g = Follower::default();
        assert!(g.pick(0.0, 403.825e6, &v).is_some());
        assert_eq!(g.pick(0.3, 403.825e6, &v), None);
    }

    #[test]
    fn bad_input_gives_no_tune() {
        let mut f = Follower::default();
        assert_eq!(f.pick(0.0, 403e6, &[]), None);
        let v = [Carrier {
            hz: f64::NAN,
            voice: true,
            level_db: f32::NAN,
        }];
        assert_eq!(f.pick(5.0, 403e6, &v), None);
    }
}
