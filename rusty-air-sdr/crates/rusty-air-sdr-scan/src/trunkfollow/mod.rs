// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The trunking follower: it connects the [`crate::trunkpool`] controller
//! to the decodes and to the radios of the program (port of the follow part
//! of `app/trunkpool/trunkpool_ui.cpp`).
//!
//! - [`grant_from_decode`] reads a voice grant from a control channel
//!   decode (P25, DMR, NXDN, TETRA, MPT 1327, EDACS, LTR...).
//! - [`SliceRadio`] is the radio of this program as a pool radio: the
//!   control channel on the main receiver, and one voice call as the
//!   second mode on the same capture. With
//!   [`PoolConfig::leave_control`] a call outside the capture is followed
//!   by a retune to it and back.
//! - [`Follower`] holds the pool, feeds it and gives the engine commands.
//!
//! Receive only. Encrypted calls go into the log; they are never followed.

mod grant;
mod learn;
mod radio;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_learn;
#[cfg(test)]
mod tests_retune;

pub use grant::{grant_from_decode, grants_from_decode, is_trunk_mode, proto_of_mode, voice_mode};
pub use learn::{ChannelLearner, Learnt};
pub use radio::{Away, SliceRadio, SliceView};

use crate::trunkpool::{PoolConfig, Proto, TrunkPool};
use rusty_air_sdr_core::Decode;
use rusty_air_sdr_engine::{Command, Snapshot};
use std::sync::{Arc, Mutex};

/// The learnt channels belong to the control channel within this distance; farther away is another network, Hz.
const LEARNT_FOR_HZ: f64 = 2e6;

/// The pool with the radio of this program in it.
pub struct Follower {
    pub pool: TrunkPool,
    view: Arc<Mutex<SliceView>>,
    /// Grants read from the decodes since the start.
    pub grants_seen: u64,
    /// The channels of a DMR Tier III network learnt while listening (learn.rs).
    pub learner: ChannelLearner,
    /// The last channel learnt, for the panel.
    pub last_learnt: Option<(i64, f64)>,
    /// Grants whose channel has no frequency yet, by channel: how many came.
    pub waiting: std::collections::BTreeMap<i64, u64>,
    /// Where a DMR Tier III control channel was last heard (an aloha or a grant), and when; `None` for the main
    /// receiver's own carrier.
    control_seen: Option<(Option<f64>, f64)>,
}

/// The decode is from a DMR Tier III control channel: an aloha or a grant of the standard feature set.
fn tier3_control(d: &Decode) -> bool {
    let f = |k: &str| {
        d.fields
            .iter()
            .find(|(n, _)| n == k)
            .map(|(_, v)| v.as_str())
    };
    d.mode.0 == "dmr"
        && f("fid") == Some("0")
        && (f("opcode") == Some("0x19") || f("type") == Some("grant"))
}

/// A control channel heard this long ago still counts, s.
const CONTROL_SEEN_S: f64 = 30.0;

impl Follower {
    pub fn new(cfg: PoolConfig) -> Self {
        let mut pool = TrunkPool::new(cfg);
        let view = Arc::new(Mutex::new(SliceView::default()));
        pool.add_device(Box::new(SliceRadio::new("This radio", view.clone())));
        Follower {
            pool,
            view,
            grants_seen: 0,
            learner: ChannelLearner::default(),
            last_learnt: None,
            waiting: Default::default(),
            control_seen: None,
        }
    }

    /// The control channel the main receiver is tuned to (the host's tuned
    /// frequency). Kept while the radio is away on a call: the host then
    /// shows the call's frequency.
    pub fn set_control_channel(&mut self, hz: f64) {
        let mut v = self.view.lock().unwrap_or_else(|e| e.into_inner());
        if v.away.is_none() {
            // far away: another network, whose channel numbers mean other frequencies
            if v.control_hz > 0.0 && (v.control_hz - hz).abs() > LEARNT_FOR_HZ {
                self.learner.clear();
                self.last_learnt = None;
            }
            v.control_hz = hz;
            drop(v);
            self.pool.set_control_channel(hz);
        }
    }

    /// The carrier of the DMR Tier III control channel heard lately: the main receiver's own (its tuned frequency
    /// `here_hz`) when it hears one, else the one a whole-span receiver hears. None when none was heard for 30 s.
    pub fn control_carrier(&self, now: f64, here_hz: f64) -> Option<f64> {
        let (hz, t) = self.control_seen?;
        (now - t <= CONTROL_SEEN_S).then_some(hz.unwrap_or(here_hz))
    }

    /// The source can retune (a radio; not a recording).
    pub fn set_can_retune(&mut self, on: bool) {
        self.view
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .can_retune = on;
    }

    /// The radio left the control channel for a call (where it is).
    pub fn away(&self) -> Option<Away> {
        self.view.lock().unwrap_or_else(|e| e.into_inner()).away
    }

    /// One frame: the radio state from the snapshot, the decodes to the pool,
    /// the time step. Returns the engine commands of the radio.
    pub fn step(&mut self, snap: &Snapshot, decodes: &[Decode], now: f64) -> Vec<Command> {
        radio::update_view(&self.view, snap);
        if self.pool.control_device().is_none() {
            // The radio just started: it takes the control channel before the
            // first grant (else the pool would take it for a voice radio).
            self.pool.tick(now);
        }
        for d in decodes {
            if !is_trunk_mode(d.mode.0) {
                continue;
            }
            self.pool.on_control_seen(now);
            // the main receiver's carrier: not while it is away on a call, nor while the second mode decodes
            // another carrier in the same mode (its decodes look the same)
            let here = {
                let v = self.view.lock().unwrap_or_else(|e| e.into_inner());
                (v.away.is_none() && !v.second_active && v.control_hz > 0.0).then_some(v.control_hz)
            };
            if let Some(l) = self.learner.note_decode(now, d, here) {
                self.last_learnt = Some(l);
                self.waiting.remove(&l.0);
            }
            if tier3_control(d) {
                let wide = d
                    .fields
                    .iter()
                    .find(|(k, _)| k == "wide_freq_hz")
                    .and_then(|(_, v)| v.parse::<f64>().ok());
                // the main receiver's own control channel wins over one a whole-span receiver hears
                let main_lately = self
                    .control_seen
                    .is_some_and(|(h, t)| h.is_none() && now - t <= 2.0);
                if wide.is_none() || !main_lately {
                    self.control_seen = Some((wide, now));
                }
            }
            for mut g in grants_from_decode(d, &self.pool.plan) {
                self.grants_seen += 1;
                // a channel the plan does not have: learnt from the network, or waiting for its voice to be heard
                if g.freq_hz <= 0.0 && g.proto == Proto::DmrTier3 && g.channel >= 0 {
                    match self.learner.freq(g.channel) {
                        Some((hz, _)) => g.freq_hz = hz,
                        None => {
                            self.learner.note_grant(now, &g);
                            *self.waiting.entry(g.channel).or_default() += 1;
                        }
                    }
                }
                self.pool.on_grant(&g, now);
            }
        }
        self.pool.tick(now);
        radio::take_commands(&self.view)
    }

    /// Stop following: the call ends and the second mode goes off (and the
    /// capture goes back to the control channel). The call log stays.
    pub fn stop(&mut self, now: f64) -> Vec<Command> {
        self.pool.end_all("follower off", now);
        self.pool.tick(now);
        radio::take_commands(&self.view)
    }
}
