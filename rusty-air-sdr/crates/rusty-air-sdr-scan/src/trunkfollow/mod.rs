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
mod radio;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_retune;

pub use grant::{grant_from_decode, grants_from_decode, is_trunk_mode, proto_of_mode, voice_mode};
pub use radio::{Away, SliceRadio, SliceView};

use crate::trunkpool::{PoolConfig, TrunkPool};
use rusty_air_sdr_core::Decode;
use rusty_air_sdr_engine::{Command, Snapshot};
use std::sync::{Arc, Mutex};

/// The pool with the radio of this program in it.
pub struct Follower {
    pub pool: TrunkPool,
    view: Arc<Mutex<SliceView>>,
    /// Grants read from the decodes since the start.
    pub grants_seen: u64,
}

impl Follower {
    pub fn new(cfg: PoolConfig) -> Self {
        let mut pool = TrunkPool::new(cfg);
        let view = Arc::new(Mutex::new(SliceView::default()));
        pool.add_device(Box::new(SliceRadio::new("This radio", view.clone())));
        Follower {
            pool,
            view,
            grants_seen: 0,
        }
    }

    /// The control channel the main receiver is tuned to (the host's tuned
    /// frequency). Kept while the radio is away on a call: the host then
    /// shows the call's frequency.
    pub fn set_control_channel(&mut self, hz: f64) {
        let mut v = self.view.lock().unwrap_or_else(|e| e.into_inner());
        if v.away.is_none() {
            v.control_hz = hz;
            drop(v);
            self.pool.set_control_channel(hz);
        }
    }

    /// The source can retune (a radio; not a recording).
    pub fn set_can_retune(&mut self, on: bool) {
        self.view.lock().unwrap_or_else(|e| e.into_inner()).can_retune = on;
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
            for g in grants_from_decode(d, &self.pool.plan) {
                self.grants_seen += 1;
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
