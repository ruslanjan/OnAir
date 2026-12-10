// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The WSPR beacon (transmit only): "CALL GRID DBM" in one 2 minute slot
//! in N, and it stops after a number of transmissions without an operator
//! action. Port of `core/src/ham/ham_wspr.cpp`.

use super::*;
use crate::band::grid_valid;

/// The powers that WSPR can carry, dBm.
pub const WSPR_DBM: [i32; 19] = [
    0, 3, 7, 10, 13, 17, 20, 23, 27, 30, 33, 37, 40, 43, 47, 50, 53, 57, 60,
];

pub fn wspr_dbm_valid(dbm: i32) -> bool {
    WSPR_DBM.contains(&dbm)
}

/// The settings of the beacon.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct WsprBeaconConfig {
    pub my_call: String,
    pub my_grid: String,
    pub dbm: i32,
    /// One slot in N (1: every slot, a long duty cycle).
    pub every_nth: u32,
    /// Which of the N.
    pub offset: u32,
    /// The audio frequency, held to 1400 ..= 1600 Hz.
    pub audio_hz: f64,
    /// Transmissions without an operator action, then the beacon stops.
    pub max_tx: u32,
}

impl Default for WsprBeaconConfig {
    fn default() -> Self {
        WsprBeaconConfig {
            my_call: String::new(),
            my_grid: String::new(),
            dbm: 10,
            every_nth: 5,
            offset: 0,
            audio_hz: 1500.0,
            max_tx: 30,
        }
    }
}

/// The beacon.
#[derive(Debug, Clone, Default)]
pub struct WsprBeacon {
    pub cfg: WsprBeaconConfig,
    on: bool,
    sent: u32,
    stopped: String,
}

impl WsprBeacon {
    pub fn start(&mut self) {
        self.on = true;
        self.sent = 0;
        self.stopped.clear();
    }
    pub fn stop(&mut self) {
        self.on = false;
    }
    pub fn active(&self) -> bool {
        self.on
    }
    /// The operator touched the controls: the count starts again.
    pub fn user_action(&mut self) {
        self.sent = 0;
    }
    /// Why the beacon stopped by itself ("" when it did not).
    pub fn stop_reason(&self) -> &str {
        &self.stopped
    }
    pub fn audio_hz(&self) -> f64 {
        self.cfg.audio_hz.clamp(1400.0, 1600.0)
    }
    /// "K1ABC FN42 10"; "" when the call, grid or power is not valid.
    pub fn message(&self) -> String {
        if !call_valid(&self.cfg.my_call)
            || !grid_valid(&self.cfg.my_grid)
            || !wspr_dbm_valid(self.cfg.dbm)
        {
            return String::new();
        }
        format!(
            "{} {} {}",
            up(&self.cfg.my_call),
            grid4(&self.cfg.my_grid),
            self.cfg.dbm
        )
    }
    /// The message of the slot that starts at `slot`, or "".
    pub fn message_for_slot(&mut self, slot: f64) -> String {
        if !self.on {
            return String::new();
        }
        if self.sent >= self.cfg.max_tx.max(1) {
            self.on = false;
            self.stopped = "the limit of transmissions without an operator action".into();
            return String::new();
        }
        let n = i64::from(self.cfg.every_nth.max(1));
        let idx = slot_index(slot, SlotMode::Wspr.period());
        if idx.rem_euclid(n) != i64::from(self.cfg.offset).rem_euclid(n) {
            return String::new();
        }
        self.message()
    }
    pub fn tx_sent(&mut self) {
        self.sent += 1;
    }
}
