// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Channel {
    pub(super) fn synced(&self) -> bool {
        self.dem.iter().flatten().any(|d| d.synced())
    }
    /// carrier frequency, input coordinates
    pub(super) fn freq_now(&self) -> f64 {
        if let Some(d) = self.active.and_then(|k| self.dem[k].as_ref()) {
            return self.freq + d.freq_hz();
        }
        for d in self.dem.iter().flatten() {
            if d.acquired() {
                return self.freq + d.freq_hz();
            }
        }
        self.freq
    }
    pub(super) fn best(&self) -> Option<&Demod> {
        if let Some(d) = self.active.and_then(|k| self.dem[k].as_ref()) {
            return Some(d);
        }
        self.dem
            .iter()
            .flatten()
            .find(|d| d.synced())
            .or_else(|| self.dem.iter().flatten().find(|d| d.acquired()))
    }
}
