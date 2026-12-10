// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl TrunkPool {
    /// Ends all live calls and keeps the call log (the follower's Off).
    /// [`TrunkPool::clear`] also clears the log.
    pub fn end_all(&mut self, why: &str, now: f64) {
        let ids: Vec<u64> = self.live.iter().map(|l| l.id).collect();
        for id in ids {
            self.end_call(id, why, now, false);
        }
    }
}
