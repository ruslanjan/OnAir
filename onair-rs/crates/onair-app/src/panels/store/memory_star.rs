// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The memories that come from outside the Memory window: the star of the
//! top bar (port of the C++ `memoryStoreQuick`: one press stores the tuned
//! frequency and mode, the next removes them) and "Save" of the Sweep.

use super::memories::MemoriesPanel;
use super::*;

impl MemoriesPanel {
    /// The tuned frequency and mode are in the memories (the star is lit).
    pub(super) fn starred(&mut self, freq: f64, mode: &str) -> bool {
        freq.is_finite()
            && freq > 0.0
            && self
                .bank()
                .find_duplicate(freq.round() as u64, mode, 0)
                .is_some()
    }

    /// Keep the frequencies that the app and other panels asked for.
    pub(super) fn take_new(&mut self, list: &[NewMemory]) {
        let (mut added, mut dup, mut removed) = (0, 0, 0);
        for n in list {
            let freq_hz = n.freq_hz.round().max(0.0) as u64;
            if n.toggle
                && let Some(id) = self
                    .bank()
                    .find_duplicate(freq_hz, &n.mode, 0)
                    .map(|m| m.id)
            {
                self.bank().remove(id);
                removed += 1;
                continue;
            }
            let m = Memory {
                name: n.name.clone(),
                freq_hz,
                mode: n.mode.clone(),
                group: n.group.clone(),
                bandwidth_hz: n.bandwidth_hz,
                family: -1,
                std_mode: -1,
                ..Memory::default()
            };
            match self.bank().add(m, DupPolicy::Skip, 0).0 {
                memory::MemoryAdd::Added => added += 1,
                _ => dup += 1,
            }
        }
        if added + removed > 0 {
            self.save();
        }
        self.status = match (added, removed, dup, list.first().is_some_and(|n| n.toggle)) {
            (1, 0, 0, true) => "Bookmark stored.".to_owned(),
            (0, 1, 0, true) => "Bookmark removed.".to_owned(),
            (0, 0, _, true) => "The memories are full.".to_owned(),
            _ => format!("{added} added to the memories, {dup} already there or the list is full"),
        };
    }
}
