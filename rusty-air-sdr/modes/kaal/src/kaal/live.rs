// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAAL beacon receiver for the engine: seven slice receivers at carrier offsets of -75 to +75 Hz in 25 Hz steps (the C++ relies on the
//! voice receiver's carrier lock instead), a frame decoded by several of them is reported once.

use super::beacon::SliceRx;
use super::{ID, RATE};
use num_complex::Complex32;
use rusty_air_sdr_core::{Decode, ModeId, Receiver, RxOutput, RxStatus};
use std::collections::VecDeque;

const HYP_STEP_HZ: f64 = 25.0;
const HYPS: i32 = 3;
const DEDUP: u64 = (2.0 * RATE) as u64;

pub struct KaalRx {
    slices: Vec<SliceRx>,
    recent: VecDeque<(Vec<u8>, u64)>,
    status: RxStatus,
}

impl Default for KaalRx {
    fn default() -> Self {
        Self::new()
    }
}

impl KaalRx {
    pub fn new() -> Self {
        KaalRx {
            slices: (-HYPS..=HYPS)
                .map(|k| SliceRx::new(RATE, super::beacon::OFFSET_HZ + f64::from(k) * HYP_STEP_HZ))
                .collect(),
            recent: VecDeque::new(),
            status: RxStatus::default(),
        }
    }
}

impl Receiver for KaalRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let p: f32 = iq.iter().map(|v| v.norm_sqr()).sum::<f32>() / iq.len() as f32;
        if p.is_finite() {
            self.status.level_db = 10.0 * p.max(1e-12).log10();
        }
        let mut found = Vec::new();
        for s in self.slices.iter_mut() {
            s.feed(iq);
            found.extend(s.ready.drain(..));
        }
        found.sort_by_key(|f| f.3);
        for (f, text, bits, at) in found {
            if self
                .recent
                .iter()
                .any(|(b, t)| *b == bits && t.abs_diff(at) < DEDUP)
            {
                continue;
            }
            while self
                .recent
                .front()
                .is_some_and(|(_, t)| t.saturating_add(4 * DEDUP) < at)
                || self.recent.len() > 32
            {
                self.recent.pop_front();
            }
            self.recent.push_back((bits, at));
            let mut d = Decode::new(
                ID,
                format!(
                    "KAAL de {} {} {:.0} dBm{}",
                    f.callsign,
                    f.grid,
                    f.power_dbm,
                    if text.is_empty() {
                        String::new()
                    } else {
                        format!(": {text}")
                    }
                ),
            )
            .field("callsign", &f.callsign)
            .field("grid", &f.grid)
            .field("lat", format!("{:.5}", f.lat))
            .field("lon", format!("{:.5}", f.lon))
            .field("power_dbm", format!("{:.1}", f.power_dbm))
            .field("link_quality", f.link_quality)
            .field("frame_type", f.frame_type);
            if !text.is_empty() {
                d = d.field("text", &text);
            }
            out.decodes.push(d.at(f.lat, f.lon));
            self.status.decodes += 1;
            self.status.text = format!("KAAL beacon from {}", f.callsign);
        }
    }

    fn status(&self) -> RxStatus {
        self.status.clone()
    }

    fn reset(&mut self) {
        let d = self.status.decodes;
        *self = KaalRx::new();
        self.status.decodes = d;
    }
}
