// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The snapshot of the scan tap, and the `Tap` impl.

use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, TapMask};
use std::sync::Arc;

use super::api::{PlanInfo, ScanPhase};
use super::tap::{FastScanTap, PUBLISH_S, St};

impl FastScanTap {
    /// Copy the state to the shared snapshot. The traces and the channel
    /// list are copied at most every [`PUBLISH_S`] seconds while the scan
    /// runs (`force`: now).
    pub(super) fn publish(&mut self, now: f64, force: bool) {
        let running = self.st != St::Idle;
        let changed = running != self.snap.running;
        self.snap.running = running;
        self.snap.phase = match self.st {
            St::Idle => ScanPhase::Idle,
            St::NeedRate => ScanPhase::WaitingForSource,
            St::Tuning { .. } => ScanPhase::Tuning,
            St::Settling { .. } => ScanPhase::Settling,
            St::Measuring => ScanPhase::Measuring,
        };
        self.snap.fixed_source = self.fixed;
        self.snap.center_hz = self.centre;
        self.snap.locked = self.locked.clone();
        self.snap.priority = self.prio.clone();
        if let Some(s) = &self.start {
            self.snap.radio = s.radio.name.clone();
            self.snap.profile = Some(s.profile.clone());
        }
        let full = force || changed || now - self.last_pub >= PUBLISH_S;
        if let Some(sc) = self.sc.as_ref() {
            let p = sc.plan();
            self.snap.hop = self.pos;
            self.snap.hops = p.order.len();
            self.snap.pass = sc.pass();
            self.snap.progress = if p.order.is_empty() {
                0.0
            } else {
                self.pos as f32 / p.order.len() as f32
            };
            self.snap.plan = Some(PlanInfo {
                start_hz: p.start_hz,
                stop_hz: p.span().hi_hz,
                bin_hz: p.bin_hz,
                fft_size: p.fft_size,
                averages: p.averages,
                hops: p.hops.len(),
                bins_per_hop: p.bins_per_hop,
                step_hz: p.bins_per_hop as f64 * p.bin_hz,
                settle_s: p.settle_s,
                dwell_s: p.samples_per_hop as f64 / p.rate_hz,
                est_pass_s: p.pass_s,
            });
            if full {
                let mut ch = sc.channels(false);
                ch.sort_by(|a, b| {
                    b.hit
                        .active
                        .cmp(&a.hit.active)
                        .then(b.hit.last_seen.total_cmp(&a.hit.last_seen))
                });
                self.snap.stats.active_hits = sc.tracker().active_count();
                self.snap.stats.confirmed = ch.iter().filter(|c| c.reliable()).count();
                self.snap.channels = Arc::new(ch);
                self.snap.traces = Some(Arc::new(sc.traces().clone()));
            }
        }
        if !full {
            if let Ok(mut g) = self.shared.try_lock() {
                let (t, c) = (g.traces.take(), std::mem::take(&mut g.channels));
                *g = self.snap.clone();
                g.traces = t;
                g.channels = c;
            }
            return;
        }
        self.last_pub = now;
        if let Ok(mut g) = self.shared.try_lock() {
            *g = self.snap.clone();
        }
    }
}

impl Tap for FastScanTap {
    fn name(&self) -> &str {
        "fastscan"
    }
    fn wants(&self) -> TapMask {
        TapMask::IQ | TapMask::STATE
    }
    fn event(&mut self, ev: &TapEvent<'_>, ctx: &mut TapCtx) {
        let mut out = Vec::new();
        self.step(ev, &mut out);
        for c in out {
            ctx.send(c);
        }
    }
}
