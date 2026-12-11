// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `scan` (rusty-air-sdr-scan); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! The Scan workspace tab shows these panels as its sub-tabs (see
//! `app/pages.rs`):
//!
//! - `scan_fastscan` (Sweep): the scan of a frequency range with traces
//!   and a channel list (`rusty_air_sdr_scan::fastscan`).
//! - `scan_scanner` (Hunt): scan lists, squelch, dwell, hang, lockouts, hit log.
//! - `scan_channels` (Channels): the listening set, several receivers on
//!   the captured band at the same time.
//! - `scan_radios` (Radios), `scan_lists` (Lists), `scan_log` (Log).
//! - `scan_sweep`: the older signal sweep with a trace and a signal log.
//! - `scan_scheduler`: timed jobs that tune the radio.
//! - `scan_watchlists`: aircraft, ships, APRS stations, frequencies, words.
//! - `scan_rules`: automation rules ("when this decode comes, do that").
//! - `scan_triggers`: decode triggers and the clips that they plan.
//!
//! The taps run on the engine thread and the rule and scheduler threads
//! run on their own. The panels only read their status and send commands
//! through bounded queues, so nothing here waits.

mod channels;
mod channels_rec;
mod fast;
#[cfg(test)]
mod harness;
mod hunt_pool;
mod list_sources;
mod pool_bus;
mod learn;
mod lists;
mod log;
mod radios;
mod scanner;
mod schedule;
mod shared;
mod signal_sweep;
mod watch;

use learn::{RulesPanel, TriggerPanel};
use watch::WatchPanel;
use schedule::SchedulerPanel;
use scanner::ScannerPanel;
use shared::Sh;
use signal_sweep::SweepPanel;

use super::{EngineHost, Panel, PanelCtx, PanelGroup};
use egui::Ui;
use egui_plot::{Line, Plot, PlotPoints};
use rusty_air_sdr_core::{Decode, ModeId};
use rusty_air_sdr_engine::Command;
use rusty_air_sdr_scan::automation::{self, AutoCmd, AutoRunner, EngineSettings, Rule as AutoRule};
use rusty_air_sdr_scan::event::Event;
use rusty_air_sdr_scan::hitlog::{HitLogFile, HitRecord, HitWriter};
use rusty_air_sdr_scan::lists::ScanList;
use rusty_air_sdr_scan::lockout::{LockKind, LockoutBook};
use rusty_air_sdr_scan::scanner::{ScanCmd, ScanEvent, ScanHandle, ScanSettings, ScannerTap};
use rusty_air_sdr_scan::sched::{self, HostRequest, Job, RadioState, SchedCmd, SchedRunner, Schedule, Scheduler};
use rusty_air_sdr_scan::sweep::{self, SweepCmd, SweepConfig, SweepEvent, SweepHandle, SweepTap};
use rusty_air_sdr_scan::trigger::{self, Compiled, Planner};
use rusty_air_sdr_scan::util::wall_now;
use rusty_air_sdr_scan::watchlist::{self, Kind as WatchKind, List as WatchList, Watcher};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    let sh = Sh::default();
    vec![
        Box::new(fast::FastPanel::new(sh.clone())),
        Box::new(ScannerPanel::new(sh.clone())),
        Box::new(channels::ChannelsPanel::new(sh.clone())),
        Box::new(lists::ListsPanel::new(sh.clone())),
        Box::new(log::LogPanel::new(sh.clone())),
        Box::new(radios::RadiosPanel::new(sh)),
        Box::new(SweepPanel::default()),
        Box::new(SchedulerPanel::default()),
        Box::new(WatchPanel::default()),
        Box::new(RulesPanel::default()),
        Box::new(TriggerPanel::default()),
    ]
}

/// The most rows that a panel keeps in its own log.
const MAX_ROWS: usize = 500;

fn push_row<T>(v: &mut VecDeque<T>, x: T) {
    if v.len() >= MAX_ROWS {
        v.pop_front();
    }
    v.push_back(x);
}

fn mhz(hz: f64) -> String {
    format!("{:.5} MHz", hz / 1e6)
}

/// Seconds since the Unix epoch as "HH:MM:SS" UTC.
fn clock(t: f64) -> String {
    let s = (t.max(0.0) as i64) % 86_400;
    format!("{:02}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60)
}

/// The events of this frame's decodes, at the frequency the radio is on.
fn decode_events(cx: &PanelCtx<'_>) -> Vec<Event> {
    let f = cx.center + cx.offset;
    cx.new_decodes.iter().take(256).map(|d: &Decode| Event::from_decode(d, f)).collect()
}

