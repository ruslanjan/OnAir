// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The scheduler (C++ `sched/sched.cpp`): when a job is due (once, every N
//! seconds, daily, weekly, cron), how overlapping jobs are resolved, what
//! happens to runs that were missed while the program was closed, the disk
//! guard, the recording file name and the JSON of the jobs and the history.
//!
//! No clocks and no radio in the core: time comes in as UTC seconds and the
//! radio is behind [`Host`], so everything is tested without a receiver.
//! [`SchedRunner`] runs the core on its own thread with the wall clock and
//! sends the tune requests to the panel through a bounded queue.

use crate::util::{civil_from_days, days_from_civil, weekday_from_days};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

mod runner;
mod schedule;
mod scheduler;
mod scheduler_tick;

pub use schedule::{expand_name, local_to_utc, parse_cron, sanitize_name, validate_name};
use scheduler::duration_of;
pub use scheduler::{disk_guard, estimate_bytes_per_s, missed_runs, resolve_overlaps, woke_up};
pub use scheduler_tick::{from_json, new_job_id, to_json};

// ---------------------------------------------------------------- zones

/// The time zone: an offset east of UTC and an optional daylight-saving rule.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Zone {
    #[default]
    Utc,
    /// A fixed offset, seconds east of UTC.
    Fixed(i32),
    /// EU summer time: last Sunday of March 01:00 UTC to the last Sunday of
    /// October 01:00 UTC; the value is the standard offset.
    Eu(i32),
    /// US daylight time: second Sunday of March 02:00 standard time to the
    /// first Sunday of November 02:00 daylight time.
    Us(i32),
}

// ---------------------------------------------------------------- cron

/// The parsed fields of a cron line.
#[derive(Debug, Clone, PartialEq)]
pub struct CronFields {
    pub min: [bool; 60],
    pub hour: [bool; 24],
    /// 1..=31 (index 0 unused).
    pub dom: [bool; 32],
    /// 1..=12 (index 0 unused).
    pub mon: [bool; 13],
    /// 0 = Sunday (7 is also Sunday).
    pub dow: [bool; 7],
    pub dom_any: bool,
    pub dow_any: bool,
}

// ---------------------------------------------------------------- schedules

/// When a job is due.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
pub enum Schedule {
    /// At this UTC instant.
    Once { at: i64 },
    /// From `at` on, every `every_s` seconds.
    Every { at: i64, every_s: i64 },
    /// Each day at this local time.
    Daily { hour: u32, minute: u32 },
    /// On the weekdays of the mask (bit 0 = Sunday) at this local time.
    Weekly {
        hour: u32,
        minute: u32,
        weekdays: u8,
    },
    /// A cron line, local time.
    Cron { line: String },
    /// A satellite pass (the times come from the host).
    Pass {
        satellite: String,
        min_elevation_deg: f64,
        lead_s: i64,
    },
}

// ---------------------------------------------------------------- file names

/// The default recording name pattern.
pub const DEFAULT_NAME_PATTERN: &str = "{date}_{time}_{mode}_{freq}";

/// The values of a recording name.
#[derive(Debug, Clone, Default)]
pub struct NameFields {
    pub utc: i64,
    pub zone_offset_s: i32,
    pub mode: String,
    pub job: String,
    pub kind: String,
    pub satellite: String,
    pub freq_hz: f64,
    pub counter: u32,
}

// ---------------------------------------------------------------- jobs

/// What a job does.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Action {
    /// 0: leave the tuning.
    pub freq_hz: f64,
    /// Empty: leave the mode.
    pub mode: String,
    /// Below 0: leave the gain.
    pub gain_db: f64,
    pub record_audio: bool,
    pub record_iq: bool,
    pub record_log: bool,
    pub name_pattern: String,
    pub folder: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Missed {
    #[default]
    Skip,
    RunLate,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Job {
    pub id: String,
    pub name: String,
    pub enabled: bool,
    /// Higher wins a conflict.
    pub priority: i32,
    pub when: Schedule,
    /// Seconds; 0 = until the pass ends (pass jobs) or 600.
    pub duration_s: i64,
    pub action: Action,
    pub missed: Missed,
    /// RunLate: only when the start is not older than this.
    pub grace_s: i64,
    /// The run ends at its planned time even when it starts late.
    pub fixed_end: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct FileResult {
    pub path: String,
    pub kind: String,
    pub bytes: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum RunResult {
    #[default]
    Done,
    Error,
    Missed,
    Skipped,
    Preempted,
    DiskFull,
    Stopped,
}

/// One line of the history.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct RunRecord {
    pub job_id: String,
    pub job_name: String,
    pub planned: i64,
    pub start: i64,
    pub end: i64,
    pub result: RunResult,
    pub error: String,
    pub files: Vec<FileResult>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RunState {
    #[default]
    Runs,
    Delayed,
    Shortened,
    Dropped,
}

/// A run on a time line.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PlannedRun {
    pub job_id: String,
    pub start: i64,
    pub end: i64,
    pub priority: i32,
    pub fixed_end: bool,
    pub state: RunState,
    pub note: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ConflictPolicy {
    /// A run that loses waits for the winner (else it is dropped).
    pub queue: bool,
    pub max_delay_s: i64,
    /// A run shorter than this after a cut or a wait is dropped.
    pub min_run_s: i64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiskState {
    Ok,
    Warn,
    Stop,
}

// ---------------------------------------------------------------- the host

/// The radio as the scheduler sees it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct RadioState {
    pub freq_hz: f64,
    pub mode: String,
    pub gain_db: f64,
    pub running: bool,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct RecordSpec {
    pub audio: bool,
    pub iq: bool,
    pub log: bool,
    pub dir: String,
    pub base_name: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PassWindow {
    pub aos: i64,
    pub los: i64,
    pub max_el_deg: f64,
}

/// What the scheduler needs from the program.
pub trait Host {
    fn snapshot(&mut self) -> RadioState;
    /// Tune, set the mode and the gain.
    fn apply(&mut self, a: &Action) -> Result<(), String>;
    fn start_recording(&mut self, r: &RecordSpec) -> Result<(), String>;
    fn stop_recording(&mut self) -> Vec<FileResult>;
    fn restore(&mut self, before: &RadioState);
    fn free_bytes(&mut self, dir: &str) -> i64;
    fn passes(&mut self, satellite: &str, min_el_deg: f64, from: i64, to: i64) -> Vec<PassWindow>;
    fn iq_bytes_per_s(&mut self) -> f64 {
        0.0
    }
    fn warn(&mut self, _w: &str) {}
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub conflict: ConflictPolicy,
    /// Stop recording below this much free space.
    pub min_free_bytes: i64,
    pub tick_s: i64,
    pub history_max: usize,
    pub pass_horizon_s: i64,
    /// The last tick before the program closed: runs due since then are
    /// missed at the next start.
    pub last_seen: i64,
    pub zone: Zone,
}

/// The scheduler core.
#[derive(Debug, Clone, Default)]
pub struct Scheduler {
    pub jobs: Vec<Job>,
    /// Newest last.
    pub history: Vec<RunRecord>,
    pub settings: Settings,
    active: bool,
    cur: RunRecord,
    cur_end: i64,
    cur_priority: i32,
    before: RadioState,
    last_tick: i64,
    next_due: HashMap<String, i64>,
    pass_end: HashMap<String, i64>,
    next_query: HashMap<String, i64>,
    counter: u32,
    pending: Vec<PlannedRun>,
    warning: String,
    rate: f64,
}

// ---------------------------------------------------------------- the thread

/// What the scheduler thread asks of the panel (it owns the engine).
#[derive(Debug, Clone, PartialEq)]
pub enum HostRequest {
    Apply(Action),
    Restore(RadioState),
    Warn(String),
}

/// Commands to the scheduler thread.
#[derive(Debug, Clone)]
pub enum SchedCmd {
    SetJobs(Vec<Job>),
    SetSettings(Settings),
    RunNow(String),
    StopActive,
    ClearHistory,
}

/// What the panel shows.
#[derive(Debug, Clone, Default)]
pub struct SchedView {
    pub jobs: Vec<Job>,
    pub history: Vec<RunRecord>,
    pub upcoming: Vec<PlannedRun>,
    pub active: Option<(String, i64)>,
    pub warning: String,
    pub settings: Settings,
}

/// The host of the thread: requests go to the panel; the radio state is
/// what the panel last wrote.
struct ChannelHost {
    tx: crossbeam_channel::Sender<HostRequest>,
    radio: Arc<Mutex<RadioState>>,
    waker: Option<Arc<dyn Fn() + Send + Sync>>,
}

/// The scheduler on its own thread with the wall clock.
pub struct SchedRunner {
    cmd: crossbeam_channel::Sender<SchedCmd>,
    req: crossbeam_channel::Receiver<HostRequest>,
    radio: Arc<Mutex<RadioState>>,
    view: Arc<Mutex<SchedView>>,
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

#[cfg(test)]
mod tests;
