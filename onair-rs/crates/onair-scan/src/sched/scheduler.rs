// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for Action {
    fn default() -> Self {
        Action {
            freq_hz: 0.0,
            mode: String::new(),
            gain_db: -1.0,
            record_audio: false,
            record_iq: false,
            record_log: false,
            name_pattern: String::new(),
            folder: String::new(),
        }
    }
}

impl Action {
    pub fn records(&self) -> bool {
        self.record_audio || self.record_iq || self.record_log
    }
}

impl Default for Job {
    fn default() -> Self {
        Job {
            id: String::new(),
            name: "Job".into(),
            enabled: true,
            priority: 0,
            when: Schedule::default(),
            duration_s: 600,
            action: Action::default(),
            missed: Missed::Skip,
            grace_s: 900,
            fixed_end: false,
        }
    }
}

pub(super) fn duration_of(j: &Job) -> i64 {
    if j.duration_s > 0 { j.duration_s } else { 600 }
}

impl RunResult {
    pub fn name(self) -> &'static str {
        match self {
            RunResult::Done => "done",
            RunResult::Error => "error",
            RunResult::Missed => "missed",
            RunResult::Skipped => "skipped",
            RunResult::Preempted => "preempted",
            RunResult::DiskFull => "disk full",
            RunResult::Stopped => "stopped",
        }
    }
}

impl Default for ConflictPolicy {
    fn default() -> Self {
        ConflictPolicy {
            queue: true,
            max_delay_s: 1800,
            min_run_s: 30,
        }
    }
}

/// Overlaps: the higher priority wins; a later start of a higher priority
/// cuts the running run short; equal priority: the earlier one keeps its
/// slot. The loser waits (`queue`) or is dropped.
pub fn resolve_overlaps(mut runs: Vec<PlannedRun>, p: &ConflictPolicy) -> Vec<PlannedRun> {
    runs.sort_by(|a, b| {
        a.start
            .cmp(&b.start)
            .then(b.priority.cmp(&a.priority))
            .then(a.job_id.cmp(&b.job_id))
    });
    let mut out: Vec<PlannedRun> = Vec::new();
    let mut cur: Option<usize> = None;
    for mut r in runs {
        let Some(ci) = cur.filter(|&c| r.start < out[c].end) else {
            out.push(r);
            cur = Some(out.len() - 1);
            continue;
        };
        if r.priority > out[ci].priority {
            let c = &mut out[ci];
            c.end = r.start;
            if c.end - c.start < p.min_run_s {
                c.state = RunState::Dropped;
                c.note = format!("cut by {}, too short to run", r.job_id);
            } else {
                c.state = RunState::Shortened;
                c.note = format!("cut short by {}", r.job_id);
            }
            out.push(r);
            cur = Some(out.len() - 1);
            continue;
        }
        let c = &out[ci];
        let delay = c.end - r.start;
        let ns = c.end;
        let ne = if r.fixed_end { r.end } else { r.end + delay };
        if p.queue && delay <= p.max_delay_s && ne - ns >= p.min_run_s {
            r.note = format!("waits for {}", c.job_id);
            r.start = ns;
            r.end = ne;
            r.state = RunState::Delayed;
            out.push(r);
            cur = Some(out.len() - 1);
        } else {
            r.note = format!("overlaps {}", c.job_id);
            r.state = RunState::Dropped;
            out.push(r);
        }
    }
    out
}

/// The missed run of a job to run late (RunLate, inside the grace time).
pub fn missed_runs(j: &Job, missed: &[PlannedRun], now: i64, min_run_s: i64) -> Vec<PlannedRun> {
    if j.missed != Missed::RunLate {
        return Vec::new();
    }
    let Some(m) = missed.last() else {
        return Vec::new();
    };
    if now - m.start > j.grace_s {
        return Vec::new();
    }
    let dur = m.end - m.start;
    let ne = if m.end > now + min_run_s {
        m.end
    } else if j.fixed_end || matches!(j.when, Schedule::Pass { .. }) {
        return Vec::new();
    } else {
        now + dur
    };
    vec![PlannedRun {
        start: now,
        end: ne,
        state: RunState::Delayed,
        note: "missed, run late".into(),
        ..m.clone()
    }]
}

/// A tick gap this long (or the clock going back) means the machine slept.
pub fn woke_up(last_tick: i64, now: i64, tick_s: i64) -> bool {
    last_tick > 0 && (now < last_tick || now - last_tick > (3 * tick_s).max(30))
}

/// Warn when the free space falls below the limit within `warn_s` at this
/// rate; stop when it already is below.
pub fn disk_guard(free: i64, limit: i64, bytes_per_s: f64, warn_s: i64) -> DiskState {
    if free < limit {
        DiskState::Stop
    } else if bytes_per_s > 0.0 && ((free - limit) as f64) < bytes_per_s * warn_s as f64 {
        DiskState::Warn
    } else {
        DiskState::Ok
    }
}

pub fn estimate_bytes_per_s(a: &Action, iq_rate_hz: f64, iq_bytes_per_sample: f64) -> f64 {
    let mut b = 0.0;
    if a.record_iq {
        b += iq_rate_hz * iq_bytes_per_sample;
    }
    if a.record_audio {
        b += 48_000.0 * 2.0;
    }
    if a.record_log {
        b += 200.0;
    }
    b
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            conflict: ConflictPolicy::default(),
            min_free_bytes: 2 << 30,
            tick_s: 5,
            history_max: 500,
            pass_horizon_s: 6 * 3600,
            last_seen: 0,
            zone: Zone::Utc,
        }
    }
}

impl Scheduler {
    pub fn new(jobs: Vec<Job>, settings: Settings) -> Scheduler {
        Scheduler {
            jobs,
            settings,
            ..Scheduler::default()
        }
    }
    /// After a job was edited.
    pub fn reschedule(&mut self) {
        self.next_due.clear();
        self.pass_end.clear();
        self.next_query.clear();
    }
    pub fn active(&self) -> bool {
        self.active
    }
    pub fn active_job_id(&self) -> &str {
        &self.cur.job_id
    }
    pub fn active_end(&self) -> i64 {
        self.cur_end
    }
    pub fn last_warning(&self) -> &str {
        &self.warning
    }
    pub fn queued(&self) -> usize {
        self.pending.len()
    }
    pub(super) fn find(&self, id: &str) -> Option<&Job> {
        self.jobs.iter().find(|j| j.id == id)
    }
    pub(super) fn add_record(&mut self, r: RunRecord) {
        self.history.push(r);
        let max = self.settings.history_max.max(1);
        if self.history.len() > max {
            let n = self.history.len() - max;
            self.history.drain(..n);
        }
    }
    pub(super) fn warn(&mut self, host: &mut dyn Host, w: String) {
        host.warn(&w);
        self.warning = w;
    }
    pub(super) fn begin(
        &mut self,
        j: &Job,
        planned: i64,
        now: i64,
        end: i64,
        host: &mut dyn Host,
    ) -> bool {
        let mut rec = RunRecord {
            job_id: j.id.clone(),
            job_name: j.name.clone(),
            planned,
            start: now,
            end: now,
            ..RunRecord::default()
        };
        let dir = j.action.folder.clone();
        if j.action.records() && host.free_bytes(&dir) < self.settings.min_free_bytes {
            rec.result = RunResult::DiskFull;
            rec.error = "not enough free disk space to start".into();
            self.warn(host, format!("{} ({})", rec.error, j.name));
            self.add_record(rec);
            return false;
        }
        self.before = host.snapshot();
        if let Err(e) = host.apply(&j.action) {
            rec.result = RunResult::Error;
            rec.error = if e.is_empty() {
                "could not tune the radio".into()
            } else {
                e
            };
            let b = self.before.clone();
            host.restore(&b);
            self.add_record(rec);
            return false;
        }
        if j.action.records() {
            self.counter += 1;
            let mut nf = NameFields {
                utc: now,
                zone_offset_s: self.settings.zone.offset(now),
                mode: j.action.mode.clone(),
                job: j.name.clone(),
                freq_hz: j.action.freq_hz,
                counter: self.counter,
                kind: "rec".into(),
                ..NameFields::default()
            };
            if let Schedule::Pass { satellite, .. } = &j.when {
                nf.satellite = satellite.clone();
            }
            if nf.mode.is_empty() || nf.freq_hz <= 0.0 {
                let rs = host.snapshot();
                if nf.mode.is_empty() {
                    nf.mode = rs.mode;
                }
                if nf.freq_hz <= 0.0 {
                    nf.freq_hz = rs.freq_hz;
                }
            }
            let spec = RecordSpec {
                audio: j.action.record_audio,
                iq: j.action.record_iq,
                log: j.action.record_log,
                dir,
                base_name: expand_name(&j.action.name_pattern, &nf),
            };
            if let Err(e) = host.start_recording(&spec) {
                rec.result = RunResult::Error;
                rec.error = if e.is_empty() {
                    "could not start the recording".into()
                } else {
                    e
                };
                let b = self.before.clone();
                host.restore(&b);
                self.add_record(rec);
                return false;
            }
        }
        let iq = host.iq_bytes_per_s();
        self.rate = estimate_bytes_per_s(&j.action, iq, 1.0);
        self.cur = rec;
        self.cur.end = 0;
        self.cur_end = end;
        self.cur_priority = j.priority;
        self.active = true;
        true
    }
    pub(super) fn finish(&mut self, now: i64, host: &mut dyn Host, why: RunResult, err: &str) {
        if !self.active {
            return;
        }
        if self
            .find(&self.cur.job_id)
            .is_some_and(|j| j.action.records())
        {
            self.cur.files = host.stop_recording();
        }
        let b = self.before.clone();
        host.restore(&b);
        let mut r = std::mem::take(&mut self.cur);
        r.end = now.max(r.start);
        r.result = why;
        r.error = err.to_owned();
        self.add_record(r);
        self.active = false;
    }
    pub fn stop_active(&mut self, now: i64, host: &mut dyn Host, why: RunResult) {
        self.finish(now, host, why, "");
    }
    pub(super) fn next_pass(
        &self,
        j: &Job,
        host: &mut dyn Host,
        from: i64,
        now: i64,
    ) -> Option<(i64, i64)> {
        let Schedule::Pass {
            satellite,
            min_elevation_deg,
            lead_s,
        } = &j.when
        else {
            return None;
        };
        host.passes(
            satellite,
            *min_elevation_deg,
            from,
            now + self.settings.pass_horizon_s,
        )
        .into_iter()
        .map(|w| (w.aos - lead_s, w.los))
        .find(|(st, _)| *st > from)
    }
}
