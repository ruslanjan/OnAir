// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Scheduler {
    fn collect_due(&mut self, now: i64, host: &mut dyn Host) {
        let base0 = if self.last_tick > 0 {
            self.last_tick
        } else if self.settings.last_seen > 0 && self.settings.last_seen < now {
            self.settings.last_seen
        } else {
            now
        };
        let late_ok = (2 * self.settings.tick_s).max(10);
        let zone = self.settings.zone;
        for j in self.jobs.clone() {
            if !j.enabled || j.when.problem().is_some() {
                continue;
            }
            let pass = matches!(j.when, Schedule::Pass { .. });
            if !self.next_due.contains_key(&j.id) {
                if pass {
                    if self.next_query.get(&j.id).is_some_and(|&q| q > now) {
                        continue;
                    }
                    match self.next_pass(&j, host, base0, now) {
                        Some((st, los)) => {
                            self.next_due.insert(j.id.clone(), st);
                            self.pass_end.insert(j.id.clone(), los);
                        }
                        None => {
                            self.next_query.insert(j.id.clone(), now + 600);
                            continue;
                        }
                    }
                } else {
                    match j.when.next_run(zone, base0) {
                        Some(n) => {
                            self.next_due.insert(j.id.clone(), n);
                        }
                        None => continue,
                    }
                }
            }
            let first = self.next_due[&j.id];
            if first > now {
                continue;
            }
            let starts = if pass {
                vec![first]
            } else {
                j.when.runs_between(zone, first - 1, now, 200)
            };
            let mut missed = Vec::new();
            for st in starts {
                let r = PlannedRun {
                    job_id: j.id.clone(),
                    priority: j.priority,
                    fixed_end: j.fixed_end || pass,
                    start: st,
                    end: if pass {
                        self.pass_end.get(&j.id).copied().unwrap_or(st + 600)
                    } else {
                        st + duration_of(&j)
                    },
                    ..PlannedRun::default()
                };
                if now - st <= late_ok {
                    self.pending.push(r);
                } else {
                    missed.push(r);
                }
            }
            if !missed.is_empty() {
                let late = missed_runs(&j, &missed, now, self.settings.conflict.min_run_s);
                let keep = if late.is_empty() {
                    None
                } else {
                    missed.last().map(|m| m.start)
                };
                for m in missed.iter().filter(|m| Some(m.start) != keep).take(20) {
                    self.add_record(RunRecord {
                        job_id: j.id.clone(),
                        job_name: j.name.clone(),
                        planned: m.start,
                        result: RunResult::Missed,
                        error: "the program was not running or the computer was asleep".into(),
                        ..RunRecord::default()
                    });
                }
                self.pending.extend(late);
            }
            if pass {
                self.next_due.remove(&j.id);
                let from = now.max(self.pass_end.get(&j.id).copied().unwrap_or(now));
                match self.next_pass(&j, host, from, now) {
                    Some((st, los)) if st > now => {
                        self.next_due.insert(j.id.clone(), st);
                        self.pass_end.insert(j.id.clone(), los);
                    }
                    _ => {
                        self.next_query.insert(j.id.clone(), now + 600);
                    }
                }
            } else {
                let n = j.when.next_run(zone, now.max(first)).unwrap_or(i64::MAX);
                self.next_due.insert(j.id.clone(), n);
            }
        }
    }
    /// Call about every `tick_s`: starts due runs, ends finished ones,
    /// applies the conflict and missed-run rules and the disk guard.
    pub fn tick(&mut self, now: i64, host: &mut dyn Host) {
        if woke_up(self.last_tick, now, self.settings.tick_s) {
            let w = if now < self.last_tick {
                "the clock went back".to_owned()
            } else {
                format!("woke up after {} min", (now - self.last_tick) / 60)
            };
            self.warn(host, w);
        }
        self.collect_due(now, host);
        self.last_tick = now;
        self.settings.last_seen = now;
        let cp = self.settings.conflict.clone();
        if self.active {
            if now >= self.cur_end {
                self.finish(now, host, RunResult::Done, "");
            } else if let Some(j) = self.find(&self.cur.job_id).cloned()
                && j.action.records()
            {
                match disk_guard(
                    host.free_bytes(&j.action.folder),
                    self.settings.min_free_bytes,
                    self.rate,
                    120,
                ) {
                    DiskState::Stop => {
                        self.warn(
                            host,
                            format!("free disk space is below the limit: the recording of {} was stopped", j.name),
                        );
                        self.finish(
                            now,
                            host,
                            RunResult::DiskFull,
                            "free disk space below the limit",
                        );
                    }
                    DiskState::Warn if !self.warning.contains("running out") => {
                        self.warn(host, format!("disk space is running out during {}", j.name));
                    }
                    _ => {}
                }
            }
        }
        let mut i = 0;
        while i < self.pending.len() {
            let p = self.pending[i].clone();
            let j = self.find(&p.job_id).cloned();
            let window_over = p.fixed_end && p.end - now < cp.min_run_s;
            let stale = j.as_ref().is_none_or(|j| !j.enabled)
                || now - p.start > cp.max_delay_s
                || window_over;
            if stale {
                if let Some(j) = j {
                    self.add_record(RunRecord {
                        job_id: j.id.clone(),
                        job_name: j.name.clone(),
                        planned: p.start,
                        result: RunResult::Skipped,
                        error: if window_over {
                            "the window was over before it could start".into()
                        } else {
                            "waited too long behind another job".into()
                        },
                        ..RunRecord::default()
                    });
                }
                self.pending.remove(i);
            } else {
                i += 1;
            }
        }
        if self.pending.is_empty() {
            return;
        }
        self.pending
            .sort_by(|a, b| b.priority.cmp(&a.priority).then(a.start.cmp(&b.start)));
        if self.active && self.pending[0].priority > self.cur_priority {
            self.finish(
                now,
                host,
                RunResult::Preempted,
                "cut short by a higher priority job",
            );
        }
        while !self.pending.is_empty() && !self.active {
            let p = self.pending.remove(0);
            let Some(j) = self.find(&p.job_id).cloned() else {
                continue;
            };
            let end = if p.fixed_end {
                p.end
            } else {
                now + (p.end - p.start)
            };
            if end - now < cp.min_run_s {
                continue;
            }
            self.begin(&j, p.start, now, end, host);
        }
        if !cp.queue {
            for p in std::mem::take(&mut self.pending) {
                if let Some(j) = self.find(&p.job_id).cloned() {
                    self.add_record(RunRecord {
                        job_id: j.id,
                        job_name: j.name,
                        planned: p.start,
                        result: RunResult::Skipped,
                        error: "another job was running".into(),
                        ..RunRecord::default()
                    });
                }
            }
        }
    }
    /// "Run now": the job starts at once for its duration, over a running
    /// run of lower priority.
    pub fn run_now(&mut self, id: &str, now: i64, host: &mut dyn Host) -> bool {
        let Some(j) = self.find(id).cloned() else {
            return false;
        };
        if self.active {
            if j.priority <= self.cur_priority {
                return false;
            }
            self.finish(
                now,
                host,
                RunResult::Preempted,
                &format!("cut short by {}", j.name),
            );
        }
        self.begin(&j, now, now, now + duration_of(&j), host)
    }
    /// The next run of a job (UTC).
    pub fn next_run_of(&self, j: &Job, now: i64, host: &mut dyn Host) -> Option<i64> {
        if matches!(j.when, Schedule::Pass { .. }) {
            return self.next_pass(j, host, now, now).map(|p| p.0);
        }
        j.when.next_run(self.settings.zone, now)
    }
    /// The runs of the enabled jobs inside the horizon, after the conflict
    /// rules.
    pub fn upcoming(&self, now: i64, horizon_s: i64, host: &mut dyn Host) -> Vec<PlannedRun> {
        let mut all = Vec::new();
        for j in self.jobs.iter().filter(|j| j.enabled) {
            if let Schedule::Pass {
                satellite,
                min_elevation_deg,
                lead_s,
            } = &j.when
            {
                for w in host.passes(satellite, *min_elevation_deg, now, now + horizon_s) {
                    if w.aos - lead_s > now {
                        all.push(PlannedRun {
                            job_id: j.id.clone(),
                            priority: j.priority,
                            fixed_end: true,
                            start: w.aos - lead_s,
                            end: w.los,
                            ..PlannedRun::default()
                        });
                    }
                }
            } else {
                for st in j
                    .when
                    .runs_between(self.settings.zone, now, now + horizon_s, 60)
                {
                    all.push(PlannedRun {
                        job_id: j.id.clone(),
                        priority: j.priority,
                        fixed_end: j.fixed_end,
                        start: st,
                        end: st + duration_of(j),
                        ..PlannedRun::default()
                    });
                }
            }
        }
        resolve_overlaps(all, &self.settings.conflict)
    }
}

/// The jobs and settings as JSON text.
pub fn to_json(jobs: &[Job], s: &Settings) -> String {
    serde_json::to_string_pretty(&serde_json::json!({ "jobs": jobs, "settings": s }))
        .unwrap_or_default()
}

pub fn from_json(text: &str) -> Result<(Vec<Job>, Settings), String> {
    #[derive(Deserialize)]
    struct F {
        #[serde(default)]
        jobs: Vec<Job>,
        #[serde(default)]
        settings: Settings,
    }
    let f: F = serde_json::from_str(text).map_err(|e| e.to_string())?;
    Ok((f.jobs, f.settings))
}

/// A new job id that is not in `jobs`.
pub fn new_job_id(jobs: &[Job]) -> String {
    (1..)
        .map(|n| format!("job{n}"))
        .find(|id| jobs.iter().all(|j| &j.id != id))
        .unwrap_or_default()
}

impl ChannelHost {
    pub(super) fn send(&self, r: HostRequest) -> Result<(), String> {
        let ok = self.tx.try_send(r).is_ok();
        if let Some(w) = &self.waker {
            w();
        }
        if ok {
            Ok(())
        } else {
            Err("the app did not take the request (queue full)".into())
        }
    }
}

impl Host for ChannelHost {
    fn snapshot(&mut self) -> RadioState {
        self.radio.lock().map(|r| r.clone()).unwrap_or_default()
    }
    fn apply(&mut self, a: &Action) -> Result<(), String> {
        self.send(HostRequest::Apply(a.clone()))
    }
    fn start_recording(&mut self, _r: &RecordSpec) -> Result<(), String> {
        Err("recording is not available yet (it comes with the audio package)".into())
    }
    fn stop_recording(&mut self) -> Vec<FileResult> {
        Vec::new()
    }
    fn restore(&mut self, before: &RadioState) {
        let _ = self.send(HostRequest::Restore(before.clone()));
    }
    fn free_bytes(&mut self, _dir: &str) -> i64 {
        // not known without a system call: the disk guard is off
        i64::MAX
    }
    fn passes(&mut self, _s: &str, _e: f64, _f: i64, _t: i64) -> Vec<PassWindow> {
        // satellite passes come with the geo package
        Vec::new()
    }
    fn warn(&mut self, w: &str) {
        let _ = self.send(HostRequest::Warn(w.to_owned()));
    }
}
