// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn utc(y: i64, m: u32, d: u32, h: u32, mi: u32) -> i64 {
    days_from_civil(y, m, d) * 86_400 + i64::from(h * 3600 + mi * 60)
}

#[test]
fn cron_parsing() {
    let c = parse_cron("*/15 6-8 * * 1-5").unwrap();
    assert!(c.min[0] && c.min[15] && c.min[45] && !c.min[1]);
    assert!(c.hour[6] && c.hour[8] && !c.hour[9]);
    assert!(c.dom_any && !c.dow_any);
    assert!(c.dow[1] && c.dow[5] && !c.dow[0]);
    assert!(parse_cron("0 0 * * 7").unwrap().dow[0]);
    assert!(parse_cron("5/10 * * * *").unwrap().min[55]);
    for bad in [
        "",
        "* * * *",
        "60 * * * *",
        "* * 0 * *",
        "*/0 * * * *",
        "a * * * *",
        "1,,2 * * * *",
        "5-1 * * * *",
    ] {
        assert!(parse_cron(bad).is_err(), "{bad}");
    }
}

#[test]
fn next_runs() {
    let z = Zone::Utc;
    let t = utc(2026, 10, 22, 14, 5);
    let d = Schedule::Daily {
        hour: 6,
        minute: 30,
    };
    assert_eq!(d.next_run(z, t), Some(utc(2026, 10, 23, 6, 30)));
    assert_eq!(
        d.next_run(z, utc(2026, 10, 23, 6, 29)),
        Some(utc(2026, 10, 23, 6, 30))
    );
    assert_eq!(
        d.next_run(z, utc(2026, 10, 23, 6, 30)),
        Some(utc(2026, 10, 24, 6, 30))
    );
    // 2026-10-22 is a Thursday; next Monday is the 26th
    let w = Schedule::Weekly {
        hour: 9,
        minute: 0,
        weekdays: 1 << 1,
    };
    assert_eq!(w.next_run(z, t), Some(utc(2026, 10, 26, 9, 0)));
    let c = Schedule::Cron {
        line: "0 */6 * * *".into(),
    };
    assert_eq!(c.next_run(z, t), Some(utc(2026, 10, 22, 18, 0)));
    // day of month or weekday: the 1st, or a Sunday
    let c2 = Schedule::Cron {
        line: "0 0 1 * 0".into(),
    };
    assert_eq!(c2.next_run(z, t), Some(utc(2026, 10, 25, 0, 0)));
    assert_eq!(
        c2.next_run(z, utc(2026, 10, 25, 0, 0)),
        Some(utc(2026, 11, 1, 0, 0))
    );
    let e = Schedule::Every {
        at: 1000,
        every_s: 3600,
    };
    assert_eq!(e.next_run(z, 0), Some(1000));
    assert_eq!(e.next_run(z, 1000), Some(4600));
    assert_eq!(Schedule::Once { at: 50 }.next_run(z, 50), None);
    assert_eq!(c.runs_between(z, t, t + 86_400, 100).len(), 4);
    // February 30 never comes
    assert_eq!(
        Schedule::Cron {
            line: "0 0 30 2 *".into()
        }
        .next_run(z, t),
        None
    );
}

#[test]
fn zones_and_daylight_saving() {
    let eu = Zone::Eu(3600);
    assert_eq!(eu.offset(utc(2026, 1, 15, 12, 0)), 3600);
    assert_eq!(eu.offset(utc(2026, 7, 15, 12, 0)), 7200);
    // 2026-03-29 is the last Sunday of March: 02:30 local does not exist
    assert_eq!(
        local_to_utc(eu, 2026, 3, 29, 2, 30, 0),
        utc(2026, 3, 29, 1, 30)
    );
    // 2026-10-25: 02:30 local is there twice; the first is 00:30 UTC
    assert_eq!(
        local_to_utc(eu, 2026, 10, 25, 2, 30, 0),
        utc(2026, 10, 25, 0, 30)
    );
    let d = Schedule::Daily { hour: 6, minute: 0 };
    assert_eq!(
        d.next_run(eu, utc(2026, 7, 1, 0, 0)),
        Some(utc(2026, 7, 1, 4, 0))
    );
    let us = Zone::Us(-5 * 3600);
    assert_eq!(us.offset(utc(2026, 7, 1, 12, 0)), -4 * 3600);
    assert_eq!(us.offset(utc(2026, 12, 1, 12, 0)), -5 * 3600);
    // 2026-03-08 02:00 EST -> 07:00 UTC
    assert_eq!(us.offset(utc(2026, 3, 8, 6, 59)), -5 * 3600);
    assert_eq!(us.offset(utc(2026, 3, 8, 7, 0)), -4 * 3600);
    assert_eq!(Zone::Fixed(19_800).describe(), "UTC+5:30");
}

#[test]
fn names() {
    let f = NameFields {
        utc: utc(2026, 10, 22, 14, 5) + 9,
        zone_offset_s: 3600,
        mode: "fm".into(),
        job: "Morning: news".into(),
        freq_hz: 93.9e6,
        counter: 7,
        ..NameFields::default()
    };
    assert_eq!(expand_name("", &f), "2026-10-22_15-05-09_fm_93.900MHz");
    assert_eq!(
        expand_name("{job}/{utctime}_{n:3}", &f),
        "Morning_ news/14-05-09_007"
    );
    assert_eq!(expand_name("../{mode}/./x..", &f), "fm/x");
    assert_eq!(expand_name("{bogus}", &f), "recording");
    assert_eq!(validate_name("{date}_{n:2}"), None);
    assert!(validate_name("{date").is_some());
    assert!(validate_name("x}").is_some());
    assert!(validate_name("{nope}").is_some());
    assert!(validate_name("{date:2}").is_some());
}

fn run(id: &str, s: i64, e: i64, p: i32) -> PlannedRun {
    PlannedRun {
        job_id: id.into(),
        start: s,
        end: e,
        priority: p,
        ..PlannedRun::default()
    }
}

#[test]
fn overlaps() {
    let p = ConflictPolicy::default();
    let r = resolve_overlaps(vec![run("a", 0, 600, 0), run("b", 300, 900, 1)], &p);
    assert_eq!(r[0].state, RunState::Shortened);
    assert_eq!(r[0].end, 300);
    assert_eq!(r[1].state, RunState::Runs);
    let r = resolve_overlaps(vec![run("a", 0, 600, 1), run("b", 300, 900, 0)], &p);
    assert_eq!(r[1].state, RunState::Delayed);
    assert_eq!((r[1].start, r[1].end), (600, 1200));
    let r = resolve_overlaps(vec![run("a", 0, 6000, 1), run("b", 300, 900, 0)], &p);
    assert_eq!(r[1].state, RunState::Dropped);
    let r = resolve_overlaps(vec![run("a", 0, 600, 0), run("b", 10, 900, 1)], &p);
    assert_eq!(r[0].state, RunState::Dropped);
}

#[derive(Default)]
struct FakeHost {
    radio: RadioState,
    applied: Vec<Action>,
    restored: usize,
    free: i64,
    warns: Vec<String>,
}

impl Host for FakeHost {
    fn snapshot(&mut self) -> RadioState {
        self.radio.clone()
    }
    fn apply(&mut self, a: &Action) -> Result<(), String> {
        if a.freq_hz < 0.0 {
            return Err("bad".into());
        }
        self.applied.push(a.clone());
        self.radio.freq_hz = a.freq_hz;
        Ok(())
    }
    fn start_recording(&mut self, _r: &RecordSpec) -> Result<(), String> {
        Ok(())
    }
    fn stop_recording(&mut self) -> Vec<FileResult> {
        vec![FileResult {
            path: "x.wav".into(),
            kind: "audio".into(),
            bytes: 10,
        }]
    }
    fn restore(&mut self, b: &RadioState) {
        self.restored += 1;
        self.radio = b.clone();
    }
    fn free_bytes(&mut self, _d: &str) -> i64 {
        self.free
    }
    fn passes(&mut self, _s: &str, _e: f64, from: i64, to: i64) -> Vec<PassWindow> {
        // a pass every 6000 s, 600 s long
        let mut v = Vec::new();
        let mut a = (from / 6000 + 1) * 6000;
        while a < to {
            v.push(PassWindow {
                aos: a,
                los: a + 600,
                max_el_deg: 40.0,
            });
            a += 6000;
        }
        v
    }
    fn warn(&mut self, w: &str) {
        self.warns.push(w.into());
    }
}

fn job(id: &str, when: Schedule, dur: i64, prio: i32, f: f64) -> Job {
    Job {
        id: id.into(),
        name: id.into(),
        when,
        duration_s: dur,
        priority: prio,
        action: Action {
            freq_hz: f,
            ..Action::default()
        },
        ..Job::default()
    }
}

#[test]
fn scheduler_runs_preempts_and_restores() {
    let t0 = 1_000_000;
    let mut s = Scheduler::new(
        vec![
            job(
                "a",
                Schedule::Every {
                    at: t0 + 10,
                    every_s: 100_000,
                },
                300,
                0,
                100e6,
            ),
            job("b", Schedule::Once { at: t0 + 100 }, 60, 5, 200e6),
        ],
        Settings::default(),
    );
    let mut h = FakeHost {
        free: i64::MAX,
        radio: RadioState {
            freq_hz: 1e6,
            ..RadioState::default()
        },
        ..FakeHost::default()
    };
    let mut t = t0;
    while t < t0 + 1000 {
        s.tick(t, &mut h);
        t += 5;
    }
    let res: Vec<(String, RunResult)> = s
        .history
        .iter()
        .map(|r| (r.job_id.clone(), r.result))
        .collect();
    assert_eq!(
        res,
        vec![
            ("a".into(), RunResult::Preempted),
            ("b".into(), RunResult::Done)
        ]
    );
    assert_eq!(h.applied.len(), 2);
    assert_eq!(h.radio.freq_hz, 1e6, "tuned back");
    assert_eq!(s.history[1].end - s.history[1].start, 60);
}

#[test]
fn missed_runs_while_closed() {
    let t0 = 2_000_000;
    let mut j = job(
        "a",
        Schedule::Every {
            at: t0,
            every_s: 3600,
        },
        1200,
        0,
        1e6,
    );
    j.missed = Missed::RunLate;
    let st = Settings {
        last_seen: t0 - 10,
        ..Settings::default()
    };
    let mut s = Scheduler::new(vec![j.clone()], st.clone());
    let mut h = FakeHost {
        free: i64::MAX,
        ..FakeHost::default()
    };
    // the program comes back 2.1 h later: runs at t0, t0+3600 and t0+7200 were missed
    s.tick(t0 + 7600, &mut h);
    let missed = s
        .history
        .iter()
        .filter(|r| r.result == RunResult::Missed)
        .count();
    assert_eq!(missed, 2);
    assert!(s.active(), "the last one runs late");
    // Skip: all three are missed, nothing runs
    j.missed = Missed::Skip;
    let mut s = Scheduler::new(vec![j], st);
    s.tick(t0 + 7600, &mut h);
    assert_eq!(s.history.len(), 3);
    assert!(!s.active());
    assert!(woke_up(100, 1000, 5));
    assert!(!woke_up(100, 105, 5));
}

#[test]
fn disk_and_errors() {
    assert_eq!(disk_guard(100, 200, 0.0, 120), DiskState::Stop);
    assert_eq!(disk_guard(1000, 200, 10.0, 120), DiskState::Warn);
    assert_eq!(disk_guard(10_000, 200, 10.0, 120), DiskState::Ok);
    let mut j = job("a", Schedule::Once { at: 10 }, 60, 0, 1e6);
    j.action.record_audio = true;
    let mut s = Scheduler::new(
        vec![j, job("b", Schedule::Once { at: 1000 }, 60, 0, -1.0)],
        Settings::default(),
    );
    let mut h = FakeHost {
        free: 0,
        ..FakeHost::default()
    };
    for t in (0..1100).step_by(5) {
        s.tick(t, &mut h);
    }
    assert_eq!(s.history[0].result, RunResult::DiskFull);
    assert_eq!(s.history[1].result, RunResult::Error);
    assert!(!h.warns.is_empty());
}

#[test]
fn pass_jobs_and_upcoming() {
    let mut s = Scheduler::new(
        vec![job(
            "p",
            Schedule::Pass {
                satellite: "ISS".into(),
                min_elevation_deg: 10.0,
                lead_s: 60,
            },
            0,
            0,
            145.8e6,
        )],
        Settings::default(),
    );
    let mut h = FakeHost {
        free: i64::MAX,
        ..FakeHost::default()
    };
    let up = s.upcoming(100, 20_000, &mut h);
    assert_eq!(up.len(), 3);
    assert_eq!((up[0].start, up[0].end), (5940, 6600));
    for t in (100..7000).step_by(5) {
        s.tick(t, &mut h);
    }
    assert_eq!(s.history.len(), 1);
    assert_eq!(s.history[0].result, RunResult::Done);
    assert_eq!(s.history[0].end, 6600);
}

#[test]
fn json_round_trip() {
    let jobs = vec![
        job(
            "a",
            Schedule::Cron {
                line: "0 6 * * *".into(),
            },
            60,
            1,
            1e6,
        ),
        job(
            "b",
            Schedule::Weekly {
                hour: 1,
                minute: 2,
                weekdays: 3,
            },
            60,
            1,
            1e6,
        ),
    ];
    let st = Settings {
        zone: Zone::Eu(3600),
        ..Settings::default()
    };
    let (j2, s2) = from_json(&to_json(&jobs, &st)).unwrap();
    assert_eq!(j2, jobs);
    assert_eq!(s2, st);
    assert!(from_json("{").is_err());
    assert_eq!(new_job_id(&jobs), "job1");
    assert_eq!(jobs[1].when.describe(), "Sun,Mon 01:02");
}

#[test]
fn runner_thread_sends_requests() {
    let mut s = Scheduler::default();
    s.jobs
        .push(job("a", Schedule::Once { at: i64::MAX - 10 }, 60, 0, 7e6));
    let r = SchedRunner::spawn(s, None);
    assert!(r.send(SchedCmd::RunNow("a".into())));
    let mut got = Vec::new();
    for _ in 0..100 {
        got.extend(r.take_requests());
        if !got.is_empty() {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
    assert!(matches!(&got[0], HostRequest::Apply(a) if a.freq_hz == 7e6));
}
