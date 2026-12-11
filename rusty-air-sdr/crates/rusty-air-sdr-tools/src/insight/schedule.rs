// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HF utility insight: overdue broadcasts (port of `schedule_watch.h`).
//! Learns, per station and frequency, the times of the UTC day at which it
//! is decoded. When a learned slot passes with no decode while the receiver
//! was on that frequency for most of the slot, it says "overdue".

use super::Insight;
use std::collections::BTreeMap;

/// The limits of the schedule watch.
#[derive(Debug, Clone, Copy)]
pub struct ScheduleLimits {
    pub tol_min: i32,
    pub min_days: u32,
    pub min_ratio: f64,
    pub listened_share: f64,
    pub grace_min: i32,
    pub freq_tol_hz: f64,
}

impl Default for ScheduleLimits {
    fn default() -> Self {
        ScheduleLimits {
            tol_min: 6,
            min_days: 3,
            min_ratio: 0.6,
            listened_share: 0.8,
            grace_min: 10,
            freq_tol_hz: 1500.0,
        }
    }
}

#[derive(Debug, Clone, Default)]
struct Slot {
    minute: i32,
    hit_days: u32,
    listened_days: u32,
    hit_today: bool,
    said_today: bool,
}

struct Key {
    station: String,
    freq_hz: f64,
    day: i64,
    listened: Box<[bool; 1440]>,
    slots: Vec<Slot>,
}

/// A station with a learned schedule.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Learned {
    pub station: String,
    pub freq_hz: f64,
    /// Minutes of the UTC day.
    pub minutes: Vec<i32>,
}

/// The schedule watch.
#[derive(Default)]
pub struct ScheduleWatch {
    pub limits: ScheduleLimits,
    keys: BTreeMap<String, Key>,
}

fn minute_of(t: f64) -> i32 {
    ((t % 86400.0 + 86400.0) % 86400.0 / 60.0).floor() as i32
}

fn circ_dist(a: i32, b: i32) -> i32 {
    let d = (a - b).abs() % 1440;
    d.min(1440 - d)
}

fn nearest_to(r: i32, m: i32) -> i32 {
    if m - r > 720 {
        m - 1440
    } else if r - m > 720 {
        m + 1440
    } else {
        m
    }
}

fn name(st: &str, hz: f64) -> String {
    format!("{st}|{:.1}", hz / 1e3)
}

const MAX_KEYS: usize = 2000;

impl ScheduleWatch {
    fn learned(&self, s: &Slot) -> bool {
        learned(&self.limits, s)
    }

    fn key_name(&mut self, st: &str, hz: f64) -> Option<String> {
        let tol = self.limits.freq_tol_hz;
        if let Some((k, _)) = self
            .keys
            .iter()
            .find(|(_, k)| k.station == st && (k.freq_hz - hz).abs() <= tol)
        {
            return Some(k.clone());
        }
        if self.keys.len() >= MAX_KEYS {
            return None;
        }
        let n = name(st, hz);
        self.keys.insert(
            n.clone(),
            Key {
                station: st.into(),
                freq_hz: hz,
                day: -1,
                listened: Box::new([false; 1440]),
                slots: Vec::new(),
            },
        );
        Some(n)
    }

    /// A decode of `station` on `freq_hz` at `t` (Unix seconds).
    pub fn decoded(&mut self, t: f64, station: &str, freq_hz: f64) {
        let l = self.limits;
        let Some(n) = self.key_name(station, freq_hz) else {
            return;
        };
        let k = self.keys.get_mut(&n).expect("key exists");
        roll(&l, k, t);
        let m = minute_of(t);
        k.listened[m as usize] = true;
        for s in &mut k.slots {
            if circ_dist(s.minute, m) <= l.tol_min {
                if !s.hit_today {
                    s.hit_today = true;
                    s.minute = ((f64::from(s.minute) * 0.8
                        + f64::from(nearest_to(s.minute, m)) * 0.2)
                        .round() as i32
                        + 1440)
                        % 1440;
                }
                return;
            }
        }
        if k.slots.len() >= 300 {
            return;
        }
        k.slots.push(Slot {
            minute: m,
            hit_today: true,
            ..Slot::default()
        });
    }

    /// About once a minute, with the frequencies the receiver is on.
    pub fn tick(&mut self, now: f64, tuned_hz: &[f64], out: &mut Vec<Insight>) {
        let l = self.limits;
        let m = minute_of(now);
        for (n, k) in &mut self.keys {
            roll(&l, k, now);
            if tuned_hz
                .iter()
                .any(|f| (f - k.freq_hz).abs() <= l.freq_tol_hz)
            {
                k.listened[m as usize] = true;
            }
            let share: Vec<f64> = k
                .slots
                .iter()
                .map(|s| listened_share(&l, k, s.minute))
                .collect();
            for (i, s) in k.slots.iter_mut().enumerate() {
                if s.hit_today || s.said_today || !learned(&l, s) {
                    continue;
                }
                let due = s.minute + l.tol_min + l.grace_min;
                if due >= 1440 || m < due || m > due + 60 || share[i] < l.listened_share {
                    continue;
                }
                s.said_today = true;
                let text = format!(
                    "{} {:.1} kHz overdue (usually at {:02}:{:02} UTC, heard on {} of {} days)",
                    k.station,
                    k.freq_hz / 1e3,
                    s.minute / 60,
                    s.minute % 60,
                    s.hit_days,
                    s.listened_days
                );
                out.push(Insight::new(now, "hfutil", "overdue", 0, n, text));
            }
        }
    }

    /// Each station with a learned schedule.
    pub fn all(&self) -> Vec<Learned> {
        self.keys
            .values()
            .filter_map(|k| {
                let mut minutes: Vec<i32> = k
                    .slots
                    .iter()
                    .filter(|s| self.learned(s))
                    .map(|s| s.minute)
                    .collect();
                minutes.sort_unstable();
                (!minutes.is_empty()).then(|| Learned {
                    station: k.station.clone(),
                    freq_hz: k.freq_hz,
                    minutes,
                })
            })
            .collect()
    }

    /// The count of stations followed (learned or not).
    pub fn followed(&self) -> usize {
        self.keys.len()
    }
}

fn learned(l: &ScheduleLimits, s: &Slot) -> bool {
    s.hit_days >= l.min_days && f64::from(s.hit_days) >= l.min_ratio * f64::from(s.listened_days)
}

fn listened_share(l: &ScheduleLimits, k: &Key, minute: i32) -> f64 {
    let mut on = 0;
    for d in -l.tol_min..=l.tol_min {
        on += usize::from(k.listened[((minute + d + 1440) % 1440) as usize]);
    }
    on as f64 / f64::from(2 * l.tol_min + 1)
}

/// A new UTC day: count the slots of the day before.
fn roll(l: &ScheduleLimits, k: &mut Key, t: f64) {
    let day = (t / 86400.0).floor() as i64;
    if k.day == day {
        return;
    }
    if k.day >= 0 {
        let share: Vec<f64> = k
            .slots
            .iter()
            .map(|s| listened_share(l, k, s.minute))
            .collect();
        for (s, sh) in k.slots.iter_mut().zip(share) {
            if s.hit_today {
                s.hit_days += 1;
                s.listened_days += 1;
            } else if sh >= l.listened_share {
                s.listened_days += 1;
            }
            s.hit_today = false;
            s.said_today = false;
        }
        // slots heard once and never again after a week of listening are noise
        k.slots
            .retain(|s| !(s.listened_days >= 7 && s.hit_days * 4 < s.listened_days));
    }
    k.day = day;
    k.listened.fill(false);
}
