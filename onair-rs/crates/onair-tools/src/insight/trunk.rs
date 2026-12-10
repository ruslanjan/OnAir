// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Trunk load (Erlang B) and talkgroup changes (port of `TrunkLoad` and
//! `TalkgroupChanges` of `voice_activity.h`).

use super::Insight;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// Erlang B: the blocking probability of `n` channels offered `a` Erlangs.
pub fn erlang_b(n: usize, a: f64) -> f64 {
    if n == 0 {
        return 1.0;
    }
    if !(a > 0.0) {
        return 0.0;
    }
    let mut b = 1.0;
    for k in 1..=n {
        b = a * b / (k as f64 + a * b);
    }
    b
}

/// The offered traffic that `n` channels carry as `carried` Erlangs.
pub fn offered_from_carried(n: usize, carried: f64) -> f64 {
    if n == 0 || !(carried > 0.0) {
        return 0.0;
    }
    if carried >= n as f64 * 0.999 {
        return n as f64 * 10.0; // saturated: the offered traffic is not known
    }
    let (mut lo, mut hi) = (carried, (carried * 2.0).max(1.0));
    while hi * (1.0 - erlang_b(n, hi)) < carried && hi < n as f64 * 1000.0 {
        hi *= 2.0;
    }
    for _ in 0..80 {
        let m = (lo + hi) / 2.0;
        if m * (1.0 - erlang_b(n, m)) < carried {
            lo = m;
        } else {
            hi = m;
        }
    }
    (lo + hi) / 2.0
}

/// One hour of a trunked system.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TrunkHour {
    pub start: f64,
    pub calls: u32,
    pub carried_erl: f64,
    pub offered_erl: f64,
    pub blocking: f64,
    pub peak_concurrent: usize,
    pub channels: usize,
}

/// The load of one trunked system.
pub struct TrunkLoad {
    pub near_capacity: f64,
    pub settle_sec: f64,
    fixed_channels: usize,
    channels: BTreeSet<String>,
    calls: VecDeque<(f64, f64)>,
    hours: VecDeque<TrunkHour>,
    last_reported: f64,
}

impl Default for TrunkLoad {
    fn default() -> Self {
        TrunkLoad {
            near_capacity: 0.05,
            settle_sec: 300.0,
            fixed_channels: 0,
            channels: BTreeSet::new(),
            calls: VecDeque::new(),
            hours: VecDeque::new(),
            last_reported: 0.0,
        }
    }
}

impl TrunkLoad {
    /// The voice channels of the system when known; else the ones seen.
    pub fn set_channels(&mut self, n: usize) {
        self.fixed_channels = n;
    }

    /// One call; `channel` is a stable id of the voice channel.
    pub fn add_call(&mut self, start: f64, end: f64, channel: &str) {
        if !(end >= start) {
            return;
        }
        self.calls.push_back((start, end));
        if !channel.is_empty() && self.channels.len() < 1000 {
            self.channels.insert(channel.to_string());
        }
        if self.calls.len() > 200_000 {
            self.calls.pop_front();
        }
    }

    pub fn channels(&self) -> usize {
        if self.fixed_channels > 0 {
            self.fixed_channels
        } else {
            self.channels.len()
        }
    }

    /// The hour that starts at `h0`.
    pub fn hour(&self, h0: f64) -> TrunkHour {
        let mut r = TrunkHour {
            start: h0,
            channels: self.channels(),
            ..Default::default()
        };
        let h1 = h0 + 3600.0;
        let mut ev: Vec<(f64, i32)> = Vec::new();
        let mut air = 0.0;
        for &(s, e) in &self.calls {
            let (a, b) = (s.max(h0), e.min(h1));
            if b <= a {
                continue;
            }
            air += b - a;
            if s >= h0 && s < h1 {
                r.calls += 1;
            }
            ev.push((a, 1));
            ev.push((b, -1));
        }
        ev.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
        let mut cur = 0i32;
        for (_, d) in ev {
            cur += d;
            r.peak_concurrent = r.peak_concurrent.max(cur.max(0) as usize);
        }
        r.carried_erl = air / 3600.0;
        let n = r.channels.max(r.peak_concurrent);
        r.offered_erl = offered_from_carried(n, r.carried_erl);
        r.blocking = erlang_b(n, r.offered_erl);
        r
    }

    /// Close the hours that ended at least `settle_sec` ago; say "near
    /// capacity" once per hour.
    pub fn tick(&mut self, now: f64, system: &str, out: &mut Vec<Insight>) {
        let last_closed = ((now - self.settle_sec) / 3600.0).floor() * 3600.0 - 3600.0;
        if last_closed <= self.last_reported {
            return;
        }
        if self.last_reported == 0.0 {
            match self.calls.front() {
                Some(c) => self.last_reported = (c.0 / 3600.0).floor() * 3600.0 - 3600.0,
                None => {
                    self.last_reported = last_closed;
                    return;
                }
            }
        }
        // at most one week of hours in one tick
        let mut h = (self.last_reported + 3600.0).max(last_closed - 7.0 * 86400.0);
        while h <= last_closed {
            let r = self.hour(h);
            self.hours.push_back(r);
            if self.hours.len() > 24 * 60 {
                self.hours.pop_front();
            }
            if r.calls > 0 && r.blocking > self.near_capacity {
                let text = format!(
                    "{system} near capacity: {:.1} Erlang offered on {} channels, {:.0} % of calls likely blocked (peak {} at once)",
                    r.offered_erl,
                    r.channels.max(r.peak_concurrent),
                    r.blocking * 100.0,
                    r.peak_concurrent
                );
                out.push(Insight::new(now, "voice", "trunk_load", 1, system, text));
            }
            h += 3600.0;
        }
        self.last_reported = last_closed;
    }

    pub fn hours(&self) -> &VecDeque<TrunkHour> {
        &self.hours
    }
}

#[derive(Default)]
struct St {
    calls: u32,
    run: u32,
    enc: bool,
    last: f64,
    emerg_said: Option<f64>,
    emerg: VecDeque<f64>,
}

/// Clear and encrypted changes, dormant talkgroups that wake up, and
/// emergency calls that cluster on one talkgroup.
#[derive(Default)]
pub struct TalkgroupChanges {
    st: BTreeMap<String, St>,
}

const STABLE_CALLS: u32 = 3;
const DORMANT_SEC: f64 = 7.0 * 86400.0;
const DORMANT_MIN_CALLS: u32 = 3;
const EMERGENCY_WINDOW_SEC: f64 = 600.0;
const EMERGENCY_CALLS: usize = 2;

impl TalkgroupChanges {
    pub fn add_call(
        &mut self,
        end: f64,
        tg: &str,
        encrypted: bool,
        emergency: bool,
        out: &mut Vec<Insight>,
    ) {
        if tg.is_empty() || (self.st.len() > 5000 && !self.st.contains_key(tg)) {
            return;
        }
        let s = self.st.entry(tg.to_string()).or_default();
        if s.calls >= DORMANT_MIN_CALLS && s.last > 0.0 && end - s.last > DORMANT_SEC {
            let text = format!(
                "{tg} active again after {:.0} days",
                (end - s.last) / 86400.0
            );
            out.push(Insight::new(end, "voice", "tg_awake", 0, tg, text));
        }
        if s.calls > 0 && encrypted != s.enc {
            if s.run >= STABLE_CALLS {
                let (kind, sev, text) = if encrypted {
                    (
                        "tg_encrypted",
                        1,
                        format!("{tg} went encrypted (it was clear for {} calls)", s.run),
                    )
                } else {
                    (
                        "tg_clear",
                        0,
                        format!("{tg} is clear again (it was encrypted for {} calls)", s.run),
                    )
                };
                out.push(Insight::new(end, "voice", kind, sev, tg, text));
            }
            s.enc = encrypted;
            s.run = 1;
        } else {
            s.enc = encrypted;
            s.run += 1;
        }
        if emergency {
            s.emerg.push_back(end);
            while s
                .emerg
                .front()
                .is_some_and(|&f| end - f > EMERGENCY_WINDOW_SEC)
            {
                s.emerg.pop_front();
            }
            if s.emerg.len() >= EMERGENCY_CALLS
                && s.emerg_said.is_none_or(|x| end - x > EMERGENCY_WINDOW_SEC)
            {
                s.emerg_said = Some(end);
                let first = s.emerg.front().copied().unwrap_or(end);
                let text = format!(
                    "{tg}: {} emergency calls in {:.0} min",
                    s.emerg.len(),
                    ((end - first) / 60.0).max(1.0)
                );
                out.push(Insight::new(end, "voice", "tg_emergency", 2, tg, text));
            }
        }
        s.calls += 1;
        s.last = end;
    }
}
