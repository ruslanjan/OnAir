// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl TrunkPool {
    fn add_record(&mut self, g: &GrantEvent, d: &AccessDecision, now: f64) -> u64 {
        let r = CallRecord {
            id: self.next,
            wall_start: self.wall_base + now as i64,
            start_s: now,
            last_voice_s: now,
            last_grant_s: now,
            proto: g.proto,
            tg: g.tg,
            src: g.src,
            slot: g.slot,
            channel: g.channel,
            freq_hz: g.freq_hz,
            priority: d.priority,
            record: d.record,
            emergency: g.emergency,
            group: g.group,
            site: g.site,
            quality_db: g.quality_db,
            ..Default::default()
        };
        self.next += 1;
        self.log.push(r);
        if self.log.len() > MAX_LOG {
            let drop = self
                .log
                .iter()
                .take(200)
                .take_while(|r| !r.active())
                .count();
            self.log.drain(..drop);
        }
        self.st.calls += 1;
        self.next - 1
    }
    fn miss(&mut self, id: u64, why: &str, now: f64) {
        if let Some(k) = self.row(id) {
            let r = &mut self.log[k];
            r.missed = true;
            r.followed = false;
            r.note = why.into();
            r.state = CallState::Ended;
            r.end_s = now;
            r.end_reason = "not followed".into();
        }
    }
    pub(super) fn voice_radios(&self) -> usize {
        self.dev
            .iter()
            .enumerate()
            .filter(|(i, d)| {
                Some(*i) != self.ctl && d.rx.is_some() && d.enabled && d.role != Role::Lost
            })
            .count()
    }
    // -------------------------------------------------------------------------------------------- grants

    /// A grant from the control channel at the time `now` (seconds).
    pub fn on_grant(&mut self, g: &GrantEvent, now: f64) {
        self.last_now = self.last_now.max(now);
        self.st.grants += 1;
        self.on_control_seen(now);
        if g.freq_hz <= 0.0 {
            let key = -1.0 - g.channel as f64;
            if self.noted_recently(key, now) {
                return;
            }
            self.note(format!(
                "Grant for channel {}: its frequency is not known yet. It is learnt when a call on it is heard \
                 (turn on Whole span) or the network announces it; or add \"chan,{},<MHz>\" to the channel plan",
                g.channel, g.channel
            ));
            return;
        }
        // A late grant for a call that just ended does not open it again.
        if self.ended.iter().any(|&(tg, f, t)| {
            tg == g.tg && (f - g.freq_hz).abs() < 1.0 && now - t < self.cfg.ended_cooldown_s
        }) {
            return;
        }
        if self
            .block
            .iter()
            .any(|&(tg, until)| tg == g.tg && now < until)
        {
            return;
        }
        // The same call from another site is one call.
        if self.cfg.dedup_sites && g.site >= 0 {
            let cool = self.cfg.ended_cooldown_s;
            let found = self.log.iter().position(|r| {
                r.tg == g.tg
                    && r.group == g.group
                    && r.proto == g.proto
                    && r.site >= 0
                    && r.site != g.site
                    && r.followed
                    && (r.active() || now - r.end_s < cool)
                    && !(g.src >= 0 && r.src >= 0 && g.src != r.src)
            });
            if let Some(k) = found {
                let r = &mut self.log[k];
                r.last_grant_s = now;
                if !r.alt_sites.contains(&g.site) {
                    r.alt_sites.push(g.site);
                    r.duplicates += 1;
                    self.st.duplicates += 1;
                    if r.note.is_empty() {
                        r.note = format!("also granted by site {}", g.site);
                    }
                }
                let id = r.id;
                let swap = r.active()
                    && now - r.start_s <= self.cfg.dedup_swap_s
                    && g.quality_db > -900.0
                    && r.quality_db > -900.0
                    && g.quality_db >= r.quality_db + self.cfg.dedup_swap_db;
                if swap && self.live.iter().any(|l| l.id == id) {
                    self.end_call(id, "better copy at another site", now, false);
                } else {
                    return;
                }
            }
        }
        // A call that runs now (followed or not).
        let running = self
            .log
            .iter()
            .position(|r| r.tg == g.tg && r.group == g.group && r.active());
        if let Some(k) = running {
            let r = &mut self.log[k];
            if (r.freq_hz - g.freq_hz).abs() < 1.0 && r.slot == g.slot {
                r.last_grant_s = now;
                if g.src >= 0 {
                    r.src = g.src;
                }
                return;
            }
            let id = r.id;
            if self.live.iter().any(|l| l.id == id) {
                self.end_call(id, "moved to another channel", now, false);
            }
        }
        let d = self.access.decide(g.tg, g.src);
        // A call that was not followed: a repeat of its grant is a new chance, in the same log row.
        let window = (self.cfg.hang_s * 2.0).max(2.5);
        let revive = self
            .log
            .iter()
            .rev()
            .take_while(|r| now - r.end_s < 3600.0)
            .find(|r| {
                r.missed
                    && r.tg == g.tg
                    && r.group == g.group
                    && (r.freq_hz - g.freq_hz).abs() < 1.0
                    && r.slot == g.slot
                    && now - r.last_grant_s <= window
            })
            .map(|r| r.id);
        let id = match revive {
            Some(id) => {
                let k = self.row(id).expect("found");
                let r = &mut self.log[k];
                r.last_grant_s = now;
                r.end_s = now;
                r.priority = d.priority;
                r.record = d.record;
                if g.src >= 0 {
                    r.src = g.src;
                }
                id
            }
            None => {
                let id = self.add_record(g, &d, now);
                let k = self.row(id).expect("added");
                self.log[k].state = CallState::Ended;
                self.log[k].end_s = now;
                id
            }
        };
        if g.encrypted {
            if revive.is_none() {
                let k = self.row(id).expect("row");
                self.log[k].encrypted = true;
                self.st.encrypted += 1;
                self.miss(id, "encrypted: never followed", now);
            }
            return;
        }
        if !d.allow {
            if revive.is_none() {
                self.st.missed_denied += 1;
                self.miss(
                    id,
                    if d.reason.is_empty() {
                        "denied"
                    } else {
                        &d.reason
                    },
                    now,
                );
            }
            return;
        }
        self.start(g, &d, id, now);
    }
    fn noted_recently(&mut self, key: f64, now: f64) -> bool {
        let every = self.cfg.not_followed_log_s;
        if let Some(n) = self.noted.iter_mut().find(|n| (n.0 - key).abs() < 1.0) {
            if now - n.1 < every {
                return true;
            }
            n.1 = now;
            return false;
        }
        self.noted.push((key, now));
        if self.noted.len() > 500 {
            self.noted.remove(0);
        }
        false
    }
    pub(super) fn assign(&mut self, id: u64, dev: usize, slice: Option<usize>, now: f64) {
        self.live.push(Live {
            id,
            dev: Some(dev),
            slice,
            tune_at: now,
        });
        let name = self.dev[dev]
            .rx
            .as_ref()
            .map(|r| r.name())
            .unwrap_or_default();
        let k = self.row(id).expect("row");
        let r = &mut self.log[k];
        r.device = Some(dev);
        r.slice = slice;
        r.device_name = name;
        r.followed = true;
        r.missed = false;
        r.note.clear();
        r.end_reason.clear();
        r.state = CallState::Tuning;
        r.start_s = now;
        r.last_voice_s = now;
        r.last_grant_s = now;
        r.end_s = 0.0;
        r.wall_start = self.wall_base + now as i64;
        let start = r.clone();
        let d = &mut self.dev[dev];
        d.calls += 1;
        match slice {
            Some(s) => d.slice_calls[s] = id,
            None => {
                d.call = id;
                if self.ctl != Some(dev) {
                    d.role = Role::Voice;
                }
            }
        }
        self.st.followed += 1;
        self.emit(PoolEvent::CallStart(start));
    }
    fn start(&mut self, g: &GrantEvent, d: &AccessDecision, id: u64, now: f64) {
        let tr = TuneRequest {
            freq_hz: g.freq_hz,
            proto: g.proto,
            slot: g.slot,
            tg: g.tg,
            src: g.src,
            control: false,
            keys: g.keys.clone(),
        };
        let was_missed = |p: &Self| p.row(id).is_some_and(|k| p.log[k].missed);
        if self.live.len() >= self.cfg.max_calls {
            if !was_missed(self) {
                self.st.missed_busy += 1;
            }
            self.miss(id, "busy: call limit reached", now);
            return;
        }
        let my_rank = rank(d.priority, g.emergency);
        for attempt in 0..2 {
            // 1. A radio whose capture holds the channel: a slice, no retune.
            if self.cfg.allow_slices
                && let Some(c) = self.pick_cover(g.freq_hz)
            {
                let slice = self.dev[c].rx.as_mut().and_then(|r| r.open_slice(&tr));
                if let Some(s) = slice.filter(|&s| self.dev[c].slice_calls.get(s) == Some(&0)) {
                    self.assign(id, c, Some(s), now);
                    return;
                }
            }
            // 2. An idle voice radio, the one whose capture is nearest first.
            let mut cand: Vec<usize> = (0..self.dev.len())
                .filter(|&i| {
                    let dv = &self.dev[i];
                    Some(i) != self.ctl
                        && Self::usable(dv)
                        && dv.call == 0
                        && dv.slice_calls.iter().all(|c| *c == 0)
                })
                .collect();
            let dist = |p: &Self, i: usize| {
                (p.dev[i]
                    .rx
                    .as_ref()
                    .map_or(f64::MAX, |r| r.capture_centre_hz())
                    - g.freq_hz)
                    .abs()
            };
            cand.sort_by(|&a, &b| {
                dist(self, a)
                    .total_cmp(&dist(self, b))
                    .then(self.dev[a].calls.cmp(&self.dev[b].calls))
            });
            for i in cand {
                if self.dev[i].rx.as_mut().is_some_and(|r| r.tune(&tr)) {
                    self.assign(id, i, None, now);
                    return;
                }
            }
            // 2b. One radio alone: the control radio goes to the call and comes back at its end.
            if let Some(c) = self.may_leave_control(g.freq_hz)
                && self.dev[c].rx.as_mut().is_some_and(|r| r.tune(&tr))
            {
                self.assign(id, c, None, now);
                self.why.clear();
                self.note(format!(
                    "Left the control channel for TG {} on {}: back when the call ends",
                    g.tg,
                    mhz(g.freq_hz)
                ));
                return;
            }
            // 3. A call with a lower priority gives its radio.
            if attempt == 0
                && self.cfg.preempt
                && let Some(w) = self.weakest(d.priority, g.emergency)
            {
                let wr = &self.log[self.row(w).expect("row")];
                if rank(wr.priority, wr.emergency) > my_rank {
                    let msg = format!("TG {} takes the radio from TG {}", g.tg, wr.tg);
                    self.note(msg);
                    self.st.preempted += 1;
                    self.end_call(w, "preempted", now, false);
                    continue;
                }
            }
            break;
        }
        // No radio can take it.
        let first = !was_missed(self);
        let inside = self.dev.iter().any(|d| {
            Self::usable(d)
                && d.rx
                    .as_ref()
                    .is_some_and(|r| r.max_slices() > 0 && self.covers(r.as_ref(), g.freq_hz))
        });
        if inside && self.cfg.allow_slices {
            if first {
                self.st.missed_busy += 1;
            }
            self.miss(id, "busy: every voice slot is in use", now);
        } else if self.voice_radios() == 0 {
            let span = self
                .ctl
                .and_then(|c| self.dev[c].rx.as_ref())
                .map_or(0.0, |r| r.capture_span_hz());
            let need = (g.freq_hz - self.cc_hz).abs() + 2.0 * self.cfg.edge_guard_hz;
            let fix = if !self.cfg.leave_control {
                "add a second radio, widen the capture or turn on Retune for calls outside the capture"
            } else if !self.live.is_empty() {
                "this radio is on another call"
            } else {
                "this source cannot retune (a recording)"
            };
            let b = format!(
                "outside the capture, needs {:.1} MHz ({}, the capture is {:.1} MHz wide): {fix}",
                need / 1e6,
                mhz(g.freq_hz),
                span / 1e6
            );
            self.why = format!("Control channel only: {b}");
            if !self.noted_recently(g.freq_hz, now) {
                self.note(format!("Call on {b}"));
            }
            if first {
                self.st.missed_outside += 1;
            }
            self.miss(id, &b, now);
        } else {
            if first {
                self.st.missed_busy += 1;
            }
            self.miss(id, "busy: every voice radio is on a call", now);
        }
    }
}
