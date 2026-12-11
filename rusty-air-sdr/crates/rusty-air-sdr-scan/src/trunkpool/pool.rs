// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for PoolConfig {
    fn default() -> Self {
        PoolConfig {
            hang_s: 2.0,
            max_setup_s: 3.0,
            setup_backoff_s: 6.0,
            ended_cooldown_s: 4.0,
            max_call_s: 1800.0,
            edge_guard_hz: 12500.0,
            cc_loss_s: 5.0,
            not_followed_log_s: 30.0,
            max_calls: 8,
            dedup_sites: true,
            dedup_swap_s: 2.5,
            dedup_swap_db: 6.0,
            system_name: "sys".into(),
            preempt: true,
            allow_slices: true,
            promote_control: true,
            leave_control: false,
        }
    }
}

impl CallRecord {
    pub fn active(&self) -> bool {
        self.state != CallState::Ended
    }
    pub fn duration_s(&self) -> f64 {
        (if self.state == CallState::Ended {
            self.end_s
        } else {
            self.last_voice_s
        }) - self.start_s
    }
}

pub(super) fn mhz(hz: f64) -> String {
    format!("{:.4} MHz", hz / 1e6)
}

impl Default for TrunkPool {
    fn default() -> Self {
        TrunkPool::new(PoolConfig::default())
    }
}

pub(super) fn rank(priority: i32, emergency: bool) -> i32 {
    if emergency {
        0
    } else if priority <= 0 {
        11
    } else {
        priority
    }
}

impl TrunkPool {
    pub fn new(cfg: PoolConfig) -> Self {
        TrunkPool {
            cfg,
            plan: ChannelPlan::default(),
            access: AccessList::default(),
            dev: Vec::new(),
            log: Vec::new(),
            live: Vec::new(),
            ctl: None,
            cc_hz: 0.0,
            last_cc: 0.0,
            cc_seen: false,
            next: 1,
            st: PoolStats::default(),
            retune_sum: 0.0,
            ended: Vec::new(),
            block: Vec::new(),
            noted: Vec::new(),
            why: String::new(),
            last_now: 0.0,
            messages: Vec::new(),
            events: Vec::new(),
            events_dropped: 0,
            wall_base: 0,
        }
    }
    pub fn config(&self) -> &PoolConfig {
        &self.cfg
    }
    pub fn set_config(&mut self, c: PoolConfig) {
        self.cfg = c;
    }
    pub fn stats(&self) -> &PoolStats {
        &self.st
    }
    pub fn calls(&self) -> &[CallRecord] {
        &self.log
    }
    pub fn take_events(&mut self) -> Vec<PoolEvent> {
        std::mem::take(&mut self.events)
    }
    pub(super) fn emit(&mut self, e: PoolEvent) {
        if self.events.len() >= MAX_EVENTS {
            self.events_dropped += 1;
        } else {
            self.events.push(e);
        }
    }
    pub(super) fn note(&mut self, s: String) {
        self.messages.push(s);
        if self.messages.len() > MAX_MESSAGES {
            let n = self.messages.len() - MAX_MESSAGES;
            self.messages.drain(..n);
        }
    }
    // -------------------------------------------------------------------------------------------- devices

    /// Adds a radio. The first radio that can decode a control channel is
    /// the control radio, unless [`TrunkPool::set_control`] says otherwise.
    pub fn add_device(&mut self, rx: Box<dyn VoiceReceiver>) -> usize {
        let slices = rx.max_slices();
        let present = rx.present();
        let can = rx.can_control();
        self.dev.push(Dev {
            rx: Some(rx),
            enabled: true,
            was_present: present,
            role: Role::Idle,
            call: 0,
            slice_calls: vec![0; slices],
            calls: 0,
        });
        let i = self.dev.len() - 1;
        if self.ctl.is_none() && can && present {
            self.ctl = Some(i);
            self.dev[i].role = Role::Control;
        }
        i
    }
    /// A radio was closed. A call on it ends as "device lost".
    pub fn remove_device(&mut self, i: usize) {
        if self.dev.get(i).is_none_or(|d| d.rx.is_none()) {
            return;
        }
        let now = self.last_now;
        self.device_lost(i, now);
        let d = &mut self.dev[i];
        d.rx = None;
        d.role = Role::Off;
        d.enabled = false;
        if self.ctl == Some(i) {
            self.ctl = None;
            self.promote(now);
        }
    }
    pub fn device_mut(&mut self, i: usize) -> Option<&mut (dyn VoiceReceiver + 'static)> {
        self.dev.get_mut(i).and_then(|d| d.rx.as_deref_mut())
    }
    pub fn set_control(&mut self, i: usize) -> bool {
        let ok = self
            .dev
            .get(i)
            .and_then(|d| d.rx.as_ref())
            .is_some_and(|r| r.can_control() && r.present());
        if !ok {
            return false;
        }
        if self.ctl == Some(i) {
            return true;
        }
        if self.live.iter().any(|l| l.dev == Some(i)) {
            return false;
        }
        if let Some(c) = self.ctl {
            self.dev[c].role = Role::Idle;
        }
        self.ctl = Some(i);
        self.dev[i].role = Role::Control;
        self.dev[i].enabled = true;
        true
    }
    pub fn set_enabled(&mut self, i: usize, on: bool) {
        if self.dev.get(i).is_none_or(|d| d.rx.is_none()) {
            return;
        }
        self.dev[i].enabled = on;
        if !on && self.ctl != Some(i) {
            let ids: Vec<u64> = self
                .live
                .iter()
                .filter(|l| l.dev == Some(i))
                .map(|l| l.id)
                .collect();
            for id in ids {
                self.end_call(id, "radio switched off", self.last_now, false);
            }
            self.dev[i].role = Role::Off;
        } else if on && self.dev[i].role == Role::Off {
            self.dev[i].role = Role::Idle;
        }
    }
    pub fn control_device(&self) -> Option<usize> {
        self.ctl
    }
    pub fn device_count(&self) -> usize {
        self.dev.len()
    }
    pub fn device(&self, i: usize) -> DeviceInfo {
        let mut o = DeviceInfo {
            index: i,
            tg: -1,
            ..Default::default()
        };
        let Some(d) = self.dev.get(i) else { return o };
        o.name = d.rx.as_ref().map_or("(removed)".into(), |r| r.name());
        o.role = d.role;
        o.present = d.rx.as_ref().is_some_and(|r| r.present());
        o.enabled = d.enabled;
        o.rx = d.rx.as_ref().map_or(RxState::Idle, |r| r.state());
        o.calls = d.calls;
        o.call = d.call;
        if self.ctl == Some(i) {
            o.freq_hz = self.cc_hz;
        }
        o.slices = self
            .live
            .iter()
            .filter(|l| l.dev == Some(i) && l.slice.is_some())
            .count();
        let show = if d.call != 0 {
            d.call
        } else {
            d.slice_calls.iter().copied().find(|c| *c != 0).unwrap_or(0)
        };
        if let Some(r) = self.log.iter().find(|r| show != 0 && r.id == show) {
            o.tg = r.tg;
            o.freq_hz = r.freq_hz;
            o.call = r.id;
        }
        o
    }
    pub fn devices(&self) -> Vec<DeviceInfo> {
        (0..self.dev.len()).map(|i| self.device(i)).collect()
    }
    pub(super) fn usable(d: &Dev) -> bool {
        d.enabled
            && d.role != Role::Lost
            && d.role != Role::Off
            && d.rx.as_ref().is_some_and(|r| r.present())
    }
    /// Sets the control radio (the hint, else the present one, else the
    /// first that can), and makes all other present radios voice radios.
    pub fn auto_assign(&mut self, hint: Option<usize>) {
        let can = |d: &Dev| {
            d.rx.as_ref()
                .is_some_and(|r| r.can_control() && r.present())
        };
        let mut c = hint.filter(|&h| self.dev.get(h).is_some_and(can));
        if c.is_none() {
            c = self
                .ctl
                .filter(|&h| self.dev[h].rx.as_ref().is_some_and(|r| r.present()));
        }
        if c.is_none() {
            c = self.dev.iter().position(can);
        }
        self.ctl = c;
        let mut voice = 0;
        for (i, d) in self.dev.iter_mut().enumerate() {
            let Some(rx) = d.rx.as_ref() else { continue };
            d.enabled = true;
            if Some(i) == c {
                d.role = Role::Control;
            } else if !rx.present() {
                d.role = Role::Lost;
            } else {
                if d.call == 0 {
                    d.role = Role::Idle;
                }
                voice += 1;
            }
        }
        let msg = match c {
            None => "Auto-assign: no radio can take the control channel".to_string(),
            Some(c) => format!(
                "Auto-assign: {} on the control channel, {voice} voice radio{}",
                self.dev[c]
                    .rx
                    .as_ref()
                    .map(|r| r.name())
                    .unwrap_or_default(),
                if voice == 1 { "" } else { "s" }
            ),
        };
        self.note(msg);
    }
    // -------------------------------------------------------------------------------------------- control channel

    pub fn set_control_channel(&mut self, hz: f64) {
        self.cc_hz = hz;
    }
    pub fn control_channel_hz(&self) -> f64 {
        self.cc_hz
    }
    pub fn on_control_seen(&mut self, now: f64) {
        self.last_cc = now;
        self.cc_seen = true;
    }
    pub fn control_lost(&self, now: f64) -> bool {
        self.cc_seen && !self.control_away() && now - self.last_cc > self.cfg.cc_loss_s
    }
    /// The control radio left the control channel for a call
    /// ([`PoolConfig::leave_control`]).
    pub fn control_away(&self) -> bool {
        self.ctl.is_some_and(|c| self.dev[c].call != 0)
    }
    /// The control radio may leave the control channel for a call on `hz`:
    /// it is the only radio, it follows nothing now, and `hz` is outside its capture.
    pub(super) fn may_leave_control(&self, hz: f64) -> Option<usize> {
        let c = self.ctl?;
        let d = &self.dev[c];
        (self.cfg.leave_control
            && self.voice_radios() == 0
            && self.live.is_empty()
            && Self::usable(d)
            && d.call == 0
            && d.slice_calls.iter().all(|c| *c == 0)
            && !self.covers(d.rx.as_deref()?, hz))
        .then_some(c)
    }
    // -------------------------------------------------------------------------------------------- helpers

    pub(super) fn covers(&self, r: &dyn VoiceReceiver, hz: f64) -> bool {
        let span = r.capture_span_hz();
        span > 0.0 && (hz - r.capture_centre_hz()).abs() <= span / 2.0 - self.cfg.edge_guard_hz
    }
    pub(super) fn pick_cover(&self, hz: f64) -> Option<usize> {
        let mut best = None;
        let mut best_free = 0;
        for (i, d) in self.dev.iter().enumerate() {
            if !Self::usable(d) || !self.covers(d.rx.as_deref().expect("usable"), hz) {
                continue;
            }
            let free = d.slice_calls.iter().filter(|c| **c == 0).count();
            if free == 0 {
                continue;
            }
            if free > best_free || (free == best_free && self.ctl == Some(i)) {
                best = Some(i);
                best_free = free;
            }
        }
        best
    }
    pub(super) fn row(&self, id: u64) -> Option<usize> {
        self.log.iter().position(|r| r.id == id)
    }
    /// The followed call that can be taken first (the lowest rank).
    pub(super) fn weakest(&self, priority: i32, emergency: bool) -> Option<u64> {
        let mine = rank(priority, emergency);
        let mut worst = None;
        let mut worst_rank = mine;
        let mut worst_start = 0.0;
        for l in &self.live {
            let Some(r) = self.row(l.id).map(|k| &self.log[k]) else {
                continue;
            };
            if !r.followed {
                continue;
            }
            let rr = rank(r.priority, r.emergency);
            if rr > worst_rank || (rr == worst_rank && rr > mine && r.start_s < worst_start) {
                worst = Some(l.id);
                worst_rank = rr;
                worst_start = r.start_s;
            }
        }
        worst
    }
}
