// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The radio pool of the scan (port of C++ `scan/radio_pool.h`,
//! `radio_pool.cpp` and `app/scan/radios_vm.h`): with more than one
//! radio, the fastest sweeper scans and the other radios listen to or
//! decode what it catches. Pure logic: the host moves the radios.
//!
//! Roles: Scan, Listen, Decode, Off. With Auto roles (the default) the
//! radio with the lowest hop latency (then the widest band, then the lowest
//! id) scans; the others take Listen, Decode, Listen ... in turn. A radio
//! that works on a catch keeps its role until it is released. When the
//! user picks a role, Auto roles go off.
//!
//! A catch goes to a free radio of the right role that covers its
//! frequency (a data mode prefers a Decode radio, voice a Listen radio).
//! When there is none, a free scanner parks on it (the one-radio way);
//! else it waits in a queue (priority first, then the oldest).

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum RadioRole {
    Scan,
    #[default]
    Listen,
    Decode,
    Off,
}

impl RadioRole {
    pub const ALL: [RadioRole; 4] = [RadioRole::Scan, RadioRole::Listen, RadioRole::Decode, RadioRole::Off];
    pub fn name(self) -> &'static str {
        match self {
            RadioRole::Scan => "Scan",
            RadioRole::Listen => "Listen",
            RadioRole::Decode => "Decode",
            RadioRole::Off => "Off",
        }
    }
}

/// What the pool plans with.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RadioCaps {
    /// Usable band at one time, Hz.
    pub bandwidth_hz: f64,
    /// Time to retune, ms.
    pub hop_latency_ms: f64,
    /// Tunable range, Hz.
    pub lo_hz: f64,
    pub hi_hz: f64,
}

/// What the scanner found and wants someone to listen to.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Catch {
    pub freq_hz: f64,
    pub mode: String,
    pub bandwidth_hz: f64,
    /// Data modes prefer a Decode radio.
    pub data_mode: bool,
    /// Higher goes first when several catches wait.
    pub priority: i32,
    /// Time of the catch; the earlier goes first within one priority.
    pub at_ms: i64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Radio {
    pub id: u64,
    pub caps: RadioCaps,
    pub role: RadioRole,
    /// False: the user switched it off (role Off).
    pub enabled: bool,
    pub busy: bool,
    pub task: Option<Catch>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dispatch {
    /// A listener or decoder took it.
    Assigned(u64),
    /// No one else could: the scanner stops on it.
    Parked(u64),
    Queued,
    /// No radio covers the frequency.
    Skipped,
}

/// See the module text.
#[derive(Debug, Clone)]
pub struct RadioPool {
    radios: Vec<Radio>,
    auto_roles: bool,
    /// Sorted: priority down, then time up.
    queue: Vec<Catch>,
}

impl Default for RadioPool {
    fn default() -> Self {
        RadioPool { radios: Vec::new(), auto_roles: true, queue: Vec::new() }
    }
}

impl RadioPool {
    pub fn radios(&self) -> &[Radio] {
        &self.radios
    }
    pub fn find(&self, id: u64) -> Option<&Radio> {
        self.radios.iter().find(|r| r.id == id)
    }
    pub fn auto_roles(&self) -> bool {
        self.auto_roles
    }
    pub fn queued(&self) -> usize {
        self.queue.len()
    }
    /// The scanning radio (None: no radio is on).
    pub fn scanner_id(&self) -> Option<u64> {
        self.radios.iter().find(|r| r.role == RadioRole::Scan).map(|r| r.id)
    }
    pub fn scanner_parked(&self) -> bool {
        self.radios.iter().any(|r| r.role == RadioRole::Scan && r.task.is_some())
    }

    fn covers(r: &Radio, c: &Catch) -> bool {
        let half = c.bandwidth_hz / 2.0;
        r.enabled && c.freq_hz - half >= r.caps.lo_hz && c.freq_hz + half <= r.caps.hi_hz
    }

    /// Add a radio; the roles are computed again and waiting catches go out.
    pub fn add_radio(&mut self, id: u64, caps: RadioCaps) {
        if self.find(id).is_some() {
            return;
        }
        self.radios.push(Radio { id, caps, role: RadioRole::Listen, enabled: true, busy: false, task: None });
        self.recompute();
        self.drain();
    }

    /// A radio went away: its task waits again. False when not known.
    pub fn remove_radio(&mut self, id: u64) -> bool {
        let Some(i) = self.radios.iter().position(|r| r.id == id) else { return false };
        let r = self.radios.remove(i);
        if let Some(t) = r.task {
            self.enqueue(t);
        }
        self.recompute();
        self.drain();
        true
    }

    pub fn set_enabled(&mut self, id: u64, on: bool) {
        let mut back = None;
        if let Some(r) = self.radios.iter_mut().find(|r| r.id == id) {
            r.enabled = on;
            if on && r.role == RadioRole::Off {
                r.role = RadioRole::Listen;
            }
            if !on {
                r.role = RadioRole::Off;
                r.busy = false;
                back = r.task.take();
            }
        }
        if let Some(t) = back {
            self.enqueue(t);
        }
        self.recompute();
        self.drain();
    }

    pub fn set_auto_roles(&mut self, on: bool) {
        self.auto_roles = on;
        self.recompute();
        self.drain();
    }

    /// The user picks a role: Auto roles go off. Scan moves the old
    /// scanner to Listen; Off switches the radio off.
    pub fn set_role(&mut self, id: u64, role: RadioRole) {
        if self.find(id).is_none() {
            return;
        }
        self.auto_roles = false;
        if role == RadioRole::Off {
            self.set_enabled(id, false);
            return;
        }
        for r in &mut self.radios {
            if r.id == id {
                r.enabled = true;
                r.role = role;
            } else if role == RadioRole::Scan && r.role == RadioRole::Scan {
                r.role = RadioRole::Listen;
            }
        }
        self.drain();
    }

    /// A new catch of the scanner.
    pub fn on_catch(&mut self, c: Catch) -> Dispatch {
        if !self.radios.iter().any(|r| Self::covers(r, &c)) {
            return Dispatch::Skipped;
        }
        if self.queue.is_empty() {
            if let Some(i) = self.pick_free(&c) {
                let id = self.radios[i].id;
                self.start(i, c);
                return Dispatch::Assigned(id);
            }
            if let Some(i) = self.free_scanner(&c) {
                let id = self.radios[i].id;
                self.start(i, c);
                return Dispatch::Parked(id);
            }
        }
        self.enqueue(c);
        Dispatch::Queued
    }

    /// The listener or decoder is done (or the parked scanner may go on).
    pub fn release(&mut self, id: u64) {
        if let Some(r) = self.radios.iter_mut().find(|r| r.id == id) {
            r.busy = false;
            r.task = None;
        }
        self.recompute();
        self.drain();
    }

    fn start(&mut self, i: usize, c: Catch) {
        let r = &mut self.radios[i];
        r.busy = true;
        r.task = Some(c);
    }

    fn pick_free(&self, c: &Catch) -> Option<usize> {
        let order = if c.data_mode { [RadioRole::Decode, RadioRole::Listen] } else { [RadioRole::Listen, RadioRole::Decode] };
        order.iter().find_map(|want| self.radios.iter().position(|r| r.role == *want && !r.busy && Self::covers(r, c)))
    }

    fn free_scanner(&self, c: &Catch) -> Option<usize> {
        self.radios.iter().position(|r| r.role == RadioRole::Scan && !r.busy && Self::covers(r, c))
    }

    fn enqueue(&mut self, c: Catch) {
        let at = self.queue.iter().position(|q| q.priority < c.priority || (q.priority == c.priority && q.at_ms > c.at_ms)).unwrap_or(self.queue.len());
        self.queue.insert(at, c);
    }

    fn drain(&mut self) {
        let mut i = 0;
        while i < self.queue.len() {
            let c = &self.queue[i];
            match self.pick_free(c).or_else(|| self.free_scanner(c)) {
                Some(r) => {
                    let c = self.queue.remove(i);
                    self.start(r, c);
                }
                None => i += 1,
            }
        }
    }

    fn recompute(&mut self) {
        for r in &mut self.radios {
            if !r.enabled {
                r.role = RadioRole::Off;
            }
        }
        if !self.auto_roles {
            return;
        }
        let en: Vec<usize> = (0..self.radios.len()).filter(|&i| self.radios[i].enabled).collect();
        // a parked scanner stays the scanner
        let mut scan = en.iter().copied().find(|&i| self.radios[i].task.is_some() && self.radios[i].role == RadioRole::Scan);
        if scan.is_none() {
            for &i in &en {
                let r = &self.radios[i];
                if r.task.is_some() {
                    continue; // a radio with a listen task is not pulled away
                }
                let better = match scan {
                    None => true,
                    Some(s) => {
                        let s = &self.radios[s];
                        let (a, b) = (&r.caps, &s.caps);
                        a.hop_latency_ms < b.hop_latency_ms
                            || (a.hop_latency_ms == b.hop_latency_ms
                                && (a.bandwidth_hz > b.bandwidth_hz || (a.bandwidth_hz == b.bandwidth_hz && r.id < s.id)))
                    }
                };
                if better {
                    scan = Some(i);
                }
            }
        }
        let mut n = 0;
        for &i in &en {
            let r = &mut self.radios[i];
            if Some(i) == scan {
                r.role = RadioRole::Scan;
                continue;
            }
            if r.task.is_some() {
                if r.role == RadioRole::Scan {
                    r.role = RadioRole::Listen;
                }
                continue;
            }
            r.role = if n % 2 == 0 { RadioRole::Listen } else { RadioRole::Decode };
            n += 1;
        }
    }
}

#[cfg(test)]
#[path = "radiopool_tests.rs"]
mod tests;
