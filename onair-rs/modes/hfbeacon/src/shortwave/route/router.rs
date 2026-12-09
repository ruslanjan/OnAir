// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plan {
    pub id: Dec,
    pub active: bool,
    pub dial_offset_hz: f64,
    pub mirror: bool,
    pub pitch_hz: f64,
    pub opts: Opts,
}

#[derive(Debug, Clone)]
pub struct Router {
    pub(super) on: [bool; DEC_COUNT],
    pub(super) opts: [Opts; DEC_COUNT],
    pub(super) ch: f64,
    pub(super) last: Option<Dec>,
    pub(super) detected: Option<Dec>,
    pub(super) conf: f32,
    pub(super) rev: u64,
    pub(super) moves: u64,
}

impl Default for Router {
    fn default() -> Self {
        Router {
            on: [false; DEC_COUNT],
            opts: [Opts::default(); DEC_COUNT],
            ch: 0.0,
            last: None,
            detected: None,
            conf: 0.0,
            rev: 1,
            moves: 1,
        }
    }
}

impl Router {
    pub fn start(&mut self, d: Dec) -> bool {
        if self.on[d as usize] {
            return false;
        }
        self.on[d as usize] = true;
        self.last = Some(d);
        self.rev += 1;
        self.moves += 1;
        true
    }
    pub fn stop(&mut self, d: Dec) -> bool {
        if !self.on[d as usize] {
            return false;
        }
        self.on[d as usize] = false;
        self.rev += 1;
        self.moves += 1;
        if self.last == Some(d) {
            // the newest still running decoder becomes the one the listening follows (the last in table order)
            self.last = all().filter(|&x| self.on[x as usize]).last();
        }
        true
    }
    pub fn toggle(&mut self, d: Dec) -> bool {
        if self.active(d) {
            self.stop(d);
            false
        } else {
            self.start(d);
            true
        }
    }
    pub fn stop_all(&mut self) {
        let any = self.on.iter().any(|&b| b);
        self.on = [false; DEC_COUNT];
        self.last = None;
        if any {
            self.rev += 1;
            self.moves += 1;
        }
    }
    pub fn active(&self, d: Dec) -> bool {
        self.on[d as usize]
    }
    pub fn count(&self) -> usize {
        self.on.iter().filter(|&&b| b).count()
    }
    /// In table order.
    pub fn running(&self) -> Vec<Dec> {
        all().filter(|&d| self.on[d as usize]).collect()
    }
    /// The channel being listened to, as an offset from the input's 0 Hz. A retune is this call.
    pub fn set_channel(&mut self, hz: f64) {
        if hz == self.ch || !hz.is_finite() {
            return;
        }
        self.ch = hz;
        self.moves += 1;
    }
    pub fn channel(&self) -> f64 {
        self.ch
    }
    pub fn set_opts(&mut self, d: Dec, o: Opts) {
        if o == self.opts[d as usize] {
            return;
        }
        self.opts[d as usize] = o;
        self.rev += 1;
        self.moves += 1;
    }
    pub fn opts(&self, d: Dec) -> Opts {
        self.opts[d as usize]
    }
    pub fn effective_sideband(&self, d: Dec) -> i32 {
        match self.opts[d as usize].sideband {
            s if s < 0 => -1,
            s if s > 0 => 1,
            _ => info(d).sideband,
        }
    }
    pub fn effective_pitch(&self, d: Dec) -> f64 {
        let p = self.opts[d as usize].pitch_hz;
        if p >= 0.0 { p } else { info(d).pitch_hz }
    }
    pub fn plan(&self, d: Dec) -> Plan {
        let pitch = self.effective_pitch(d);
        let mirror = self.effective_sideband(d) < 0;
        Plan {
            id: d,
            active: self.on[d as usize],
            dial_offset_hz: (if mirror { -self.ch } else { self.ch }) - pitch,
            mirror,
            pitch_hz: pitch,
            opts: self.opts[d as usize],
        }
    }
    pub fn plans(&self) -> Vec<Plan> {
        self.running().into_iter().map(|d| self.plan(d)).collect()
    }
    /// The listening audio follows the newest decoder: for an upper (lower) sideband demodulator the channel goes
    /// pitch below (above) the signal, so the signal is heard at the pitch. 0 with no decoder or no sideband demod.
    pub fn audio_shift_hz(&self, usb: bool, lsb: bool) -> f64 {
        let Some(d) = self.last else { return 0.0 };
        if !usb && !lsb {
            return 0.0;
        }
        let p = self.effective_pitch(d);
        if usb { -p } else { p }
    }
    pub fn wanted_sideband(&self) -> i32 {
        self.last.map(|d| self.effective_sideband(d)).unwrap_or(0)
    }
    pub fn set_detected(&mut self, d: Option<Dec>, conf: f32) {
        self.detected = d;
        self.conf = if d.is_some() { conf } else { 0.0 };
    }
    pub fn detected(&self) -> Option<Dec> {
        self.detected
    }
    pub fn detected_confidence(&self) -> f32 {
        self.conf
    }
    pub fn revision(&self) -> u64 {
        self.rev
    }
    pub fn moves(&self) -> u64 {
        self.moves
    }
}

/// The new characters of a decoder's text since the last time (the window of kept text slides).
pub fn text_delta(prev: &str, cur: &str) -> String {
    if let Some(rest) = cur.strip_prefix(prev) {
        return rest.to_string();
    }
    if prev.is_empty() {
        return cur.to_string();
    }
    let max_k = prev.len().min(cur.len());
    let mut k = max_k;
    while k >= 8 {
        if prev.is_char_boundary(prev.len() - k)
            && cur.is_char_boundary(k)
            && prev.as_bytes()[prev.len() - k..] == cur.as_bytes()[..k]
        {
            return cur[k..].to_string();
        }
        k -= 1;
    }
    if cur == prev {
        String::new()
    } else {
        cur.to_string()
    }
}
