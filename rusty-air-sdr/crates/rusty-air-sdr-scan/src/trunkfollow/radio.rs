// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The radio of this program as a pool radio. Its main receiver stays on
//! the control channel; one voice call at a time is decoded as the second
//! mode (`Command::SetSecondMode`) on the same capture, so a call outside
//! the captured band cannot be followed with this radio alone (the pool
//! says so). More radios come from the radio pool of the Scan menu.

use super::voice_mode;
use crate::trunkpool::{RxState, TuneRequest, VoiceReceiver};
use rusty_air_sdr_core::ModeId;
use rusty_air_sdr_engine::{Command, SecondSpec, Snapshot};
use std::sync::{Arc, Mutex, MutexGuard};

/// What the radio knows of the engine, and the commands it asks for.
#[derive(Debug, Default)]
pub struct SliceView {
    pub running: bool,
    pub centre_hz: f64,
    pub span_hz: f64,
    /// The second mode runs on the capture now.
    pub second_active: bool,
    /// Its receiver hears the channel (locked, or a clear signal).
    pub second_hearing: bool,
    /// The slice is open (the second mode was asked for).
    pub open: bool,
    pub commands: Vec<Command>,
}

fn lock(v: &Mutex<SliceView>) -> MutexGuard<'_, SliceView> {
    v.lock().unwrap_or_else(|e| e.into_inner())
}

/// Copy what the pool needs from the snapshot.
pub(super) fn update_view(v: &Mutex<SliceView>, s: &Snapshot) {
    let mut v = lock(v);
    v.running = s.running;
    v.centre_hz = s.center;
    v.span_hz = s.sample_rate;
    v.second_active = s.second.active;
    v.second_hearing = s.second.active
        && (s.second.status.locked || s.second.status.snr_db.is_some_and(|x| x >= 6.0));
}

pub(super) fn take_commands(v: &Mutex<SliceView>) -> Vec<Command> {
    std::mem::take(&mut lock(v).commands)
}

/// The radio of this program (see the module text).
pub struct SliceRadio {
    name: String,
    v: Arc<Mutex<SliceView>>,
}

impl SliceRadio {
    pub fn new(name: &str, v: Arc<Mutex<SliceView>>) -> Self {
        SliceRadio {
            name: name.into(),
            v,
        }
    }
}

impl VoiceReceiver for SliceRadio {
    fn name(&self) -> String {
        self.name.clone()
    }
    fn present(&self) -> bool {
        lock(&self.v).running
    }
    fn capture_centre_hz(&self) -> f64 {
        lock(&self.v).centre_hz
    }
    fn capture_span_hz(&self) -> f64 {
        lock(&self.v).span_hz
    }
    fn max_slices(&self) -> usize {
        1
    }
    /// The main receiver stays on the control channel: a voice retune is
    /// refused; the control channel is where it is already.
    fn tune(&mut self, r: &TuneRequest) -> bool {
        r.control
    }
    fn state(&self) -> RxState {
        if lock(&self.v).running {
            RxState::Locked
        } else {
            RxState::Idle
        }
    }
    fn hearing_voice(&self) -> bool {
        false
    }
    fn release(&mut self) {}
    fn open_slice(&mut self, r: &TuneRequest) -> Option<usize> {
        let mut v = lock(&self.v);
        if v.open {
            return None;
        }
        v.open = true;
        v.commands.push(Command::SetSecondMode(Some(SecondSpec {
            mode: ModeId(voice_mode(r.proto)),
            freq: r.freq_hz,
            audio: true,
        })));
        if !r.keys.is_empty() {
            v.commands.push(Command::SetSecondParams(r.keys.clone()));
        }
        Some(0)
    }
    fn close_slice(&mut self, _slice: usize) {
        let mut v = lock(&self.v);
        if v.open {
            v.open = false;
            v.commands.push(Command::SetSecondMode(None));
        }
    }
    fn slice_hearing(&self, _slice: usize) -> bool {
        lock(&self.v).second_hearing
    }
}
