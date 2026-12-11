// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The bridge between the engine and the network services.
//!
//! The servers never touch the engine. The owner of the engine (the
//! `rustyairsdr-server` main loop, or the app's network panel) calls
//! [`Bridge::publish`] with each new snapshot and the new decodes, and runs
//! the [`Control`]s that [`Bridge::take_controls`] gives. So the engine
//! thread and the UI thread never wait for the network, and the network
//! threads never wait for the engine: they read the last published state.
//!
//! The bridge also makes the JSON answers of the remote API (C++
//! `server/server_host.cpp`), keeps the message ring behind `/events`, and
//! hands each message to the [`DecodeSink`]s (feeds, MQTT, Wireshark).

use crate::policy::{self, Event, EventRing, json_num, json_string};
use rusty_air_sdr_core::{AudioBlock, Decode, ModeId, SourceKind};
use rusty_air_sdr_engine::{Command, Snapshot, Tap, TapCtx, TapEvent, TapMask};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};

mod audio;
mod bridge_impl;

pub use audio::{decimate_max, mode_by_key, mode_number, modes_json, spectrum_bytes};
pub use bridge_impl::default_devices;
use bridge_impl::lock;

/// Most messages kept for `/events` and the WebSocket.
pub const EVENT_RING: usize = 512;
/// Most controls waiting for the engine owner; more are refused.
pub const CONTROL_QUEUE: usize = 256;
/// Highest frequency the API accepts, Hz.
pub const MAX_TUNE_HZ: f64 = 300e9;

/// A change that a network client asks for. The owner of the engine runs it.
#[derive(Debug, Clone, PartialEq)]
pub enum Control {
    /// Start; with a device index (from `/devices`), open that one first.
    Start(Option<usize>),
    Stop,
    Mode(ModeId),
    /// Put the channel on this frequency (Hz): the centre moves there and
    /// the offset goes to 0.
    Frequency(f64),
    /// Gain in dB, or None for automatic gain.
    Gain(Option<f32>),
    Volume(f32),
    Mute(bool),
    /// A receiver setting (`Snapshot::params`).
    Param {
        key: String,
        value: String,
    },
}

/// One entry of `/devices`.
#[derive(Debug, Clone, PartialEq)]
pub struct DeviceEntry {
    pub name: String,
    /// "test", "file", "rtltcp", "rtlsdr", or the `rusty-air-sdr-sdr` driver key.
    pub kind: String,
    pub source: SourceKind,
}

/// A receiver of messages (feeds, MQTT, Wireshark). `event` runs on the
/// thread that publishes: copy into an own bounded queue and return.
pub trait DecodeSink: Send + Sync {
    fn event(&self, e: &Arc<Event>, decode: &Decode);
}

struct State {
    snap: Arc<Snapshot>,
    tel_seq: u64,
    devices: Vec<DeviceEntry>,
    device: Option<usize>,
    wanted: bool,
    gain: Option<f32>,
    volume: f32,
    muted: bool,
    ring: EventRing,
    seconds: f64,
    /// False until the first publish (no engine yet).
    live: bool,
    extra_status: String,
}

/// See the module text. Cheap to share (`Arc<Bridge>`).
pub struct Bridge {
    st: Mutex<State>,
    tx: crossbeam_channel::Sender<Control>,
    rx: crossbeam_channel::Receiver<Control>,
    sinks: Mutex<Vec<Arc<dyn DecodeSink>>>,
    events: AtomicU64,
    pub audio: Arc<AudioHub>,
}

// -------------------------------------------------------------------- audio

/// Most audio listeners at one time.
pub const MAX_AUDIO_LISTENERS: usize = 4;

struct Listener {
    id: u64,
    rate: u32,
    /// Resampler phase: position in input samples of the next output sample.
    phase: f64,
    last: f32,
    ring: VecDeque<i16>,
    alive: bool,
}

/// Audio for the WebSocket listeners: mono 16-bit samples at each listener's
/// rate, at most one second kept per listener (the oldest is lost).
#[derive(Default)]
pub struct AudioHub {
    ls: Mutex<Vec<Listener>>,
    next: AtomicU64,
}

/// The tap that feeds an [`AudioHub`] (add it to the engine).
pub struct AudioTap(pub Arc<AudioHub>);

#[cfg(test)]
mod tests;
