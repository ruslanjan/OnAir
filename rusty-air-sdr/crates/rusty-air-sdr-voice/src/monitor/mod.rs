// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The voice monitor of the digital voice modes (port of the C++
//! `voice/voice_monitor`): DMR, P25, NXDN, dPMR, D-STAR, Yaesu System
//! Fusion, TETRA, M17. One per mode. For each voice frame the caller asks
//! [`Monitor::offer`] whether the call may be played, then hands the played
//! sound to [`Monitor::audio`] for the recording. The monitor keeps the calls
//! heard (active and history), plays one call at a time per mode, and
//! applies the user's rules: allow list, mute list, priority list, hold on
//! one talkgroup, a squelch on the frame error rate, and the recording of
//! each played call to a WAV file with a JSON file of its details.
//!
//! Encrypted calls are never played or recorded: they are listed, nothing
//! more. Every method may be called from any thread (one mutex). The file
//! work happens under that mutex, so call the monitor from a worker thread,
//! never from the engine thread (see [`crate::tap::VoiceMonitorTap`]).

use rusty_air_sdr_audio::timefmt::{Utc, unix_now};
use rusty_air_sdr_audio::wav::WavWriter;
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::Instant;

mod calls;
mod hold;
mod offer;

use calls::{all_digits, carrier_slot, parse_u32, safe, stream_key};
use hold::{apply, label_of, src_label_of};
pub use hold::{import_labels, merge_labels};

/// What the monitor answered for a voice frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Verdict {
    /// Played (and recorded when recording is on).
    Play,
    /// Another call of this mode is being played.
    #[default]
    Busy,
    /// A priority call is being played.
    LowerPriority,
    Muted,
    /// Not on the allow list.
    Filtered,
    /// The monitor holds another talkgroup.
    NotHeld,
    /// The frame error rate is above the squelch.
    Squelched,
    Encrypted,
    /// The voice codec plug-in is not installed.
    NoCodec,
}

/// One voice frame's call, as the receiver knows it.
#[derive(Debug, Clone, PartialEq)]
pub struct CallInfo {
    /// Radio IDs (0: not known).
    pub src: u32,
    pub dst: u32,
    /// `dst` is a talkgroup.
    pub group: bool,
    /// Timeslot or channel on the carrier (0: none).
    pub slot: i32,
    /// The carrier (0: the tuned one).
    pub carrier_hz: f64,
    pub encrypted: bool,
    pub codec_missing: bool,
    pub emergency: bool,
    /// Bit error rate of the frame 0..1 (-1: not known).
    pub error_rate: f32,
    /// Callsigns or names when the mode has no numeric IDs.
    pub src_text: String,
    pub dst_text: String,
    /// Talker alias.
    pub alias: String,
    /// The channel's access code as shown: "CC 1", "NAC 293".
    pub access: String,
}

/// A list of IDs as the user types it: numbers, ranges "100-199",
/// callsigns, "LY*" prefixes, separated by commas, spaces or new lines.
/// "TG" before a number is ignored.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct IdList {
    ranges: Vec<(u32, u32)>,
    /// Upper case; a trailing '*' is a prefix.
    texts: Vec<String>,
}

/// The user's settings of one mode's monitor.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct MonitorSettings {
    /// The mode's volume 0..1.
    pub volume: f32,
    /// Frames with a bit error rate above this many percent are not played (0: off).
    pub squelch_pct: f32,
    /// Output device ("" the system default).
    pub device: String,
    /// Record each played call.
    pub record: bool,
    /// "" the default folder.
    pub record_dir: String,
    /// Play only the calls on the allow list.
    pub allow_only: bool,
    pub allow: String,
    pub mute: String,
    pub priority: String,
    /// Only this talkgroup is played.
    pub hold: String,
    /// "91=Worldwide" per line; "RID 3120123=LY1ABC Jonas" names a source radio.
    pub labels: String,
    /// A hold lets go after this long without a call on it (0: never).
    pub hold_sec: f64,
    /// A call is over after this long without a frame.
    pub hang_sec: f64,
}

/// A call as listed.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CallEntry {
    pub id: u64,
    /// The last frame's (what is known stays known).
    pub info: CallInfo,
    /// carrier | slot | target
    pub key: String,
    /// Monitor clock, seconds.
    pub first_sec: f64,
    pub last_sec: f64,
    /// Unix time.
    pub wall_start: i64,
    pub wall_end: i64,
    pub verdict: Verdict,
    pub frames: u64,
    pub played: u64,
    /// Smoothed bit error rate (-1: not known).
    pub error_rate: f32,
    pub active: bool,
    pub priority: bool,
    /// The label of the target.
    pub label: String,
    /// The name of the source radio.
    pub src_label: String,
    /// The recording (empty: none).
    pub file: PathBuf,
}

/// One heard radio, summed over the calls.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Heard {
    /// "id:3120123" or "txt:LY1ABC"
    pub key: String,
    pub last: CallInfo,
    pub name: String,
    pub calls: u32,
    /// Airtime.
    pub seconds: f64,
    pub last_wall: i64,
    pub error_rate: f32,
    pub emergency: bool,
}

struct Rec {
    w: Option<WavWriter>,
    path: PathBuf,
    rate: u32,
}

struct Live {
    e: CallEntry,
    rec: Option<Rec>,
}

struct Inner {
    set: MonitorSettings,
    allow: IdList,
    mute: IdList,
    prio: IdList,
    hold: IdList,
    hold_last: f64,
    label_num: HashMap<u32, String>,
    label_src: HashMap<u32, String>,
    label_text: HashMap<String, String>,
    generation: u64,
    next_id: u64,
    live: BTreeMap<String, Live>,
    hist: VecDeque<CallEntry>,
    cur: String,
    cur_last: f64,
    cur_prio: bool,
    last_verdict: HashMap<Verdict, f64>,
}

type Clock = Box<dyn Fn() -> f64 + Send>;
type Wall = Box<dyn Fn() -> i64 + Send>;

/// The monitor of one mode.
pub struct Monitor {
    mode: String,
    default_dir: PathBuf,
    inner: Mutex<Inner>,
    clock: Mutex<(Option<Clock>, Option<Wall>)>,
    t0: Instant,
}

/// The kind of name list to import.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ListKind {
    /// Decide by the header (RADIO_ID / CALLSIGN: radios).
    Auto,
    Talkgroups,
    Radios,
}

#[cfg(test)]
mod tests;
