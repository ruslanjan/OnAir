// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The bank of wideband receivers: N channels, each with a receiver of any
//! mode from `rusty_air_sdr_modes::registry`, fed from one span. The bank runs on
//! the worker thread (see [`crate::Wide`]); it is plain code, so the tests
//! drive it directly.
//!
//! ```text
//! span block -> polyphase bank (bins) -> per channel: mixer + resampler -> receiver
//!            \-> (wide channels)       direct: mixer + resampler       -/
//! receiver output -> decodes (tagged with the channel) -> DecodeOut (the engine's DecodeInjector)
//! ```
//!
//! This replaces the C++ secondary receiver (engine_secondary.cpp), the
//! multi-VFO bank (vfo.cpp), the whole-span banks (wide_modes.cpp,
//! wide_bank.h) and the multi-channel TV slots (multitv.cpp): in the port
//! each of them is a channel with a receiver from the registry.

use crate::channel::{ChannelPath, Source};
use crate::pfb::{Pfb, bins_for};
use rusty_air_sdr_core::{
    Complex32, Decode, Hz, ImageOut, ModeId, ModeInfo, Receiver, RetuneRequest, RxOutput, RxStatus,
    Station, TableOut,
};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;
use std::time::{Instant, SystemTime};

mod output;
mod process;
mod spec;

use output::take_output;
pub use output::{need_bw, usable_span};
use spec::yes;

/// Most channels in one bank.
pub const MAX_CHANNELS: usize = 64;
/// The usable part of the span: a channel must lie within +- this fraction
/// of the rate around the centre (C++ `placedInCapture`).
pub const USABLE_FRAC: f64 = 0.45;
/// Most bytes of running text kept per channel.
pub const MAX_TEXT: usize = 8 * 1024;
/// Most tables kept per channel.
pub const MAX_TABLES: usize = 8;
/// Most recent decodes kept per channel (for the panel).
pub const RECENT_DECODES: usize = 20;
/// Most notes (removed channels, errors) kept.
pub const MAX_NOTES: usize = 50;

/// The field that names the wide channel in each decode it gives.
pub const FIELD_CHANNEL: &str = "wide_channel";
/// The field with the channel's frequency (Hz) in each decode it gives.
pub const FIELD_FREQ: &str = "wide_freq_hz";

/// The number of a channel (unique while the bank lives).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct ChannelId(pub u32);

/// What the user asks for: a mode on a frequency.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChannelSpec {
    /// A label ("Port ops", "Pager 1"); may be empty.
    #[serde(default)]
    pub name: String,
    pub mode: ModeId,
    /// Absolute frequency, Hz.
    pub freq_hz: Hz,
    /// Receiver settings (key, value), applied after the receiver is made.
    #[serde(default)]
    pub params: Vec<(String, String)>,
    /// False: the channel is kept but not decoded.
    #[serde(default = "yes")]
    pub enabled: bool,
}

/// Where decodes go: the engine's `DecodeInjector`, or a queue in tests.
pub trait DecodeOut: Send {
    /// False when the decode was lost (a full queue, an ended engine).
    fn send(&self, d: Decode) -> bool;
    /// The best locked channel (None: no channel is locked), for the
    /// status of the main window. At most each 100 ms, and at once when a
    /// channel locks or no channel stays locked.
    fn report(&self, s: Option<rusty_air_sdr_engine::SpanStatus>) {
        let _ = s;
    }
}

/// The state of one channel.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ChannelState {
    /// No span yet (the engine is not running).
    Waiting,
    /// Decoding.
    Running,
    /// The frequency is outside the usable part of the span.
    OutOfSpan,
    /// Switched off by the user.
    Disabled,
}

/// One channel as the panel sees it.
#[derive(Debug, Clone)]
pub struct ChannelView {
    pub id: ChannelId,
    pub spec: ChannelSpec,
    pub state: ChannelState,
    /// "bin 5 of 64" or "direct".
    pub path: String,
    /// Channel power after the filter, dBFS.
    pub level_db: f32,
    pub status: RxStatus,
    /// The receiver decodes a voice call now (`Receiver::voice_active`).
    pub voice: bool,
    pub decodes: u64,
    /// The newest decodes, newest last.
    pub recent: Vec<(SystemTime, String)>,
    /// The tail of the running text.
    pub text: String,
    pub tables: Vec<Arc<TableOut>>,
    pub image: Option<Arc<ImageOut>>,
    /// Settings or retune requests that were refused.
    pub note: String,
}

/// What the bank publishes.
#[derive(Debug, Clone, Default)]
pub struct BankView {
    pub center: Hz,
    pub rate: f64,
    /// Bins of the polyphase bank (0: none in use).
    pub bins: usize,
    /// The receivers' work as a share of real time (1 = as long as the signal lasts).
    pub load: f64,
    pub channels: Vec<ChannelView>,
    /// Decodes that the output refused.
    pub dropped_decodes: u64,
    /// Channels removed because their receiver failed, and other errors (newest last).
    pub notes: Vec<String>,
}

struct Chan {
    id: ChannelId,
    spec: ChannelSpec,
    info: &'static ModeInfo,
    rx: Box<dyn Receiver>,
    path: Option<ChannelPath>,
    /// Index in `Bank::wanted` of the bin this channel reads.
    slot: usize,
    state: ChannelState,
    offset: Hz,
    level: f32,
    status: RxStatus,
    voice: bool,
    decodes: u64,
    recent: VecDeque<(SystemTime, String)>,
    text: String,
    tables: Vec<Arc<TableOut>>,
    image: Option<Arc<ImageOut>>,
    note: String,
}

/// The bank (see the module text).
pub struct Bank {
    chans: Vec<Chan>,
    center: Hz,
    rate: f64,
    pfb: Option<Pfb>,
    wanted: Vec<usize>,
    bin_out: Vec<Vec<Complex32>>,
    station: Station,
    out: Option<Box<dyn DecodeOut>>,
    notes: VecDeque<String>,
    dropped_decodes: u64,
    scratch: Vec<Complex32>,
    rx_out: RxOutput,
    load: f64,
    replan: bool,
    /// The last report to the output: when, and if a channel was locked.
    last_report: Option<(Instant, bool)>,
    /// Tune beside the DC spike: the radio's shift (`Tuning::dc_shift`).
    dc_shift: Hz,
}
