// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The engine thread (port of `core/src/engine/engine_loops.cpp`,
//! `engine_start.cpp`, `engine_tune.cpp` and `engine_watch.cpp`, simplified:
//! one thread, no locks shared with the UI).

use crate::audio::{AudioCtl, AudioOut};
use crate::deps::{self, AudioResampler, Channelizer, Spectrum, condition};
use crate::tap::{Tap, TapCtx, TapEvent, TapId, TapMask, Tuning};
use crate::{
    CleanupState, Command, DcMode, EngineConfig, MAX_IMAGES, MAX_TABLE_ROWS, MAX_TABLES, MAX_TAPS,
    MAX_TEXT_PIECE, Snapshot,
};
use crossbeam_channel::{
    Receiver as ChanRx, RecvTimeoutError, Sender as ChanTx, TryRecvError, TrySendError,
};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Hz, ImageOut, ModeId, ModeInfo, Param, RadioSettings, Receiver,
    Result, RetuneRequest, RxOutput, RxStatus, Source, SourceKind, Station, TableOut, TextOut,
};
use rusty_air_sdr_dsp::cleanup::{CleanupBank, CleanupChain};
use rusty_air_sdr_modes::registry;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

mod cleanup;
mod commands;
mod counts;
mod dc;
mod faults;
mod finder;
mod pipeline;
mod playback;
mod radio;
pub(crate) mod listen;
pub(crate) mod second;
mod step;

use pipeline::dispatch;
#[cfg(test)]
pub(crate) use step::auto_fft_size as step_auto_fft_size;
use step::{coalesce, describe_kind, fft_size, guarded, panic_text, push_drop_oldest};

const BACKOFF_FIRST: Duration = Duration::from_secs(1);
const BACKOFF_MAX: Duration = Duration::from_secs(10);
/// Snapshots are published at least this often while running.
const PUBLISH_EVERY: Duration = Duration::from_millis(100);
/// Wait for commands at most this long when idle.
const IDLE_WAIT: Duration = Duration::from_millis(100);
/// Weight of a new FFT frame in the published spectrum (rusty-air-sdr-dsp averaging).
const SPECTRUM_AVERAGING: f32 = 0.5;
/// A paced source that is this far behind real time restarts its clock.
const PACE_SLACK: Duration = Duration::from_millis(500);
/// Most time a file waits for room in the sound card's ring (a stalled
/// device then drops, as for a radio, until the ring has room again). The
/// engine answers commands during the wait.
const AUDIO_WAIT_MAX: Duration = Duration::from_millis(500);

/// Opens a source with the rate and the radio settings asked for.
pub(crate) type OpenFn =
    Box<dyn Fn(&SourceKind, &deps::OpenRequest) -> Result<Box<dyn Source>> + Send>;
/// Makes the receiver of a mode; None for an unknown mode.
pub(crate) type RxFn = Box<dyn Fn(ModeId) -> Option<Box<dyn Receiver>> + Send>;

/// Opens the sound card; the error is text for the user.
pub(crate) type AudioFn =
    Box<dyn Fn(Arc<AudioCtl>) -> std::result::Result<AudioOut, String> + Send>;

/// How the engine makes sources and receivers (the tests give fakes).
pub(crate) struct Factories {
    pub open_source: OpenFn,
    pub make_receiver: RxFn,
    /// True when a mode change must reopen the source to change its rate.
    pub rate_follows_mode: fn(&SourceKind) -> bool,
    /// Opens the sound card.
    pub open_audio: AudioFn,
}

/// State shared between the engine thread and the handle.
pub(crate) struct Shared {
    snap: Mutex<Arc<Snapshot>>,
    pub dropped: AtomicU64,
    pub idle: AtomicBool,
    /// f64 bits: seconds of signal read.
    pub seconds: AtomicU64,
    /// The last report of the whole-span bank (`DecodeInjector::report`).
    pub span: crate::tap::SpanSlot,
}

/// Channelizer (frequency shift and rate change) + receiver for one mode
/// at one input rate.
struct Pipeline {
    channel: Channelizer,
    rx: Box<dyn Receiver>,
    resampled: Vec<Complex32>,
    out: RxOutput,
}

enum Flow {
    Go,
    Quit,
}

/// The output queues to the handle (both ends: the engine drops the oldest
/// item itself when a queue is full), and the input queues of taps and
/// injected decodes.
pub(crate) struct Queues {
    pub dec_tx: ChanTx<Decode>,
    pub dec_rx: ChanRx<Decode>,
    pub text_tx: ChanTx<TextOut>,
    pub text_rx: ChanRx<TextOut>,
    pub tap_rx: ChanRx<TapMsg>,
    pub inject_rx: ChanRx<Decode>,
}

/// Messages from `Engine::add_tap` and `Engine::remove_tap`.
pub(crate) enum TapMsg {
    Add(TapId, Box<dyn Tap>),
    Remove(TapId),
}

struct TapEntry {
    id: TapId,
    name: String,
    mask: TapMask,
    tap: Box<dyn Tap>,
}

/// Most injected decodes handled per loop.
const INJECT_PER_LOOP: usize = 1000;

pub(crate) struct Worker {
    cfg: EngineConfig,
    f: Factories,
    cmd_rx: ChanRx<Command>,
    q: Queues,
    shared: Arc<Shared>,

    kind: SourceKind,
    mode: ModeId,
    offset: Hz,
    center: Option<Hz>,
    gain: Option<f32>,
    /// The gain stages the user set one by one (`Command::SetGainStage`), by key.
    stage_gains: std::collections::BTreeMap<String, f32>,

    /// The user wants the engine to run.
    running: bool,
    finished: bool,
    source: Option<Box<dyn Source>>,
    retry_at: Option<Instant>,
    backoff: Duration,
    error: Option<String>,
    source_name: String,
    rate: f64,

    pipeline: Option<Pipeline>,
    spectrum: Spectrum,
    spec_out: Vec<f32>,
    spec_seq: u64,
    /// A new frame waits for the spectrum taps (`spectrum_taps`).
    spectrum_due: bool,
    /// The SNR of the tuned channel, from the spectrum (margin.rs).
    meter: crate::margin::ChannelMeter,
    detail: crate::detail::Detail,
    status: RxStatus,
    /// The receiver ran after `status` was read. The status is read again
    /// only before a use (a publish, a status tap, the station search).
    status_stale: bool,
    /// The description of `mode`, so that no block searches the registry.
    info_cache: std::cell::Cell<(ModeId, Option<&'static ModeInfo>)>,
    buf: Vec<Complex32>,
    /// Running mean of the input, removed from every sample (the DC spike of
    /// most radios). The C++ engine does the same in `IqCorrector`.
    dc: Complex32,
    /// Remove the DC spike (`Command::SetDcRemoval`).
    dc_remove: bool,
    /// "IQ correction" (`Command::SetIqCorrection`) and its estimate.
    iq_correct: bool,
    iq: rusty_air_sdr_dsp::IqBalance,
    /// Antenna power and ppm the user asked for (None: never asked; the
    /// radio keeps its own setting).
    bias_tee: Option<bool>,
    /// The user's RF amplifier switch (None: never touched).
    amp: Option<bool>,
    ppm: Option<f64>,
    /// Radio settings (`Command::SetRadioSettings`) and the rate chosen.
    radio: RadioSettings,
    rate_request: Option<f64>,
    /// The rate asked at the last open.
    asked_rate: f64,
    /// Highest sample magnitude since the last publish (linear, full scale 1).
    adc_peak: Option<f32>,
    pace: Option<(Instant, f64)>,
    seconds: f64,

    audio_ctl: Arc<AudioCtl>,
    audio: Option<(AudioOut, AudioResampler)>,
    audio_error: Option<String>,
    audio_tried: bool,
    audio_frames: Vec<crate::audio::Frame>,
    /// Audio clean-up: the settings, and the chain at the device rate.
    cleanup_bank: CleanupBank,
    cleanup: Option<CleanupChain>,
    /// Second mode (`Command::SetSecondMode`).
    second: Option<second::Second>,
    second_state: second::SecondState,
    /// The failures of the first and of the second receiver (`faults`).
    faults: faults::Faults,
    second_faults: faults::Faults,
    /// Listening channels (`Command::SetListen`).
    listen: Vec<listen::ListenChan>,
    /// Decodes delivered since the start (all paths) and of them the injected ones.
    decodes: u64,
    injected: u64,

    /// The receiver's settings (read after each build and `SetParam`).
    params: Vec<Param>,
    /// Settings the user changed for the current mode, applied again after
    /// the receiver is rebuilt.
    param_values: Vec<(String, String)>,
    images: Vec<Arc<ImageOut>>,
    tables: Vec<Arc<TableOut>>,
    images_out: Arc<Vec<Arc<ImageOut>>>,
    tables_out: Arc<Vec<Arc<TableOut>>>,

    dirty: bool,
    last_publish: Instant,

    taps: Vec<TapEntry>,
    /// The union of the taps' masks (to skip work no tap wants).
    tap_mask: TapMask,
    tap_names: Arc<Vec<String>>,
    /// Commands from taps, run at the top of the next loop.
    tap_commands: Vec<Command>,
    /// A receiver's retune request, run at the top of the next loop.
    retune: Option<RetuneRequest>,
    station: Station,
    tune_seq: u64,
    last_tuning: Option<Tuning>,
    was_reading: bool,
    /// The FFT size is automatic (`Command::SetFftSize(0)`), else the size
    /// asked for.
    fft_auto: bool,
    fft_asked: usize,
    /// The station search (`Command::SetStationSearch`).
    search: finder::Search,
    /// Tune beside the DC spike (`Command::SetDcMode`).
    beside: dc::Beside,
}

#[cfg(test)]
mod dc_tests {
    use super::*;

    #[test]
    fn coalesce_keeps_the_last_of_each_slider_command() {
        let b = vec![
            Command::SetGain(Some(1.0)),
            Command::Start,
            Command::SetGain(Some(2.0)),
            Command::SetOffset(5.0),
            Command::SetGain(None),
        ];
        let out = coalesce(b);
        assert_eq!(out.len(), 3);
        assert!(matches!(out[0], Command::Start));
        assert!(matches!(out[1], Command::SetOffset(_)));
        assert!(matches!(out[2], Command::SetGain(None)));
    }
}
