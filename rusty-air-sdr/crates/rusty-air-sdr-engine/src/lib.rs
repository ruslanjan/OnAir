// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The engine: one analysis thread that reads the source, makes the spectrum,
//! moves the wanted channel to baseband, resamples it to the receiver rate,
//! runs the receiver and plays the audio.
//!
//! The UI and the CLI are written against the API in this file: change it
//! only together with them. Modes are found through `rusty_air_sdr_modes::registry`;
//! the engine never matches on a mode id.
//!
//! Design rules (they fix bugs of the C++ app):
//! * The UI never takes a lock that the engine thread holds for long. The
//!   engine publishes an immutable `Arc<Snapshot>`; the UI reads the latest one.
//! * Commands go in through a bounded channel; decodes and running text come
//!   out through bounded channels; images and tables are in the snapshot. When the UI is slow, the engine drops the oldest data and
//!   counts it (`Snapshot::dropped`), it never waits.
//! * Source errors do not end the thread: the engine reports them in
//!   `Snapshot::error` and retries a radio after a delay.

pub use rusty_air_sdr_dsp::cleanup::{
    AudioProfile, CleanupBank, CleanupChoice, CleanupSettings, CleanupStats,
};

use rusty_air_sdr_core::{
    Decode, Hz, ImageOut, ModeId, Param, RadioSettings, RxStatus, SourceControls, SourceKind,
    Station, TableOut, TextOut,
};
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::thread::JoinHandle;
use std::time::Duration;

mod audio;
mod deps;
pub mod margin;
mod detail;
pub mod tap;
#[cfg(test)]
mod tests;
mod worker;

pub use detail::{DETAIL_MAX_SIZE, DETAIL_SECONDS, DETAIL_VIEW_BINS, SpectrumDetail, detail_max_size, detail_size};
pub use tap::{
    DecodeInjector, DecodeTap, SpanStatus, Tap, TapCtx, TapEvent, TapId, TapMask, Tuning,
    valid_span,
};
pub use worker::listen::{ListenSpec, ListenState, MAX_LISTEN};
pub use worker::second::{SecondSpec, SecondState};
use worker::{Factories, Shared, TapMsg};

/// Most decodes waiting for `take_decodes`; older ones are dropped and counted.
pub const DECODE_QUEUE: usize = 10_000;
/// Most text pieces waiting for `take_text`; older ones are dropped and counted.
pub const TEXT_QUEUE: usize = 10_000;
/// Most commands waiting for the engine thread.
pub const COMMAND_QUEUE: usize = 256;
/// Most taps at one time; `add_tap` refuses more.
pub const MAX_TAPS: usize = 32;
/// Most injected decodes waiting for the engine thread.
pub const INJECT_QUEUE: usize = 10_000;
/// A span report ([`DecodeInjector::report`]) older than this is not shown.
pub const SPAN_STATUS_AGE: Duration = Duration::from_secs(3);
/// Most images kept in the snapshot (by key); the oldest key goes first.
pub const MAX_IMAGES: usize = 32;
/// Most tables kept in the snapshot (by key); the oldest key goes first.
pub const MAX_TABLES: usize = 32;
/// Most rows kept of one table.
pub const MAX_TABLE_ROWS: usize = 10_000;
/// Longest piece of text kept (bytes); longer pieces are cut.
pub const MAX_TEXT_PIECE: usize = 64 * 1024;

/// Commands to the engine thread.
#[derive(Debug, Clone)]
pub enum Command {
    SetSource(SourceKind),
    /// A mode id from `rusty_air_sdr_modes::registry`; an unknown id gives an error
    /// in the snapshot (the spectrum keeps running).
    SetMode(ModeId),
    /// Change a setting of the current receiver (`Snapshot::params`). It is
    /// kept until the mode changes (also over a receiver restart).
    SetParam {
        key: String,
        value: String,
    },
    /// Centre frequency of the source (radios retune; files ignore it).
    SetCenter(Hz),
    /// Offset of the wanted channel from the centre, in Hz.
    SetOffset(Hz),
    /// Gain in dB, or None for automatic gain.
    SetGain(Option<f32>),
    /// One gain stage of the radio (`Snapshot::gain_stages`), kept and applied again when the radio
    /// opens with a gain by hand. None forgets it: the split of `SetGain` rules that stage again.
    SetGainStage { key: String, value: Option<f32> },
    Start,
    Stop,
    /// Audio volume 0..=1.
    SetVolume(f32),
    SetMute(bool),
    /// FFT size of the spectrum (power of two, 256..=65536), or 0 for Auto
    /// (the C++ default: bins of about 125 Hz or finer, 32768 bins at
    /// 2.4 Msps; it follows the rate).
    SetFftSize(usize),
    /// The part of the band that the spectrum plot shows: its low and high
    /// edge as fractions of the band (0 = centre - rate/2), or None for the
    /// whole band. The engine then publishes [`Snapshot::detail`].
    SetSpectrumView(Option<(f64, f64)>),
    /// The user's station; each receiver gets it (`Receiver::set_station`).
    SetStation(Station),
    /// The DC spike on (`DcMode::TuneBeside` or the way chosen before) or
    /// off (`DcMode::Off`). Kept for old callers: use `SetDcMode`.
    SetDcRemoval(bool),
    /// What the engine does about the DC spike of the radio (default
    /// `DcMode::TuneBeside`). `Snapshot::center` stays where the user
    /// listens; `Snapshot::dc_shift` says how far the radio is tuned from it.
    SetDcMode(DcMode),
    /// Station search (on by default): with a receiver that can find its
    /// stations (`Receiver::station_width`, FM broadcast), a recording
    /// whose channel holds no station is searched and the channel moves to
    /// the strongest one (`Snapshot::tune_seq` counts the move). Not done
    /// for a live radio, nor after the user tuned by hand
    /// (`SetOffset`/`SetCenter`) until the source or the mode changes.
    SetStationSearch(bool),
    /// Remove the mirror image that the IQ imbalance of the radio makes
    /// (off by default). Not applied to the modes whose signal is not
    /// circular around the centre, see [`iq_not_circular`].
    SetIqCorrection(bool),
    /// Antenna power (bias-tee) of the radio. It is kept and applied again
    /// when the radio opens. A source that cannot do it gives an error.
    SetBiasTee(bool),
    /// The RF amplifier of the radio (HackRF amp, Airspy HF+ preamp). Sent
    /// only for the user's own switch; kept while the app runs.
    SetAmp(bool),
    /// Frequency correction of the radio's clock, in ppm (kept, as above).
    SetPpm(f64),
    /// The radio settings (kept and applied again when the radio opens):
    /// direct sampling, RTL AGC, offset tuning and the model overrides go to
    /// the source; the converter (the UI then works in antenna
    /// frequencies), the decimation (reopens the radio) and the dBm offset
    /// are the engine's.
    SetRadioSettings(RadioSettings),
    /// The sample rate to ask of the radio; None = Auto (the mode's rate).
    /// A radio that sets its rate at open is opened again.
    SetSampleRate(Option<f64>),
    /// Audio clean-up: the settings of one kind of sound. They apply to the
    /// sound played (never to the decoders or the taps) of every mode whose
    /// kind it is.
    SetCleanup {
        profile: AudioProfile,
        settings: CleanupSettings,
    },
    /// Audio clean-up "Settings for" of a mode: automatic (the kind follows
    /// the mode, `AudioProfile::auto_for`) or a chosen kind.
    SetCleanupChoice {
        mode: ModeId,
        choice: CleanupChoice,
    },
    /// All audio clean-up settings at once (the UI loads them from its
    /// preferences at start).
    SetCleanupBank(CleanupBank),
    /// Second mode: a second receiver on the same capture at an antenna
    /// frequency (None: off). Its decodes go to the same queue. It runs
    /// only while its frequency is in the captured band.
    SetSecondMode(Option<SecondSpec>),
    /// Settings (key, value) of the second mode's receiver, kept until the
    /// next `SetSecondMode` (a trunk follower gives a call's channel keys).
    SetSecondParams(Vec<(String, String)>),
    /// Listening channels: more receivers on the same capture, all at the
    /// same time (at most [`MAX_LISTEN`]; see `ListenSpec`). An empty list
    /// stops them. Their decodes go to the same queue; the sound of the
    /// channels that play is mixed in place of the first mode's sound.
    SetListen(Vec<ListenSpec>),
    /// Engine stops the thread.
    Shutdown,
}

/// Engine settings at start.
#[derive(Debug, Clone)]
pub struct EngineConfig {
    pub source: SourceKind,
    pub mode: ModeId,
    pub offset: Hz,
    /// FFT size (as `Command::SetFftSize`; 0 = Auto).
    pub fft_size: usize,
    /// Spectrum frames per second sent to the UI.
    pub spectrum_fps: f32,
    /// Play audio on the default output device.
    pub audio: bool,
    /// Run as fast as possible with no real-time pacing (CLI file decode).
    pub unpaced: bool,
}

impl Default for EngineConfig {
    fn default() -> Self {
        EngineConfig {
            source: SourceKind::TestSignal(ModeId("fm")),
            mode: ModeId("fm"),
            offset: 0.0,
            fft_size: 2048,
            spectrum_fps: 25.0,
            audio: true,
            unpaced: false,
        }
    }
}

/// The state that the UI draws. Immutable once published.
#[derive(Debug, Clone, Default)]
pub struct Snapshot {
    pub running: bool,
    pub source: String,
    pub center: Hz,
    pub sample_rate: f64,
    pub mode: Option<ModeId>,
    pub offset: Hz,
    /// Power spectrum in dBFS, DC in the middle (bin 0 = centre - rate/2).
    pub spectrum: Vec<f32>,
    /// Resolution bandwidth of one spectrum bin, Hz (bin width times the
    /// window's noise bandwidth). `spectrum[i] - 10 log10(rbw)` is dBFS/Hz,
    /// the unit of the C++ app's plot.
    pub spectrum_rbw_hz: f64,
    /// The FFT size is automatic (`Command::SetFftSize(0)`).
    pub fft_auto: bool,
    /// Increments each time `spectrum` is new (the waterfall adds a row then).
    pub spectrum_seq: u64,
    /// A finer spectrum of the part that the plot shows, when the plot is
    /// zoomed in far enough to need it (`Command::SetSpectrumView`).
    pub detail: Option<Arc<SpectrumDetail>>,
    /// The status of the tuned receiver. Two changes by the engine:
    /// `decodes` is at least [`Snapshot::decodes`] (every decode, from all
    /// paths), and while the tuned receiver is not locked and the whole-span
    /// bank has a locked channel ([`Snapshot::span`]), it is that channel's
    /// lock, SNR and state ("whole span, 403.8230 MHz: ...").
    pub status: RxStatus,
    /// The status of the tuned receiver as it gave it.
    pub receiver_status: RxStatus,
    /// The decode margin of the tuned mode: the dB to spare over the SNR
    /// that the mode needs (None: the mode has no known threshold, or
    /// there is no SNR to compare).
    pub margin: Option<margin::Margin>,
    /// Decodes since the last start, from all paths: the receiver, the
    /// second mode and the injected ones (whole span, other threads).
    pub decodes: u64,
    /// Of `decodes`: the injected ones.
    pub injected_decodes: u64,
    /// The whole-span bank's best locked channel (a report of the last
    /// [`SPAN_STATUS_AGE`]).
    pub span: Option<SpanStatus>,
    pub error: Option<String>,
    /// Blocks or decodes dropped because a consumer was slow, since the
    /// last start, source or mode. A file waits for the sound card (no
    /// sound is dropped).
    pub dropped: u64,
    /// True when a file source reached its end (no loop).
    pub finished: bool,
    /// The settings of the current receiver, with their values.
    pub params: Vec<Param>,
    /// The latest image of each key (in order of first arrival). A new image
    /// is a new `Arc`, so the UI can compare with `Arc::ptr_eq`.
    pub images: Arc<Vec<Arc<ImageOut>>>,
    /// The latest table of each key (in order of first arrival).
    pub tables: Arc<Vec<Arc<TableOut>>>,
    /// The station that the receivers got.
    pub station: Station,
    /// Increments each time the engine tuned by itself (a receiver's
    /// `RxOutput::retune`, or a tap's command): the UI then takes `center`
    /// and `offset` from the snapshot.
    pub tune_seq: u64,
    /// The names of the taps now in use.
    pub taps: Arc<Vec<String>>,
    /// What the open source can change (None: no source is open).
    pub controls: Option<SourceControls>,
    /// Highest sample magnitude of the radio since the last snapshot, in
    /// dBFS (the ADC level; None when no samples came).
    pub adc_peak_db: Option<f32>,
    /// The gain the engine gives the radio (`Command::SetGain`): dB, or
    /// None for automatic gain. The app shows this one (B5).
    pub gain: Option<f32>,
    /// The gain stages of the open radio with their values now (empty: it has only the one gain).
    pub gain_stages: Vec<rusty_air_sdr_core::GainStage>,
    /// The engine removes or avoids the DC spike (`dc_mode` is not `Off`).
    pub dc_removal: bool,
    /// What the engine does about the DC spike (`Command::SetDcMode`).
    pub dc_mode: DcMode,
    /// Tune beside: the radio is tuned this far below `center` (Hz; 0 when
    /// not in use). `radio_center` is the radio's own frequency.
    pub dc_shift: Hz,
    /// The station search is on (`Command::SetStationSearch`).
    pub station_search: bool,
    /// The IQ correction is on (`Command::SetIqCorrection`).
    pub iq_correction: bool,
    /// The audio clean-up of the sound played now.
    pub cleanup: CleanupState,
    /// The radio settings in use (`Command::SetRadioSettings`).
    pub radio: RadioSettings,
    /// The radio's own frequency (`center` is the antenna frequency; they
    /// differ when a converter is in use).
    pub radio_center: Hz,
    /// The rate chosen (`Command::SetSampleRate`); None = Auto.
    pub rate_request: Option<f64>,
    /// The rate Auto asks of this radio for the current mode ("Auto (2.4 Msps)"):
    /// the mode's rate, fitted to what an RTL-SDR takes.
    pub auto_rate: f64,
    /// The rate asked of the radio (with the decimation in RustyAirSDR).
    pub asked_rate: f64,
    /// The rates the open radio offers (empty: any or not known).
    pub rates: Vec<f64>,
    /// Set when the radio does not run at the rate asked for.
    pub rate_note: Option<String>,
    /// The open source's notes (a frequency outside its range ...).
    pub source_notes: Vec<String>,
    /// The second mode (`Command::SetSecondMode`).
    pub second: SecondState,
    /// The listening channels (`Command::SetListen`), in the order asked.
    pub listen: Vec<ListenState>,
}

/// What the engine does about the DC spike that most radios have at the
/// centre of the capture.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DcMode {
    /// Remove it (a slow mean of the samples; a signal exactly on the
    /// centre loses its carrier).
    Remove,
    /// The C++ default: for a narrow mode whose channel is near the
    /// centre, tune the radio beside the channel and mix the samples back,
    /// so the spike falls outside the channel. Else as `Remove`.
    #[default]
    TuneBeside,
    /// Keep the samples as the radio gives them.
    Off,
}

/// The audio clean-up that applies now (`Snapshot::cleanup`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CleanupState {
    /// The kind of sound in use for the current mode.
    pub profile: Option<AudioProfile>,
    /// True when the kind follows the mode ("Automatic (...)").
    pub automatic: bool,
    /// The settings of that kind.
    pub settings: CleanupSettings,
    /// All settings (to save them in the preferences).
    pub bank: CleanupBank,
    /// What the chain did (meters: noise reduction dB, gate, notch, voice).
    pub stats: CleanupStats,
    /// Delay of the chain while it is on, ms (0 with no audio device).
    pub latency_ms: f32,
}

/// Handle to the engine thread. Dropping it stops the thread.
pub struct Engine {
    cmd_tx: Option<crossbeam_channel::Sender<Command>>,
    dec_rx: crossbeam_channel::Receiver<Decode>,
    text_rx: crossbeam_channel::Receiver<TextOut>,
    tap_tx: crossbeam_channel::Sender<TapMsg>,
    inject_tx: crossbeam_channel::Sender<Decode>,
    next_tap: std::sync::atomic::AtomicU64,
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl Engine {
    /// Start the engine thread. It runs when `Command::Start` comes, or at once
    /// if `start_now`.
    pub fn spawn(cfg: EngineConfig, start_now: bool) -> Engine {
        Engine::spawn_with(cfg, start_now, Factories::default())
    }

    pub(crate) fn spawn_with(cfg: EngineConfig, start_now: bool, f: Factories) -> Engine {
        let (cmd_tx, cmd_rx) = crossbeam_channel::bounded(COMMAND_QUEUE);
        let (dec_tx, dec_rx) = crossbeam_channel::bounded(DECODE_QUEUE);
        let (text_tx, text_rx) = crossbeam_channel::bounded(TEXT_QUEUE);
        let (tap_tx, tap_rx) = crossbeam_channel::bounded(MAX_TAPS * 2);
        let (inject_tx, inject_rx) = crossbeam_channel::bounded(INJECT_QUEUE);
        let shared = Arc::new(Shared::new(&cfg, start_now));
        let w = worker::Worker::new(
            cfg,
            start_now,
            f,
            cmd_rx,
            worker::Queues {
                dec_tx,
                dec_rx: dec_rx.clone(),
                text_tx,
                text_rx: text_rx.clone(),
                tap_rx,
                inject_rx,
            },
            shared.clone(),
        );
        let thread = std::thread::Builder::new()
            .name("rusty-air-sdr-engine".into())
            .spawn(move || w.run());
        let thread = match thread {
            Ok(t) => Some(t),
            Err(e) => {
                shared.fail(format!("cannot start the engine thread: {e}"));
                None
            }
        };
        Engine {
            cmd_tx: Some(cmd_tx),
            dec_rx,
            text_rx,
            tap_tx,
            inject_tx,
            next_tap: std::sync::atomic::AtomicU64::new(1),
            shared,
            thread,
        }
    }

    /// Add a tap (see [`tap`]). It gets events from the next block on. None
    /// when the engine has ended or too many taps wait. A tap stays until
    /// [`Engine::remove_tap`], a panic in the tap, or the end of the engine;
    /// at most [`MAX_TAPS`] taps are kept (more are refused, with an error in
    /// the snapshot).
    pub fn add_tap(&self, tap: Box<dyn Tap>) -> Option<TapId> {
        let id = TapId(self.next_tap.fetch_add(1, Ordering::Relaxed));
        self.tap_tx.try_send(TapMsg::Add(id, tap)).ok()?;
        Some(id)
    }

    /// Remove a tap. Its drop runs on the engine thread.
    pub fn remove_tap(&self, id: TapId) -> bool {
        self.tap_tx.try_send(TapMsg::Remove(id)).is_ok()
    }

    /// A handle that puts decodes from other threads into the decode stream.
    pub fn decode_injector(&self) -> DecodeInjector {
        DecodeInjector {
            tx: self.inject_tx.clone(),
            span: self.shared.span.clone(),
        }
    }

    /// Send a command. Never blocks; returns false if the queue is full.
    pub fn send(&self, cmd: Command) -> bool {
        self.cmd_tx
            .as_ref()
            .is_some_and(|t| t.try_send(cmd).is_ok())
    }

    /// The latest snapshot. Cheap (Arc clone).
    pub fn snapshot(&self) -> Arc<Snapshot> {
        self.shared.snapshot()
    }

    /// Take the decodes that arrived since the last call (at most `max`).
    pub fn take_decodes(&self, max: usize) -> Vec<Decode> {
        self.dec_rx.try_iter().take(max).collect()
    }

    /// Take the running text that arrived since the last call (at most `max` pieces).
    pub fn take_text(&self, max: usize) -> Vec<TextOut> {
        self.text_rx.try_iter().take(max).collect()
    }

    /// True when the engine is not running and not waiting to retry: it was
    /// stopped, a file ended, a source could not be opened, or the thread ended.
    /// The snapshot is final then (until a new command).
    pub fn is_idle(&self) -> bool {
        self.thread.as_ref().is_none_or(|t| t.is_finished())
            || self.shared.idle.load(Ordering::Acquire)
    }

    /// Seconds of signal read from the source since the engine started
    /// (sample time, not wall time; useful for unpaced runs).
    pub fn stream_seconds(&self) -> f64 {
        f64::from_bits(self.shared.seconds.load(Ordering::Relaxed))
    }

    /// Block until the engine is idle (a file ended, the source failed for
    /// good, or `Stop`), then stop the thread. CLI use after a file ends.
    pub fn join(self) {
        while !self.is_idle() {
            std::thread::sleep(Duration::from_millis(5));
        }
        // Drop sends Shutdown and joins the thread.
    }
}

impl Drop for Engine {
    fn drop(&mut self) {
        if let Some(tx) = self.cmd_tx.take() {
            let _ = tx.try_send(Command::Shutdown);
            // dropping the sender also wakes the thread if the queue was full
        }
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// True for the modes whose signal is not circular around the centre
/// (carriers on the two sides, pulses of one phase). The blind estimate of
/// the IQ correction would take such a signal for an imbalance, so the
/// engine does not correct these modes (`notCircular` in the C++ app).
pub fn iq_not_circular(mode: ModeId) -> bool {
    const IDS: &[&str] = &[
        "atv", "dtmb", "uat", "nfc", "sferics", "ltpos", "uplink", "riometer", "schumann",
        "whistler",
    ];
    IDS.contains(&mode.0)
}
