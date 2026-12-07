//! The engine: one analysis thread that reads the source, makes the spectrum,
//! moves the wanted channel to baseband, resamples it to the receiver rate,
//! runs the receiver and plays the audio.
//!
//! THE API IN THIS FILE IS FIXED (the UI and the CLI are written against it).
//! Only the bodies change.
//!
//! Design rules (they fix bugs of the C++ app):
//! * The UI never takes a lock that the engine thread holds for long. The
//!   engine publishes an immutable `Arc<Snapshot>`; the UI reads the latest one.
//! * Commands go in through a bounded channel; decodes come out through a
//!   bounded channel. When the UI is slow, the engine drops the oldest data and
//!   counts it (`Snapshot::dropped`), it never waits.
//! * Source errors do not end the thread: the engine reports them in
//!   `Snapshot::error` and retries a radio after a delay.

use onair_core::{Decode, Hz, ModeId, RxStatus, SourceKind};
use std::sync::Arc;

/// Commands to the engine thread.
#[derive(Debug, Clone)]
pub enum Command {
    SetSource(SourceKind),
    SetMode(ModeId),
    /// Centre frequency of the source (radios retune; files ignore it).
    SetCenter(Hz),
    /// Offset of the wanted channel from the centre, in Hz.
    SetOffset(Hz),
    /// Gain in dB, or None for automatic gain.
    SetGain(Option<f32>),
    Start,
    Stop,
    /// Audio volume 0..=1.
    SetVolume(f32),
    SetMute(bool),
    /// FFT size of the spectrum (power of two, 256..=16384).
    SetFftSize(usize),
    /// Engine stops the thread.
    Shutdown,
}

/// Engine settings at start.
#[derive(Debug, Clone)]
pub struct EngineConfig {
    pub source: SourceKind,
    pub mode: ModeId,
    pub offset: Hz,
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
            source: SourceKind::TestSignal(ModeId::FmBroadcast),
            mode: ModeId::FmBroadcast,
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
    /// Increments each time `spectrum` is new (the waterfall adds a row then).
    pub spectrum_seq: u64,
    pub status: RxStatus,
    pub error: Option<String>,
    /// Blocks or decodes dropped because a consumer was slow.
    pub dropped: u64,
    /// True when a file source reached its end (no loop).
    pub finished: bool,
}

/// Handle to the engine thread. Dropping it stops the thread.
pub struct Engine {
    _private: (),
}

impl Engine {
    /// Start the engine thread. It runs when `Command::Start` comes, or at once
    /// if `start_now`.
    pub fn spawn(cfg: EngineConfig, start_now: bool) -> Engine {
        let _ = (cfg, start_now);
        todo!()
    }

    /// Send a command. Never blocks; returns false if the queue is full.
    pub fn send(&self, cmd: Command) -> bool {
        let _ = cmd;
        todo!()
    }

    /// The latest snapshot. Cheap (Arc clone).
    pub fn snapshot(&self) -> Arc<Snapshot> {
        todo!()
    }

    /// Take the decodes that arrived since the last call (at most `max`).
    pub fn take_decodes(&self, max: usize) -> Vec<Decode> {
        let _ = max;
        todo!()
    }

    /// Block until the thread stops (CLI use after a file ends).
    pub fn join(self) {
        todo!()
    }
}
