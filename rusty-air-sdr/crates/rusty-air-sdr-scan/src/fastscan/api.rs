// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What the UI sends to the scan tap and what it reads back.

use rusty_air_sdr_core::SourceKind;
use std::sync::{Arc, Mutex};

use super::core::Traces;
use super::hits::Hit;
use super::profile::{ScanProfile, whole_span_profile};
use super::park::{Capture, ParkConfig};
use super::qualify::ChannelInfo;
use super::radio::{RadioProfile, profile_for_board, radio_profile};

/// How long each step listens.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ScanSpeed {
    /// The radio's shortest dwell ("Start fast scan").
    #[default]
    Fast,
    /// The dwell of the profile (more averages: weak signals show).
    Normal,
}

/// The settings of one scan.
#[derive(Debug, Clone, PartialEq)]
pub struct FastScanStart {
    pub profile: ScanProfile,
    /// The radio family (see [`radio_for_source`]). Its rate is replaced
    /// by the real rate of the source.
    pub radio: RadioProfile,
    pub speed: ScanSpeed,
    /// Spans over 150 MHz get the step, dwell and threshold of
    /// [`super::auto_scan`] (C++ "automatic step and dwell").
    pub auto_params: bool,
    /// Stop after this many passes (0: until stopped).
    pub max_passes: u64,
    /// The settle time after a retune; None: the radio's.
    pub settle_s: Option<f64>,
    /// "name new signals" and "record hits" (see [`super::Park`]).
    pub park: ParkConfig,
    /// The time to wait for the radio to confirm a tune; None: 0.5 s.
    pub tune_timeout_s: Option<f64>,
}

impl FastScanStart {
    /// A scan of `profile` on `radio`, fast, until stopped.
    pub fn new(profile: ScanProfile, radio: RadioProfile) -> FastScanStart {
        FastScanStart {
            profile,
            radio,
            speed: ScanSpeed::Fast,
            auto_params: true,
            max_passes: 0,
            settle_s: None,
            park: ParkConfig::default(),
            tune_timeout_s: None,
        }
    }

    /// A scan of the bands typed by the user ("390-600").
    pub fn bands(bands_mhz: &str, radio: RadioProfile) -> FastScanStart {
        let profile = ScanProfile {
            name: "Custom".into(),
            bands: bands_mhz.into(),
            ..ScanProfile::default()
        };
        FastScanStart::new(profile, radio)
    }

    /// "Whole span": all that the radio can tune.
    pub fn whole_span(radio: RadioProfile) -> FastScanStart {
        FastScanStart::new(whole_span_profile(&radio), radio)
    }
}

/// The radio family of an engine source. A file or a test signal cannot
/// retune: the scan then looks only at the part of the range that is in
/// the capture.
pub fn radio_for_source(kind: &SourceKind) -> RadioProfile {
    match kind {
        SourceKind::RtlUsb { .. } | SourceKind::RtlTcp { .. } => radio_profile("rtlsdr"),
        SourceKind::Device { driver, .. } => profile_for_board(driver, 0.0),
        SourceKind::File { .. } | SourceKind::TestSignal(_) => {
            let mut r = radio_profile("bandsim");
            r.name = "File / test signal (fixed centre)".into();
            r
        }
    }
}

/// Commands of the scan tap.
#[derive(Debug, Clone, PartialEq)]
pub enum FastScanCmd {
    /// Start (a running scan stops first; the centre to go back to stays
    /// the one from before the first scan).
    Start(Box<FastScanStart>),
    /// Stop and tune back to the centre and offset from before the scan.
    Stop,
    /// Lock out a channel (by hit id): it is removed and not reported again.
    Lock(u64),
    /// Lock out a frequency (Hz, +-2.5 kHz).
    LockFreq(f64),
    /// Remove a lockout (the frequency as in the snapshot's `locked`).
    Unlock(f64),
    ClearLocks,
    /// Priority for a channel (by hit id): its step comes more often.
    Prio(u64),
    PrioFreq(f64),
    Unprio(f64),
    /// Remove a row of the channel list (it comes back if the signal does).
    Remove(u64),
    /// Clear average, max-hold and min-hold.
    ResetTraces,
    /// Forget all channels.
    ClearChannels,
}

/// What the scan does now.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ScanPhase {
    #[default]
    Idle,
    /// No source rate yet (the engine is not running).
    WaitingForSource,
    /// Waiting for the radio to confirm the new centre.
    Tuning,
    /// Dropping the samples of the settle time.
    Settling,
    /// Taking the samples of the step.
    Measuring,
}

/// The plan of the running scan, for the status line.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PlanInfo {
    pub start_hz: f64,
    pub stop_hz: f64,
    pub bin_hz: f64,
    pub fft_size: usize,
    /// FFTs averaged per step.
    pub averages: usize,
    pub hops: usize,
    pub bins_per_hop: usize,
    /// Usable width of one step.
    pub step_hz: f64,
    pub settle_s: f64,
    pub dwell_s: f64,
    /// Estimated time of one pass.
    pub est_pass_s: f64,
}

/// Measured speed.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ScanStats {
    /// Steps done since the start.
    pub steps: u64,
    /// Time of the last whole pass.
    pub pass_s: f64,
    pub mhz_per_s: f64,
    pub active_hits: usize,
    /// Channels that are [`ChannelInfo::reliable`].
    pub confirmed: usize,
}

/// What the UI reads ([`FastScanHandle::snapshot`]).
#[derive(Debug, Clone, Default)]
pub struct FastScanSnapshot {
    pub running: bool,
    pub phase: ScanPhase,
    /// A problem or a remark ("the source does not retune ...").
    pub note: String,
    /// Name of the radio family in use.
    pub radio: String,
    /// The profile in use (after the automatic step and dwell).
    pub profile: Option<ScanProfile>,
    pub plan: Option<PlanInfo>,
    /// The source does not follow the centre (file, test signal).
    pub fixed_source: bool,
    /// Position in the pass and steps per pass.
    pub hop: usize,
    pub hops: usize,
    /// Part of the pass done (0..1).
    pub progress: f32,
    /// Passes started (from 1).
    pub pass: u64,
    /// Centre of the step now.
    pub center_hz: f64,
    pub stats: ScanStats,
    /// The traces of the whole range (also after a stop).
    pub traces: Option<Arc<Traces>>,
    /// Every channel, newest activity first; the UI hides the rows that
    /// are not `reliable()` when "confirmed channels only" is on.
    pub channels: Arc<Vec<ChannelInfo>>,
    /// Locked-out and priority frequencies, Hz.
    pub locked: Vec<f64>,
    pub priority: Vec<f64>,
    /// The centre the scan went back to at the last stop.
    pub restored_center: Option<f64>,
}

/// Events for the Log tab.
#[derive(Debug, Clone, PartialEq)]
pub enum FastScanEvent {
    HitStart(Hit),
    HitEnd(Hit),
    PassDone { pass: u64, seconds: f64 },
    Stopped,
    /// Samples of a new signal for the identifier, or a piece of a hit
    /// recording ([`ParkConfig`]).
    Capture(Box<Capture>),
}

/// The UI's side of the scan tap.
#[derive(Clone)]
pub struct FastScanHandle {
    pub(super) cmd: crossbeam_channel::Sender<FastScanCmd>,
    pub(super) events: crossbeam_channel::Receiver<FastScanEvent>,
    pub(super) snap: Arc<Mutex<FastScanSnapshot>>,
}

impl FastScanHandle {
    /// Send a command; false when the queue is full.
    pub fn send(&self, c: FastScanCmd) -> bool {
        self.cmd.try_send(c).is_ok()
    }
    pub fn start(&self, s: FastScanStart) -> bool {
        self.send(FastScanCmd::Start(Box::new(s)))
    }
    pub fn stop(&self) -> bool {
        self.send(FastScanCmd::Stop)
    }
    pub fn snapshot(&self) -> FastScanSnapshot {
        self.snap.lock().map(|s| s.clone()).unwrap_or_default()
    }
    pub fn take_events(&self, max: usize) -> Vec<FastScanEvent> {
        self.events.try_iter().take(max).collect()
    }
}
