// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Taps: the extension point of the engine. A tap sees what the engine sees
//! (source IQ, channel IQ, spectrum, decodes, text, audio, images, tables,
//! status, tuning, start and end of input) and may ask for commands. The
//! store, the network services, the recorder, the scanner and the wideband
//! receivers are taps; they never change the worker.
//!
//! Rules:
//! * A tap runs on the engine thread. `event` must return quickly: copy what
//!   you need into your own bounded queue and do the slow work (disk,
//!   network, heavy DSP) on your own thread. Never block, never sleep.
//! * A tap that panics is removed, and the snapshot shows an error.
//! * The engine gives only the events in [`Tap::wants`] (IQ events are
//!   large: ask for them only when you use them, and give a smaller mask
//!   while the tap is off).
//! * To keep the samples of an IQ event, use [`TapCtx::share`]: all taps
//!   then share one copy of the block.

use crate::Command;
use rusty_air_sdr_core::{
    AudioBlock, Complex32, Decode, Hz, ImageOut, ModeId, RxStatus, TableOut, TextOut,
};

/// Which events a tap wants (bits; combine with `|`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TapMask(pub u32);

impl TapMask {
    pub const NONE: TapMask = TapMask(0);
    /// [`TapEvent::Iq`]: every source block, at the source rate.
    pub const IQ: TapMask = TapMask(1);
    /// [`TapEvent::ChannelIq`]: every channel block, at the receiver rate.
    pub const CHANNEL_IQ: TapMask = TapMask(1 << 1);
    /// [`TapEvent::Spectrum`]: each new spectrum frame.
    pub const SPECTRUM: TapMask = TapMask(1 << 2);
    /// [`TapEvent::Decode`]: each decode (also the injected ones).
    pub const DECODES: TapMask = TapMask(1 << 3);
    /// [`TapEvent::Text`].
    pub const TEXT: TapMask = TapMask(1 << 4);
    /// [`TapEvent::Audio`]: the receiver's audio, before the volume.
    pub const AUDIO: TapMask = TapMask(1 << 5);
    /// [`TapEvent::Image`] and [`TapEvent::Table`].
    pub const PICTURES: TapMask = TapMask(1 << 6);
    /// [`TapEvent::Status`]: the receiver status after each block.
    pub const STATUS: TapMask = TapMask(1 << 7);
    /// [`TapEvent::Tuned`], [`TapEvent::Started`], [`TapEvent::Stopped`],
    /// [`TapEvent::EndOfInput`].
    pub const STATE: TapMask = TapMask(1 << 8);
    pub const ALL: TapMask = TapMask(u32::MAX);

    pub fn contains(self, other: TapMask) -> bool {
        self.0 & other.0 == other.0 && other.0 != 0
    }
}

impl std::ops::BitOr for TapMask {
    type Output = TapMask;
    fn bitor(self, rhs: TapMask) -> TapMask {
        TapMask(self.0 | rhs.0)
    }
}

/// Where the engine is tuned.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tuning {
    pub mode: ModeId,
    /// Centre frequency of the source, Hz.
    pub center: Hz,
    /// Offset of the channel from the centre, Hz.
    pub offset: Hz,
    /// Sample rate of the source, samples per second (0 when no source).
    pub source_rate: f64,
    /// Sample rate of the receiver's channel, samples per second.
    pub channel_rate: f64,
    /// Tune beside the DC spike: the radio is tuned this far below `center`
    /// (Hz; 0: not in use). The edge of the span on that side holds no real
    /// signal (see [`Tuning::valid_span`]).
    pub dc_shift: Hz,
}

impl Tuning {
    /// The part of the span that holds real signal (Hz from `center`, low
    /// and high). See [`valid_span`].
    pub fn valid_span(&self) -> (Hz, Hz) {
        valid_span(self.source_rate, self.dc_shift)
    }
}

/// The part of a span of `rate` that holds real signal when the radio is
/// tuned `dc_shift` Hz below the centre (tune beside the DC spike): Hz from
/// the centre, low and high. The samples are mixed back by the shift, thus
/// a band `|dc_shift|` wide at one edge holds the other edge of the radio's
/// capture (wrapped): a shift above 0 makes the top edge not valid, a
/// shift below 0 the bottom edge.
pub fn valid_span(rate: f64, dc_shift: Hz) -> (Hz, Hz) {
    let half = rate.max(0.0) / 2.0;
    let s = if dc_shift.is_finite() {
        dc_shift.clamp(-half, half)
    } else {
        0.0
    };
    (-half + (-s).max(0.0), half - s.max(0.0))
}

/// One thing the engine saw. The data is borrowed: copy it to keep it.
#[derive(Debug)]
pub enum TapEvent<'a> {
    /// A source block (DC = `tuning.center`), at `tuning.source_rate`.
    Iq {
        samples: &'a [Complex32],
        tuning: &'a Tuning,
    },
    /// The channel after the mixer and the resampler (DC = centre + offset),
    /// at `tuning.channel_rate`.
    ChannelIq {
        samples: &'a [Complex32],
        tuning: &'a Tuning,
    },
    /// Power spectrum in dBFS, DC in the middle.
    Spectrum {
        db: &'a [f32],
        tuning: &'a Tuning,
    },
    Decode(&'a Decode),
    Text(&'a TextOut),
    Audio(&'a AudioBlock),
    Image(&'a ImageOut),
    Table(&'a TableOut),
    Status(&'a RxStatus),
    /// The mode, the frequency or the rate changed (also after a source opens).
    Tuned(&'a Tuning),
    /// The engine started reading a source.
    Started,
    /// The engine stopped (by command or source error).
    Stopped,
    /// A file that does not loop ended (after the receiver's `flush`).
    EndOfInput,
}

impl TapEvent<'_> {
    /// The mask bit of this event.
    pub fn mask(&self) -> TapMask {
        match self {
            TapEvent::Iq { .. } => TapMask::IQ,
            TapEvent::ChannelIq { .. } => TapMask::CHANNEL_IQ,
            TapEvent::Spectrum { .. } => TapMask::SPECTRUM,
            TapEvent::Decode(_) => TapMask::DECODES,
            TapEvent::Text(_) => TapMask::TEXT,
            TapEvent::Audio(_) => TapMask::AUDIO,
            TapEvent::Image(_) | TapEvent::Table(_) => TapMask::PICTURES,
            TapEvent::Status(_) => TapMask::STATUS,
            TapEvent::Tuned(_) | TapEvent::Started | TapEvent::Stopped | TapEvent::EndOfInput => {
                TapMask::STATE
            }
        }
    }
}

/// Most commands one tap may ask for per event; more are dropped.
pub const MAX_TAP_COMMANDS: usize = 16;

/// What a tap may do back: ask the engine for commands (retune, change the
/// mode, a setting). The engine runs them after the event, in order.
#[derive(Debug, Default)]
pub struct TapCtx {
    pub(crate) commands: Vec<Command>,
    /// The shared copy of the samples of this event and the address of the
    /// samples it was made from (see [`TapCtx::share`]).
    pub(crate) shared: Option<(usize, std::sync::Arc<[Complex32]>)>,
}

impl TapCtx {
    /// Ask for a command. False when the tap asked for too many this event.
    pub fn send(&mut self, c: Command) -> bool {
        if self.commands.len() >= MAX_TAP_COMMANDS || matches!(c, Command::Shutdown) {
            return false;
        }
        self.commands.push(c);
        true
    }

    /// A copy of the `samples` of this event ([`TapEvent::Iq`] or
    /// [`TapEvent::ChannelIq`]) that the tap can keep or send to its
    /// thread. The engine makes one copy for each event: all taps that ask
    /// get the same block, so use this and not `samples.to_vec()`.
    pub fn share(&mut self, samples: &[Complex32]) -> std::sync::Arc<[Complex32]> {
        let at = samples.as_ptr() as usize;
        match &self.shared {
            Some((from, block)) if *from == at && block.len() == samples.len() => block.clone(),
            _ => {
                let block: std::sync::Arc<[Complex32]> = samples.into();
                self.shared = Some((at, block.clone()));
                block
            }
        }
    }
}

/// An extension of the engine (see the module text for the rules).
pub trait Tap: Send {
    /// Short name for error messages ("store", "recorder").
    fn name(&self) -> &str;
    /// The events this tap wants. The engine reads it when the tap is added
    /// and again before each block: a tap that is off can give a smaller
    /// mask (or [`TapMask::NONE`]) and is then not called. Must be quick
    /// (read an atomic flag; do not lock for long).
    fn wants(&self) -> TapMask;
    fn event(&mut self, ev: &TapEvent<'_>, ctx: &mut TapCtx);
}

/// The number of a tap, from [`crate::Engine::add_tap`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TapId(pub u64);

/// A tap that copies decodes into a bounded queue that another thread reads
/// (the commonest tap). When the queue is full the decode is dropped and
/// counted.
pub struct DecodeTap {
    name: String,
    tx: crossbeam_channel::Sender<Decode>,
    dropped: std::sync::Arc<std::sync::atomic::AtomicU64>,
}

impl DecodeTap {
    /// The tap and the receiving end of its queue (at most `cap` decodes).
    pub fn new(name: &str, cap: usize) -> (DecodeTap, crossbeam_channel::Receiver<Decode>) {
        let (tx, rx) = crossbeam_channel::bounded(cap.max(1));
        let tap = DecodeTap {
            name: name.to_owned(),
            tx,
            dropped: Default::default(),
        };
        (tap, rx)
    }

    /// The count of dropped decodes (shared; read it from any thread).
    pub fn dropped(&self) -> std::sync::Arc<std::sync::atomic::AtomicU64> {
        self.dropped.clone()
    }
}

impl Tap for DecodeTap {
    fn name(&self) -> &str {
        &self.name
    }
    fn wants(&self) -> TapMask {
        TapMask::DECODES
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        if let TapEvent::Decode(d) = ev
            && self.tx.try_send((*d).clone()).is_err()
        {
            self.dropped
                .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
    }
}

/// What a wideband receiver (the whole-span bank) decodes now: its best
/// locked channel. Given with [`DecodeInjector::report`]; the engine shows it
/// in [`crate::Snapshot::span`] and in the status while the tuned receiver
/// is not locked.
#[derive(Debug, Clone, Default)]
pub struct SpanStatus {
    /// Absolute frequency of the best locked channel, Hz.
    pub freq_hz: Hz,
    /// The status of the receiver of that channel.
    pub status: RxStatus,
    /// Channels whose receiver is locked now.
    pub locked: usize,
}

/// The last span report and when it came.
pub(crate) type SpanSlot =
    std::sync::Arc<std::sync::Mutex<Option<(std::time::Instant, SpanStatus)>>>;

/// Puts decodes from another thread (a wideband receiver, a network feed)
/// into the engine's decode stream: the UI, the CLI and the taps see them as
/// if the receiver made them. Cheap to clone. Never blocks.
#[derive(Clone)]
pub struct DecodeInjector {
    pub(crate) tx: crossbeam_channel::Sender<Decode>,
    pub(crate) span: SpanSlot,
}

impl DecodeInjector {
    /// False when the queue is full or the engine has ended (the decode is lost).
    pub fn send(&self, d: Decode) -> bool {
        self.tx.try_send(d).is_ok()
    }

    /// The status of the sender's best locked channel (None: no channel is
    /// locked). Send it after each block; a report older than
    /// [`crate::SPAN_STATUS_AGE`] is not shown.
    pub fn report(&self, s: Option<SpanStatus>) {
        let mut slot = self.span.lock().unwrap_or_else(|e| e.into_inner());
        *slot = s.map(|s| (std::time::Instant::now(), s));
    }
}

#[cfg(test)]
mod span_tests {
    use super::valid_span;

    #[test]
    fn the_wrapped_edge_is_not_valid() {
        assert_eq!(valid_span(1e6, 0.0), (-5e5, 5e5));
        assert_eq!(valid_span(1e6, 4e4), (-5e5, 4.6e5));
        assert_eq!(valid_span(1e6, -4e4), (-4.6e5, 5e5));
        assert_eq!(valid_span(1e6, f64::NAN), (-5e5, 5e5));
        assert_eq!(valid_span(0.0, 4e4), (0.0, 0.0));
    }
}
