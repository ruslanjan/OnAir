// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! IQ capture for the tools: an engine tap that copies source or channel
//! blocks into a bounded queue while it is armed, and the buffer that takes
//! them on another thread and keeps at most a set number of samples. Also
//! the loading of a clip from an IQ file.
//!
//! The tap never blocks: when the queue is full the block is dropped and
//! counted. When nothing is armed the tap copies nothing.

use crate::util::Cf;
use crossbeam_channel::{Receiver, Sender, TrySendError};
use onair_core::{Hz, Source};
#[cfg(feature = "engine")]
use onair_engine::{Tap, TapCtx, TapEvent, TapMask, Tuning};
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};

/// Blocks that the queue between the tap and the buffer holds.
pub const QUEUE_BLOCKS: usize = 256;

/// Which IQ the tap copies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CaptureKind {
    /// The source blocks, at the source rate (DC = the centre frequency).
    Source,
    /// The channel after the mixer and resampler (DC = centre + offset).
    Channel,
}

/// A captured stretch of IQ and where it came from.
#[derive(Debug, Clone, Default)]
pub struct IqClip {
    pub samples: Vec<Cf>,
    /// Samples per second.
    pub rate: f64,
    /// The frequency at DC, Hz (0 when unknown).
    pub center: Hz,
    /// A short text: where the clip came from.
    pub label: String,
}

impl IqClip {
    pub fn duration(&self) -> f64 {
        if self.rate > 0.0 {
            self.samples.len() as f64 / self.rate
        } else {
            0.0
        }
    }
}

/// One block from the tap.
struct Block {
    samples: Vec<Cf>,
    rate: f64,
    center: Hz,
}

/// State that the tap and the buffer share.
#[derive(Debug, Default)]
pub struct CaptureShared {
    armed: AtomicBool,
    kind: AtomicU8,
    dropped: AtomicU64,
    copied: AtomicU64,
}

impl CaptureShared {
    pub fn kind(&self) -> CaptureKind {
        if self.kind.load(Ordering::Relaxed) == 1 {
            CaptureKind::Channel
        } else {
            CaptureKind::Source
        }
    }
    /// Blocks the tap dropped because the queue was full.
    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
    /// Samples the tap copied.
    pub fn copied(&self) -> u64 {
        self.copied.load(Ordering::Relaxed)
    }
    pub fn armed(&self) -> bool {
        self.armed.load(Ordering::Relaxed)
    }
}

/// The engine side: add it with `EngineHost::add_tap`.
pub struct CaptureTap {
    shared: Arc<CaptureShared>,
    tx: Sender<Block>,
}

#[cfg(feature = "engine")]
impl Tap for CaptureTap {
    fn name(&self) -> &str {
        "tools capture"
    }
    fn wants(&self) -> TapMask {
        TapMask::IQ | TapMask::CHANNEL_IQ
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        if !self.shared.armed.load(Ordering::Relaxed) {
            return;
        }
        let kind = self.shared.kind();
        let (samples, tuning, center): (&[Cf], &Tuning, Hz) = match (ev, kind) {
            (TapEvent::Iq { samples, tuning }, CaptureKind::Source) => {
                (samples, tuning, tuning.center)
            }
            (TapEvent::ChannelIq { samples, tuning }, CaptureKind::Channel) => {
                (samples, tuning, tuning.center + tuning.offset)
            }
            _ => return,
        };
        let rate = match kind {
            CaptureKind::Source => tuning.source_rate,
            CaptureKind::Channel => tuning.channel_rate,
        };
        if samples.is_empty() || rate <= 0.0 {
            return;
        }
        let b = Block {
            samples: samples.to_vec(),
            rate,
            center,
        };
        match self.tx.try_send(b) {
            Ok(()) => {
                self.shared
                    .copied
                    .fetch_add(samples.len() as u64, Ordering::Relaxed);
            }
            Err(TrySendError::Full(_)) | Err(TrySendError::Disconnected(_)) => {
                self.shared.dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

/// The receiving side: keeps at most `max_samples` samples. Call
/// [`CaptureBuffer::pump`] often (each UI frame is enough: it only moves
/// blocks).
pub struct CaptureBuffer {
    shared: Arc<CaptureShared>,
    rx: Receiver<Block>,
    tx: Sender<Block>,
    max_samples: usize,
    /// Keep the newest samples (a ring) instead of stopping when full.
    pub ring: bool,
    clip: IqClip,
}

impl CaptureBuffer {
    pub fn new(max_samples: usize) -> CaptureBuffer {
        let (tx, rx) = crossbeam_channel::bounded(QUEUE_BLOCKS);
        CaptureBuffer {
            shared: Arc::new(CaptureShared::default()),
            rx,
            tx,
            max_samples: max_samples.max(1),
            ring: false,
            clip: IqClip::default(),
        }
    }

    /// A new tap for a new engine (the old one goes with the old engine).
    pub fn tap(&self) -> CaptureTap {
        CaptureTap {
            shared: self.shared.clone(),
            tx: self.tx.clone(),
        }
    }

    pub fn shared(&self) -> &CaptureShared {
        &self.shared
    }

    pub fn max_samples(&self) -> usize {
        self.max_samples
    }

    pub fn set_max_samples(&mut self, n: usize) {
        self.max_samples = n.max(1);
        let len = self.clip.samples.len();
        if len > self.max_samples {
            self.clip.samples.drain(..len - self.max_samples);
        }
    }

    /// Clear the buffer and start copying.
    pub fn arm(&mut self, kind: CaptureKind) {
        while self.rx.try_recv().is_ok() {}
        self.clip = IqClip::default();
        self.shared.kind.store(
            if kind == CaptureKind::Channel { 1 } else { 0 },
            Ordering::Relaxed,
        );
        self.shared.armed.store(true, Ordering::Relaxed);
    }

    /// Stop copying (what is in the queue is still taken by `pump`).
    pub fn stop(&mut self) {
        self.shared.armed.store(false, Ordering::Relaxed);
    }

    /// Move the queued blocks into the buffer. Returns true when the buffer
    /// became full in this call (and the capture stopped, if not a ring).
    pub fn pump(&mut self) -> bool {
        let mut filled = false;
        while let Ok(b) = self.rx.try_recv() {
            if !self.shared.armed() && self.clip.samples.len() >= self.max_samples {
                continue;
            }
            // a new rate or frequency starts a new clip
            if !self.clip.samples.is_empty()
                && (b.rate != self.clip.rate || b.center != self.clip.center)
            {
                self.clip.samples.clear();
            }
            self.clip.rate = b.rate;
            self.clip.center = b.center;
            let room = self.max_samples - self.clip.samples.len().min(self.max_samples);
            if self.ring {
                self.clip.samples.extend_from_slice(&b.samples);
                let len = self.clip.samples.len();
                if len > self.max_samples {
                    self.clip.samples.drain(..len - self.max_samples);
                }
            } else {
                let n = room.min(b.samples.len());
                self.clip.samples.extend_from_slice(&b.samples[..n]);
                if self.clip.samples.len() >= self.max_samples && self.shared.armed() {
                    self.stop();
                    filled = true;
                }
            }
        }
        filled
    }

    /// Samples held now.
    pub fn len(&self) -> usize {
        self.clip.samples.len()
    }

    pub fn is_empty(&self) -> bool {
        self.clip.samples.is_empty()
    }

    /// A copy of what is held.
    pub fn clip(&self) -> IqClip {
        let mut c = self.clip.clone();
        c.label = format!(
            "{} capture, {} samples at {:.0} S/s",
            match self.shared.kind() {
                CaptureKind::Source => "source",
                CaptureKind::Channel => "channel",
            },
            c.samples.len(),
            c.rate
        );
        c
    }
}

/// Read at most `max_samples` samples of an IQ file (raw, WAV or SigMF; see
/// `onair_source::probe`), starting `skip` samples in.
pub fn load_file(path: &Path, max_samples: usize, skip: u64) -> Result<IqClip, String> {
    let opts = onair_source::FileOptions::default();
    let mut src = onair_source::IqFileSource::open(path, &opts).map_err(|e| e.to_string())?;
    let rate = src.sample_rate();
    let center = src.center_frequency();
    let mut out = Vec::with_capacity(max_samples.min(1 << 24));
    let mut buf = vec![Cf::new(0.0, 0.0); 65536];
    let mut skipped = 0u64;
    let mut idle = 0;
    while out.len() < max_samples {
        match src.read(&mut buf) {
            Ok(0) => {
                idle += 1;
                if idle > 1000 {
                    break;
                }
            }
            Ok(n) => {
                idle = 0;
                let mut s = &buf[..n];
                if skipped < skip {
                    let k = ((skip - skipped) as usize).min(n);
                    skipped += k as u64;
                    s = &s[k..];
                }
                let k = s.len().min(max_samples - out.len());
                out.extend_from_slice(&s[..k]);
            }
            Err(_) => break,
        }
    }
    Ok(IqClip {
        samples: out,
        rate,
        center,
        label: path
            .file_name()
            .map(|f| f.to_string_lossy().into_owned())
            .unwrap_or_default(),
    })
}

/// Write a clip as a cf32 file with a SigMF meta file next to it (`path`
/// is the data file, `*.sigmf-data`).
pub fn save_sigmf(path: &Path, clip: &IqClip) -> Result<(), String> {
    let mut w = onair_source::IqWriter::create(path, onair_source::IqFormat::CF32)
        .map_err(|e| e.to_string())?;
    w.write(&clip.samples).map_err(|e| e.to_string())?;
    w.finish().map_err(|e| e.to_string())?;
    let meta = path.with_extension("sigmf-meta");
    onair_source::write_sigmf_meta(
        &meta,
        onair_source::IqFormat::CF32,
        clip.rate,
        (clip.center > 0.0).then_some(clip.center),
        Some(&clip.label),
    )
    .map_err(|e| e.to_string())?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[cfg(feature = "engine")]
    use onair_core::ModeId;

    #[cfg(feature = "engine")]
    fn tuning(rate: f64) -> Tuning {
        Tuning {
            mode: ModeId("fm"),
            center: 100e6,
            offset: 25e3,
            source_rate: rate,
            channel_rate: rate / 10.0,
        }
    }

    #[cfg(feature = "engine")]
    #[test]
    fn copies_only_when_armed_and_stops_when_full() {
        let mut buf = CaptureBuffer::new(1000);
        let mut tap = buf.tap();
        let t = tuning(1e6);
        let block = vec![Cf::new(1.0, 0.0); 300];
        let mut ctx = TapCtx::default();
        tap.event(
            &TapEvent::Iq {
                samples: &block,
                tuning: &t,
            },
            &mut ctx,
        );
        buf.pump();
        assert_eq!(buf.len(), 0);
        buf.arm(CaptureKind::Source);
        for _ in 0..5 {
            tap.event(
                &TapEvent::Iq {
                    samples: &block,
                    tuning: &t,
                },
                &mut ctx,
            );
            // channel blocks are not wanted now
            tap.event(
                &TapEvent::ChannelIq {
                    samples: &block,
                    tuning: &t,
                },
                &mut ctx,
            );
        }
        assert!(buf.pump());
        assert_eq!(buf.len(), 1000);
        assert!(!buf.shared().armed());
        let c = buf.clip();
        assert_eq!(c.rate, 1e6);
        assert_eq!(c.center, 100e6);
    }

    #[cfg(feature = "engine")]
    #[test]
    fn full_queue_drops_and_counts() {
        let mut buf = CaptureBuffer::new(10_000_000);
        let mut tap = buf.tap();
        let t = tuning(1e6);
        let block = vec![Cf::new(0.5, 0.5); 16];
        let mut ctx = TapCtx::default();
        buf.arm(CaptureKind::Channel);
        for _ in 0..QUEUE_BLOCKS + 10 {
            tap.event(
                &TapEvent::ChannelIq {
                    samples: &block,
                    tuning: &t,
                },
                &mut ctx,
            );
        }
        assert_eq!(buf.shared().dropped(), 10);
        buf.pump();
        assert_eq!(buf.len(), QUEUE_BLOCKS * 16);
        assert_eq!(buf.clip().center, 100e6 + 25e3);
    }

    #[cfg(feature = "engine")]
    #[test]
    fn ring_keeps_the_newest() {
        let mut buf = CaptureBuffer::new(100);
        buf.ring = true;
        let mut tap = buf.tap();
        let t = tuning(1e6);
        let mut ctx = TapCtx::default();
        buf.arm(CaptureKind::Source);
        for k in 0..10 {
            let block = vec![Cf::new(k as f32, 0.0); 30];
            tap.event(
                &TapEvent::Iq {
                    samples: &block,
                    tuning: &t,
                },
                &mut ctx,
            );
        }
        buf.pump();
        assert_eq!(buf.len(), 100);
        assert_eq!(buf.clip().samples[99].re, 9.0);
        assert!(buf.shared().armed());
    }

    #[test]
    fn file_round_trip() {
        let dir = std::env::temp_dir().join(format!("onair-tools-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("clip.sigmf-data");
        let clip = IqClip {
            samples: (0..5000)
                .map(|i| Cf::new(i as f32 / 5000.0, -0.25))
                .collect(),
            rate: 250_000.0,
            center: 433.92e6,
            label: "test".into(),
        };
        save_sigmf(&p, &clip).unwrap();
        let back = load_file(&p, 4000, 100).unwrap();
        assert_eq!(back.samples.len(), 4000);
        assert_eq!(back.rate, 250_000.0);
        assert_eq!(back.center, 433.92e6);
        assert!((back.samples[0].re - 100.0 / 5000.0).abs() < 1e-6);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
