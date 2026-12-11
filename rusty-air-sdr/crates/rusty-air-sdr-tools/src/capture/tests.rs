// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Capture tests: the tap, the buffer, the clip length and the file round trip.

use super::*;
#[cfg(feature = "engine")]
use rusty_air_sdr_core::ModeId;

#[cfg(feature = "engine")]
fn tuning(rate: f64) -> Tuning {
    Tuning {
        mode: ModeId("fm"),
        center: 100e6,
        offset: 25e3,
        source_rate: rate,
        channel_rate: rate / 10.0,
        dc_shift: 0.0,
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
    let dir = std::env::temp_dir().join(format!("rusty-air-sdr-tools-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join("clip.sigmf-data");
    let clip = IqClip {
        samples: (0..5000)
            .map(|i| Cf::new(i as f32 / 5000.0, -0.25))
            .collect(),
        rate: 250_000.0,
        center: 433.92e6,
        label: "test".into(),
        kind: None,
    };
    save_sigmf(&p, &clip).unwrap();
    let back = load_file(&p, 4000, 100).unwrap();
    assert_eq!(back.samples.len(), 4000);
    assert_eq!(back.rate, 250_000.0);
    assert_eq!(back.center, 433.92e6);
    assert!((back.samples[0].re - 100.0 / 5000.0).abs() < 1e-6);
    let _ = std::fs::remove_dir_all(&dir);
}

/// F31: two seconds of the channel after the mixer are two seconds at the
/// channel rate (36 kS/s: 72 000 samples), not at the source rate (2 MS/s:
/// 4 000 000 samples, 111 s of channel).
#[cfg(feature = "engine")]
#[test]
fn seconds_follow_the_rate_of_the_tap() {
    let t = Tuning {
        channel_rate: 36_000.0,
        dc_shift: 0.0,
        ..tuning(2e6)
    };
    for (kind, want) in [
        (CaptureKind::Channel, 72_000),
        (CaptureKind::Source, 4_000_000),
    ] {
        let mut buf = CaptureBuffer::new(1000);
        let mut tap = buf.tap();
        let mut ctx = TapCtx::default();
        buf.arm_seconds(kind, 2.0, 10_000_000);
        let block = vec![Cf::new(0.1, 0.0); 20_000];
        let mut full = false;
        for _ in 0..250 {
            tap.event(
                &TapEvent::Iq {
                    samples: &block,
                    tuning: &t,
                },
                &mut ctx,
            );
            tap.event(
                &TapEvent::ChannelIq {
                    samples: &block,
                    tuning: &t,
                },
                &mut ctx,
            );
            full |= buf.pump();
        }
        assert!(full, "{kind:?}");
        let c = buf.clip();
        assert_eq!(c.samples.len(), want, "{kind:?}");
        assert!(
            (c.duration() - 2.0).abs() < 1e-9,
            "{kind:?} {}",
            c.duration()
        );
        assert_eq!(buf.max_samples(), want);
    }
    assert_eq!(samples_for(2.0, 36_000.0, 1000), 1000);
    assert_eq!(samples_for(f64::NAN, 36_000.0, 1000), 1);
}

/// B14: a source capture armed while a channel capture runs gives a source
/// clip; a channel block still in the queue does not go into it.
#[cfg(feature = "engine")]
#[test]
fn new_kind_restarts_the_clip() {
    let mut buf = CaptureBuffer::new(1000);
    let mut tap = buf.tap();
    let t = tuning(1e6);
    let mut ctx = TapCtx::default();
    let block = vec![Cf::new(0.5, 0.0); 100];
    buf.arm(CaptureKind::Channel);
    tap.event(
        &TapEvent::ChannelIq {
            samples: &block,
            tuning: &t,
        },
        &mut ctx,
    );
    buf.pump();
    assert_eq!(buf.clip().kind, Some(CaptureKind::Channel));
    buf.arm(CaptureKind::Source);
    // the tap read the old kind before the change: its block is late
    buf.tx
        .try_send(Block {
            kind: CaptureKind::Channel,
            samples: block.clone(),
            rate: 1e5,
            center: 100.025e6,
        })
        .unwrap();
    tap.event(
        &TapEvent::Iq {
            samples: &block,
            tuning: &t,
        },
        &mut ctx,
    );
    buf.pump();
    let c = buf.clip();
    assert_eq!(c.kind, Some(CaptureKind::Source));
    assert_eq!(c.samples.len(), 100);
    assert_eq!(c.rate, 1e6);
    assert_eq!(c.center, 100e6);
    assert!(c.full_band_note().is_none());
    assert!(c.label.starts_with("source"));
}

/// B16: a channel clip has a note for the tools that need the full band.
#[test]
fn channel_clip_has_a_full_band_note() {
    let mut c = IqClip {
        kind: Some(CaptureKind::Channel),
        ..IqClip::default()
    };
    assert!(c.full_band_note().is_some());
    c.kind = Some(CaptureKind::Source);
    assert!(c.full_band_note().is_none());
    c.kind = None;
    assert!(c.full_band_note().is_none());
}
