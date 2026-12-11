// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn clip(i: i64, bytes: u64, pinned: bool) -> Clip {
    Clip {
        path: format!("/x/{i}.wav").into(),
        wall_start: i,
        bytes,
        pinned,
        ..Default::default()
    }
}

#[test]
fn policy() {
    let clips: Vec<Clip> = (1..=10).map(|i| clip(i * 86400, 1 << 20, i == 1)).collect();
    let mut d = clips_to_delete(
        &clips,
        ClipPolicy {
            keep_last: 3,
            ..Default::default()
        },
        0,
    );
    d.sort();
    assert_eq!(d, vec![1, 2, 3, 4, 5, 6]); // the pinned oldest one stays
    let d = clips_to_delete(
        &clips,
        ClipPolicy {
            keep_last: 0,
            max_age_days: 5,
            max_mb: 0,
        },
        11 * 86400,
    );
    assert_eq!(d.len(), 4); // days 2..5 (6 is exactly 5 days old)
    let d = clips_to_delete(
        &clips,
        ClipPolicy {
            keep_last: 0,
            max_age_days: 0,
            max_mb: 2,
        },
        0,
    );
    assert_eq!(d.len(), 7);
    assert_eq!(
        ClipPolicy {
            keep_last: 5000,
            max_age_days: 9999,
            max_mb: 1 << 30
        }
        .clamped(),
        ClipPolicy {
            keep_last: 1000,
            max_age_days: 3650,
            max_mb: 100_000
        }
    );
}

#[test]
fn ring_snapshot_and_save() {
    let r = ClipRing::new();
    let mut tap = r.tap();
    r.configure(1.0); // 48 000 frames
    let blk = rusty_air_sdr_core::AudioBlock {
        rate: 8000,
        channels: 1,
        samples: (0..8000).map(|i| (i % 100) as f32 / 1000.0).collect(),
    };
    let mut ctx = TapCtx::default();
    for _ in 0..8 {
        tap.event(&TapEvent::Audio(&blk), &mut ctx);
    }
    assert!(r.audio_seen());
    assert_eq!(r.rate(), 8000);
    assert_eq!(r.available_seconds(), 6.0); // the ring holds 48 000 frames
    let (pcm, rate) = r.snapshot(2.0, 1.0).unwrap();
    assert_eq!((pcm.len(), rate), (8000, 8000));
    assert_eq!(pcm[1], to_i16(0.001));
    assert!(r.snapshot(10.0, 7.0).is_none());
    assert!(r.snapshot(1.0, 2.0).is_none());
    let p = std::env::temp_dir().join(format!("rusty-air-sdr-clip-{}/c.wav", std::process::id()));
    assert_eq!(r.save(&p, 3.0).unwrap(), 3.0);
    let mut h = ClipHistory::new("fm");
    assert_eq!(h.scan_folder(p.parent().unwrap(), ""), 1);
    assert_eq!(h.clips()[0].seconds, 3.0);
    assert!(h.set_pinned(&p, true));
    assert!(!h.remove(&p, true, false));
    assert_eq!(h.save_pins().trim(), p.to_string_lossy());
    assert!(h.remove(&p, true, true));
    assert!(!p.exists());
    assert_eq!(h.scan_folder(p.parent().unwrap(), ""), 0);
    std::fs::remove_dir_all(p.parent().unwrap()).ok();
    r.configure(0.0);
    assert!(!r.enabled());
    tap.event(&TapEvent::Audio(&blk), &mut ctx);
    assert!(pcm_has_sound(&pcm, 64));
}
