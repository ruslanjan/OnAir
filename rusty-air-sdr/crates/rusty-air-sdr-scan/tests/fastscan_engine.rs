// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The scan tap in a real engine, on the simulated radio ("bandsim").

use rusty_air_sdr_core::{ModeId, SourceKind};
use rusty_air_sdr_engine::{Command, Engine, EngineConfig};
use rusty_air_sdr_scan::fastscan::{FastScanStart, FastScanTap, radio_for_source};
use std::time::{Duration, Instant};

#[test]
fn engine_sweep_on_the_simulated_radio() {
    let source = SourceKind::Device {
        driver: "bandsim".into(),
        args: "signals=401.0:-30/405.5:-35/409.2:-32, center=380, noise=-80".into(),
    };
    let cfg = EngineConfig {
        source: source.clone(),
        mode: ModeId("fm"),
        audio: false,
        unpaced: true,
        ..EngineConfig::default()
    };
    let engine = Engine::spawn(cfg, true);
    let (tap, h) = FastScanTap::new();
    engine.add_tap(Box::new(tap)).unwrap();
    let mut s = FastScanStart::bands("400-410", radio_for_source(&source));
    s.profile.min_dur_s = 0.0;
    s.max_passes = 2;
    // wait for the source, then start
    let t0 = Instant::now();
    while engine.snapshot().sample_rate <= 0.0 && t0.elapsed() < Duration::from_secs(10) {
        std::thread::sleep(Duration::from_millis(10));
    }
    let before = engine.snapshot().center;
    assert!(h.start(s));
    let mut snap = h.snapshot();
    let t0 = Instant::now();
    while t0.elapsed() < Duration::from_secs(60) {
        std::thread::sleep(Duration::from_millis(20));
        snap = h.snapshot();
        if snap.pass >= 1 && !snap.running {
            break;
        }
    }
    assert!(
        !snap.running,
        "the scan did not end: {:?} {}",
        snap.phase, snap.note
    );
    assert!(!snap.fixed_source);
    let plan = snap.plan.unwrap();
    assert!(plan.hops >= 3);
    for f in [401.0e6, 405.5e6, 409.2e6] {
        assert!(
            snap.channels
                .iter()
                .any(|c| c.reliable() && (c.hit.freq_hz - f).abs() <= plan.bin_hz),
            "{f}: {:?}",
            snap.channels
                .iter()
                .map(|c| c.hit.freq_hz)
                .collect::<Vec<_>>()
        );
    }
    std::thread::sleep(Duration::from_millis(100));
    assert!((engine.snapshot().center - before).abs() < 1.0);
    engine.send(Command::Shutdown);
}
