// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the passive radar window: the simulator runs, the window draws.

use super::radar::{RadarPanel, SourceKind};
use super::tests::{draw, temp_dir};
use crate::panels::Panel;
use rusty_air_sdr_core::Station;

#[test]
fn simulator_gives_frames_and_the_window_draws() {
    let dir = temp_dir("radar");
    let mut p = RadarPanel::new(dir.clone());
    p.load(r#"{"tx_lat": 54.9, "tx_lon": 25.5}"#);
    assert_eq!(p.s.source, SourceKind::Simulator);
    p.start(false);
    assert!(p.running());
    let t0 = std::time::Instant::now();
    while p.frames < 6 && t0.elapsed().as_secs() < 120 {
        std::thread::sleep(std::time::Duration::from_millis(20));
        p.poll();
    }
    assert!(p.frames >= 6, "{}", p.status);
    let f = p.last.as_ref().unwrap();
    assert!(f.res.caf.nr > 0 && f.res.cancel_db > 10.0, "{}", f.res.cancel_db);
    assert_eq!(p.fall.len() as u64, p.frames.min(160));
    let st = Station { callsign: String::new(), position: Some((54.7, 25.3)), altitude_m: 0.0 };
    draw(&mut p, &st);
    p.stop_run();
    assert!(!p.running());
    draw(&mut p, &Station::default());
    // A missing file: the run does not start, the status says why.
    p.s.source = SourceKind::OneFile;
    p.s.file_a = dir.join("none.cf32").display().to_string();
    p.start(false);
    assert!(!p.running() && p.status.starts_with("Cannot open"), "{}", p.status);
    let saved = p.save().unwrap();
    assert!(saved.contains("OneFile"));
}
