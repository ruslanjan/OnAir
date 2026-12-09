// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

const FS: f64 = 2e6;

fn feed(rx: &mut SpecanReceiver, secs: f64, blk: usize) -> RxOutput {
    let mut g = SpecanGen::new(25.0);
    let mut x = vec![Complex32::default(); (FS * secs) as usize];
    g.generate(&mut x);
    let mut out = RxOutput::default();
    let mut last = RxOutput::default();
    for c in x.chunks(blk) {
        out.clear();
        rx.process(c, &mut out);
        if !out.tables.is_empty() {
            std::mem::swap(&mut out, &mut last);
        }
    }
    last
}

fn analyser() -> SpecanReceiver {
    let mut rx = SpecanReceiver::with_rate(FS);
    rx.set_tuning(100e6, 0.0);
    rx.set_param("rbw", "2000").unwrap();
    rx.set_param("vbw", "500").unwrap();
    rx.set_param("markers", "A and B").unwrap();
    rx.set_param("marker_a", &(CW1.0 * FS + 3.0 * 1953.125).to_string())
        .unwrap();
    rx.set_param("marker_b", &(CW2.0 * FS - 2.0 * 1953.125).to_string())
        .unwrap();
    rx.set_param("ch_centre", &(CARRIER.0 * FS).to_string())
        .unwrap();
    rx.set_param("ch_width", &(0.14 * FS).to_string()).unwrap();
    rx
}

#[test]
fn resolution_choice() {
    assert_eq!(pick_res(10e3, 10e6), (1024, 10e6 / 1024.0));
    assert_eq!(pick_res(1.0, 10e6).0, 65536);
    assert_eq!(pick_res(1e9, 10e6).0, 64);
    assert_eq!(pick_res(f64::NAN, 10e6).0, 64);
    assert_eq!(allocation_at(100.0).map(|b| b.name), Some("FM"));
    assert_eq!(allocation_at(433.92).map(|b| b.name), Some("ISM 433"));
    assert!(allocation_at(-1.0).is_none());
    let t = [0.0, -10.0, 5.0, f32::NAN, 1.0];
    assert_eq!(snap_to_peak(&t, 0.0, 1.0, 0.0, 5).unwrap().hz, 2.0);
    assert!(snap_to_peak(&t, 0.0, 1.0, 9.0, 5).is_none());
    assert!(snap_to_peak(&t, 0.0, 0.0, 1.0, 5).is_none());
}

/// Markers, delta, channel power and OBW of the test scene at 25 dB SNR (2 Msps).
#[test]
fn measures_the_scene() {
    let mut rx = analyser();
    let out = feed(&mut rx, 0.5, 4096);
    let r = rx.result().expect("a sweep");
    let bin = rx.bin_hz();
    assert!((bin - 1953.125).abs() < 1e-6);
    assert_eq!(r.frames_per_sweep, 4);
    // Hann scalloping is at most 1.42 dB
    let a = r.marker_a.expect("A");
    assert!((a.hz - CW1.0 * FS).abs() <= bin, "A at {}", a.hz);
    assert!(
        a.db as f64 <= CW1.1 + 0.3 && a.db as f64 > CW1.1 - 1.6,
        "A {}",
        a.db
    );
    let b = r.marker_b.expect("B");
    assert!((b.hz - CW2.0 * FS).abs() <= bin, "B at {}", b.hz);
    let dhz = b.hz - a.hz;
    assert!((dhz - (CW2.0 - CW1.0) * FS).abs() <= 2.0 * bin);
    assert!(
        ((b.db - a.db) as f64 + 10.0).abs() < 1.6,
        "delta {}",
        b.db - a.db
    );
    let ch = r.channel.as_ref().expect("channel");
    assert!(
        (ch.power_db - CARRIER.2).abs() < 0.5,
        "channel power {}",
        ch.power_db
    );
    let w = CARRIER.1 * FS;
    assert!((ch.obw_hz - w).abs() < 0.05 * w, "obw {}", ch.obw_hz);
    assert!((ch.obw_centre_hz - CARRIER.0 * FS).abs() < 0.02 * w);
    // the LO leak at DC is gone from the live trace
    let t = &rx.traces;
    let n = t.live.len();
    assert!(
        t.live[n / 2] < r.floor_db as f32 + 4.0,
        "dc {} floor {}",
        t.live[n / 2],
        r.floor_db
    );
    assert!(t.peak.iter().zip(&t.live).all(|(p, l)| p >= l));
    assert!(t.sweeps > 20);
    assert_eq!(out.tables.len(), 2);
    assert_eq!(out.tables[0].rows.len(), 4);
    assert!(out.images.iter().all(|i| i.is_valid()));
    assert!(out.tables[1].rows.iter().any(|r| r[1].contains("FM")));
}

#[test]
fn dc_spur_shows_without_removal() {
    let mut rx = analyser();
    rx.set_param("spurs", "false").unwrap();
    feed(&mut rx, 0.1, 4096);
    let t = &rx.traces;
    let n = t.live.len();
    assert!(
        (t.live[n / 2] as f64 - LO_LEAK_DB).abs() < 1.0,
        "dc {}",
        t.live[n / 2]
    );
    rx.set_param("reset_peak", "true").unwrap();
    assert_eq!(rx.traces.peak, rx.traces.live);
}

#[test]
fn block_sizes_agree() {
    let mut a = analyser();
    feed(&mut a, 0.1, 4096);
    for blk in [1, 37] {
        let mut b = analyser();
        feed(&mut b, 0.1, blk);
        assert_eq!(a.traces.live, b.traces.live);
        assert_eq!(a.traces.sweeps, b.traces.sweeps);
    }
}

#[test]
fn bad_input_and_settings() {
    let mut rx = SpecanReceiver::with_rate(FS);
    assert!(rx.set_param("rbw", "0").is_err());
    assert!(rx.set_param("markers", "C").is_err());
    assert!(rx.set_param("ch_width", "NaN").is_err());
    assert!(rx.set_param("rbw", "1").is_ok());
    assert!(rx.set_param("rbw", "1000000").is_ok());
    let mut out = RxOutput::default();
    let mut x = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
    x[7] = Complex32::new(1e30, 1e30);
    rx.process(&x, &mut out);
    rx.process(&[], &mut out);
    let _ = rx.status();
    rx.reset();
}
