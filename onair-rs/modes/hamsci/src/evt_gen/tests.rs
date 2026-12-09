// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::evt::{EvtEvent, EvtState};

fn run(kind: EvtKind, x: &[Complex32], rate: f64) -> (Vec<EvtEvent>, EvtState) {
    let mut m = EvtMonitor::new(kind, rate);
    let mut all = Vec::new();
    for c in x.chunks(65536) {
        m.feed(c);
        all.extend(m.take());
    }
    (all, m.st.clone())
}

fn count(v: &[EvtEvent], t: &str) -> usize {
    v.iter().filter(|e| e.kind == t).count()
}

#[test]
fn schumann_peaks_and_transients() {
    let o = GenOpt {
        seconds: 420.0,
        seed: 5,
        ..GenOpt::default()
    };
    let (ev, st) = run(EvtKind::Schumann, &schumann(200.0, &o, 7.83), 200.0);
    let found = st.peak_hz.iter().filter(|&&f| f > 0.0).count();
    assert!(found >= 4, "{:?}", st.peak_hz);
    assert!(
        (st.peak_hz[0] - 7.83).abs() < 0.8 && st.peak_hz[1] > 12.5 && st.peak_hz[1] < 15.7,
        "{:?}",
        st.peak_hz
    );
    assert!(ev.is_empty(), "{ev:?}");
    assert!(st.trend.len() >= 5);
    // background 6 dB up: the fundamental survives
    let o3 = GenOpt {
        noise_db: 6.0,
        seed: 7,
        ..o.clone()
    };
    let (_, s3) = run(EvtKind::Schumann, &schumann(200.0, &o3, 7.83), 200.0);
    assert!(
        s3.peak_hz[0] > 6.5 && s3.peak_hz[0] < 9.2,
        "{:?}",
        s3.peak_hz
    );
    let o4 = GenOpt {
        level: 2.0,
        seed: 8,
        seconds: 330.0,
        ..GenOpt::default()
    };
    let (ev, _) = run(EvtKind::Schumann, &schumann(200.0, &o4, 7.83), 200.0);
    let hit = [70.0, 130.0, 190.0, 250.0, 310.0]
        .iter()
        .filter(|&&t0| {
            ev.iter()
                .any(|e| e.kind == "transient" && (e.time_sec + 0.5 - t0).abs() < 3.0)
        })
        .count();
    assert!(hit >= 4, "{ev:?}");
}

#[test]
fn whistlers_and_tweeks() {
    let o = GenOpt {
        seconds: 45.0,
        seed: 11,
        ..GenOpt::default()
    };
    let wh = [8.0, 24.0];
    let tw = [5.0, 16.0, 33.0, 40.0];
    let (ev, _) = run(
        EvtKind::Whistler,
        &whistler(24000.0, &o, &wh, &tw, 60.0, 1800.0),
        24000.0,
    );
    let w = ev
        .iter()
        .filter(|e| {
            e.kind == "whistler"
                && wh
                    .iter()
                    .any(|t0| (e.time_sec - (t0 + 60.0 / 4000f64.sqrt())).abs() < 0.2)
                && (e.aux1 / 60.0 - 1.0).abs() < 0.2
        })
        .count();
    let tk = ev
        .iter()
        .filter(|e| {
            e.kind == "tweek"
                && tw.iter().any(|t0| (e.time_sec - t0).abs() < 0.08)
                && e.freq_hz > 1650.0
                && e.freq_hz < 2150.0
        })
        .count();
    assert!(w >= 2 && tk >= 3 && ev.len() <= 7, "{ev:?}");
    let (e0, _) = run(
        EvtKind::Whistler,
        &whistler(24000.0, &o, &[], &[], 60.0, 1800.0),
        24000.0,
    );
    assert_eq!(count(&e0, "whistler") + count(&e0, "tweek"), 0, "{e0:?}");
}

#[test]
fn eme_echoes() {
    let tx = [10.0, 20.0, 30.0, 40.0];
    let o = GenOpt {
        seconds: 56.0,
        seed: 21,
        offset_hz: 15.0,
        drift_hz: 10.0,
        ..GenOpt::default()
    };
    let (ev, st) = run(
        EvtKind::Eme,
        &eme(8000.0, &o, &tx, 1.5, 2.55, 120.0, 4.0, 12.0),
        8000.0,
    );
    let echoes: Vec<_> = ev.iter().filter(|e| e.kind == "echo").collect();
    assert!(echoes.len() >= 3 && echoes.len() <= 4, "{ev:?}");
    for e in &echoes {
        assert!(
            (e.aux1 - 2.55).abs() < 0.08
                && (e.freq_hz - 120.0).abs() < 12.0
                && e.aux2 >= 3.0
                && e.aux2 <= 40.0,
            "{e:?}"
        );
    }
    assert_eq!(st.tx_pulses, 4);
    let o0 = GenOpt {
        seed: 22,
        ..o.clone()
    };
    let (ev0, _) = run(
        EvtKind::Eme,
        &eme(8000.0, &o0, &tx, 1.5, 2.55, 120.0, 4.0, -60.0),
        8000.0,
    );
    assert!(ev0.is_empty(), "{ev0:?}");
}

fn bursts(rate: f64, o: GenOpt, at: Vec<f64>, len: f64, drift: f64, bw: f64) -> Vec<Complex32> {
    let n = (o.seconds * rate) as usize;
    let mut g = BurstSignal::new(rate, o, at, len, drift, bw);
    let mut x = vec![Complex32::default(); n];
    g.fill(&mut x);
    x
}

#[test]
fn jove_and_callisto() {
    let r = 250_000.0;
    let o = GenOpt {
        seconds: 45.0,
        seed: 31,
        drift_hz: 1.0,
        ..GenOpt::default()
    };
    let mut x = bursts(r, o.clone(), vec![12.0, 28.0], 1.5, 0.0, 200e3);
    for (i, v) in x.iter_mut().enumerate() {
        let t = i as f64 / r;
        if t.rem_euclid(7.0) < 1.0 {
            let ph = 2.0 * PI * (60e3 * t).fract();
            *v += c32(0.4 * ph.cos(), 0.4 * ph.sin());
        }
    }
    let (ev, _) = run(EvtKind::Jove, &x, r);
    assert_eq!(ev.len(), 2, "{ev:?}");
    for (e, t0) in ev.iter().zip([12.0, 28.0]) {
        assert!(
            (e.time_sec - t0).abs() < 0.6 && (e.dur_sec - 1.5).abs() < 0.5 && e.peak_db > 3.0,
            "{e:?}"
        );
    }
    let (e3, _) = run(
        EvtKind::Jove,
        &bursts(r, o.clone(), vec![], 1.5, 0.0, 200e3),
        r,
    );
    assert!(e3.is_empty(), "{e3:?}");
    let o3 = GenOpt {
        level: 8.0,
        seed: 33,
        offset_hz: -50e3,
        drift_hz: 0.0,
        ..o
    };
    let (e4, _) = run(
        EvtKind::Callisto,
        &bursts(r, o3, vec![15.0], 2.5, 40e3, 60e3),
        r,
    );
    assert_eq!(e4.len(), 1, "{e4:?}");
    assert!(
        e4[0].kind == "drifting burst"
            && e4[0].aux1 > 15e3
            && e4[0].aux1 < 70e3
            && (e4[0].time_sec - 15.0).abs() < 0.8,
        "{e4:?}"
    );
}

#[test]
fn beacon_openings() {
    for (spread, flutter, level, want) in [
        (0.0, 0.0, 20.0, "steady carrier"),
        (150.0, 0.0, 28.0, "Doppler-spread"),
        (0.0, 6.0, 28.0, "fluttering"),
    ] {
        let o = GenOpt {
            seconds: 90.0,
            seed: 41,
            offset_hz: 60.0,
            drift_hz: 8.0,
            level,
            ..GenOpt::default()
        };
        let (ev, _) = run(
            EvtKind::Aurora,
            &beacon(8000.0, &o, &[20.0], 30.0, spread, flutter),
            8000.0,
        );
        assert_eq!(ev.len(), 1, "{want}: {ev:?}");
        assert!(
            (ev[0].time_sec - 20.0).abs() < 4.0 && (ev[0].dur_sec - 30.0).abs() < 8.0,
            "{ev:?}"
        );
        assert!(ev[0].note.contains(want), "{want}: {}", ev[0].note);
    }
    let o = GenOpt {
        seconds: 120.0,
        seed: 42,
        ..GenOpt::default()
    };
    let (ev, _) = run(
        EvtKind::Aurora,
        &beacon(8000.0, &o, &[], 30.0, 0.0, 0.0),
        8000.0,
    );
    assert!(ev.is_empty(), "{ev:?}");
}
