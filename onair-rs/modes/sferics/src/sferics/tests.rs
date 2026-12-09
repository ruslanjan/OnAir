// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn run(c: GenConfig, secs: f64, block: usize) -> (SfericsRx, SfericsGen, Vec<f64>) {
    let mut g = SfericsGen::new(RATE, c);
    let mut rx = SfericsRx::new(RATE);
    let total = (secs * RATE) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut times = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        for d in &out.decodes {
            let t = d.fields.iter().find(|f| f.0 == "time_s").unwrap();
            times.push(t.1.parse::<f64>().unwrap());
        }
        for i in &out.images {
            assert!(i.is_valid());
        }
        done += n;
    }
    (rx, g, times)
}

/// Strikes of the truth that are found (within 1 ms), and false strikes.
fn score(truth: &[(f64, f64)], got: &[f64], until: f64) -> (usize, usize, usize) {
    let truth: Vec<f64> = truth
        .iter()
        .map(|t| t.0)
        .filter(|&t| t > 0.6 && t < until - 0.6)
        .collect();
    let found = truth
        .iter()
        .filter(|&&t| got.iter().any(|&g| (g - t).abs() < 1e-3))
        .count();
    let false_ = got
        .iter()
        .filter(|&&g| g > 0.6 && g < until - 0.6)
        .filter(|&&g| !truth.iter().any(|&t| (g - t).abs() < 1e-3))
        .count();
    (truth.len(), found, false_)
}

#[test]
fn storm_counts_strikes_at_30_db() {
    let (rx, g, times) = run(GenConfig::default(), 12.0, 4096);
    let (n, found, false_) = score(&g.truth, &times, 12.0);
    assert!(n > 8, "{n}");
    assert_eq!(found, n, "{times:?} {:?}", g.truth);
    assert_eq!(false_, 0);
    assert!(rx.det.flashes > 0 && rx.det.flashes <= rx.det.strikes);
}

#[test]
fn storm_at_18_db_with_offset() {
    // strikes 10 .. 18 dB peak over the noise; the 32 us smoothing takes about 3 dB off the peak of a 40 us
    // sferic, so the strikes of 13 dB and more cross the 10 dB threshold
    let c = GenConfig {
        snr_db: 18.0,
        cfo_hz: 12_345.0,
        seed: 3,
        ..GenConfig::default()
    };
    let (_rx, g, times) = run(c, 12.0, 4096);
    let strong: Vec<(f64, f64)> = g.truth.iter().copied().filter(|t| t.1 >= 13.5).collect();
    let (n, found, _) = score(&strong, &times, 12.0);
    assert!(n >= 5, "{n}");
    assert!(found * 10 >= n * 9, "{found} of {n}");
    // every detection is a real strike (of any strength)
    let (_, _, false_) = score(&g.truth, &times, 12.0);
    assert_eq!(false_, 0);
}

#[test]
fn noise_only_gives_no_strike() {
    let c = GenConfig {
        scene: Scene::Quiet,
        ..GenConfig::default()
    };
    let (rx, _, times) = run(c, 6.0, 4096);
    assert!(times.is_empty(), "{times:?}");
    assert!(rx.det.floor_db().is_some());
}

#[test]
fn mains_train_is_ignored() {
    for mains60 in [false, true] {
        let c = GenConfig {
            scene: Scene::StormAndMains,
            mains60,
            ..GenConfig::default()
        };
        let (rx, g, times) = run(c, 10.0, 4096);
        assert!(rx.det.mains_active());
        assert!(rx.det.mains as f64 > 0.8 * g.mains_placed as f64 - 150.0);
        let (n, found, _) = score(&g.truth, &times, 10.0);
        assert!(found * 10 >= n * 7, "{found} of {n}");
        // nearly all counted impulses are real strikes
        assert!(
            times.len() <= g.truth.len() + 20,
            "{} {}",
            times.len(),
            g.truth.len()
        );
    }
}

#[test]
fn block_sizes_give_the_same_strikes() {
    let a = run(GenConfig::default(), 4.0, 4096).2;
    let b = run(GenConfig::default(), 4.0, 37).2;
    let c = run(GenConfig::default(), 1.2, 1).2;
    assert!(!a.is_empty());
    assert_eq!(a, b);
    assert_eq!(&a[..c.len()], &c[..]);
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = SfericsRx::new(RATE);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(9);
    let v: Vec<Complex32> = (0..300_000)
        .map(|i| match i % 7 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, 1e30),
            _ => Complex32::new(r.gauss() as f32 * 1e6, 0.0),
        })
        .collect();
    rx.process(&v, &mut out);
    rx.set_param("threshold_db", "15").unwrap();
    assert!(rx.set_param("threshold_db", "99").is_err());
    assert!(rx.set_param("nope", "1").is_err());
    let _ = rx.status();
    rx.reset();
}

#[test]
fn storm_trend() {
    let mut s = StormTrend::default();
    // five minutes of weak strikes then five of strong, more frequent ones: approaching
    for i in 0..20 {
        s.add(f64::from(i) * 15.0, 12.0);
    }
    for i in 0..40 {
        s.add(300.0 + f64::from(i) * 7.0, 20.0);
    }
    assert_eq!(s.update(600.0), StormPhase::Approaching);
    let mut r = StormTrend::default();
    for i in 0..40 {
        r.add(f64::from(i) * 7.0, 20.0);
    }
    for i in 0..10 {
        r.add(300.0 + f64::from(i) * 30.0, 12.0);
    }
    assert_eq!(r.update(600.0), StormPhase::Receding);
    assert_eq!(StormTrend::default().update(10.0), StormPhase::None);
}
