// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::Rng;

/// A tone at `f_true` absolute, seen by a radio with `ppm` error tuned to
/// `center`: it shows at f_true / (1 + ppm 1e-6) - center in baseband.
fn radio_tone(n: usize, fs: f64, center: f64, f_true: f64, ppm: f64, snr_db: f64) -> Vec<Cf> {
    let f = f_true / (1.0 + ppm * 1e-6) - center;
    let mut rng = Rng::new(7);
    let a = 1.0f64;
    let np = a * a / 10f64.powf(snr_db / 10.0);
    (0..n)
        .map(|i| {
            let ph = 2.0 * PI * f * i as f64 / fs;
            Cf::new(ph.cos() as f32, ph.sin() as f32) + rng.noise(np)
        })
        .collect()
}

#[test]
fn tone_meter_finds_the_ppm() {
    // 10 MHz WWV carrier, radio at 9.99 MHz, +12.5 ppm, 48 kHz, 4 s.
    let fs = 48_000.0;
    let x = radio_tone(4 * 48_000, fs, 9.99e6, 10e6, 12.5, 10.0);
    let mut m = ToneMeter::new(fs, 10e3, 9.99e6, 100.0);
    for c in x.chunks(1000) {
        m.push(c);
    }
    let e = m.estimate();
    assert!(e.valid, "{e:?}");
    assert!((e.ppm - 12.5).abs() < 0.05, "{e:?}");
    assert!(e.sigma_ppm < 0.05);
    // Negative error and a carrier above the centre by 3 kHz.
    let x = radio_tone(3 * 48_000, fs, 9.997e6, 10e6, -33.0, 20.0);
    let e = measure_clip(&x, fs, 9.997e6, LiveKind::Carrier, 10e6);
    assert!(e.valid && (e.ppm + 33.0).abs() < 0.05, "{e:?}");
}

#[test]
fn fm_pilot_gives_the_ppm() {
    // FM station at 100 MHz, radio tuned 300 kHz below, 1.2 Msps; the
    // pilot deviates 7.5 kHz. Radio +20 ppm.
    let fs = 1.2e6;
    let n = (fs * 3.0) as usize;
    let ppm = 20.0;
    let k = 1.0 / (1.0 + ppm * 1e-6);
    let fc = 100e6 * k - 99.7e6;
    let fp = 19_000.0 * k;
    let mut ph = 0.0f64;
    let mut rng = Rng::new(3);
    let x: Vec<Cf> = (0..n)
        .map(|i| {
            let t = i as f64 / fs;
            let inst = fc + 7500.0 * (2.0 * PI * fp * t).sin();
            ph += 2.0 * PI * inst / fs;
            Cf::new(ph.cos() as f32, ph.sin() as f32) + rng.noise(0.01)
        })
        .collect();
    let e = measure_clip(&x, fs, 99.7e6, LiveKind::FmStation, 100e6);
    assert!(e.valid, "{e:?}");
    assert!((e.ppm - ppm).abs() < 0.5, "{e:?}");
}

#[test]
fn combine_drops_a_bad_reference() {
    let mk = |p: f64, s: f64| Estimate {
        valid: true,
        ppm: p,
        sigma_ppm: s,
        source: format!("r{p}"),
        ..Default::default()
    };
    let r = combine(&[mk(5.0, 0.1), mk(5.2, 0.1), mk(9.0, 0.1)]);
    assert!(r.valid && (r.ppm - 5.1).abs() < 1e-9, "{r:?}");
    assert!(!r.source.contains("r9"));
    assert!(!combine(&[]).valid);
    let c = from_cell(806e6, -806.0 * 3.0, 0.0);
    assert!(c.valid && (c.ppm - 3.0).abs() < 0.01);
    assert!(!from_cell(806e6, 1e6, 0.0).valid);
    let g = from_gps_carrier(-1575.42 * 2.0, 5.0);
    assert!(g.valid && (g.ppm - 2.0).abs() < 0.01);
    assert!((atsc_pilot_hz(14) - 470_309_440.559).abs() < 1e-3);
    assert_eq!(atsc_pilot_hz(99), 0.0);
}

#[test]
fn store_text_round_trip_and_drift() {
    let mut s = Store::default();
    for i in 0..5 {
        s.add(Entry {
            serial: "A1".into(),
            utc: 1000.0 + 60.0 * i as f64,
            ppm: 10.0 + 0.1 * i as f64,
            sigma_ppm: 0.05,
            temp_c: -999.0,
            source: "FM\tpilot".into(),
        });
    }
    let d = s.drift("A1", 3600.0).unwrap();
    assert!((d - 0.1).abs() < 1e-9);
    assert_eq!(s.value("A1"), Some(10.4)); // still drifting: newest
    let t = Store::from_text(&s.to_text());
    assert_eq!(t.len(), 5);
    assert_eq!(t.history("A1")[2].source, "FM pilot");
    assert!(Store::from_text("garbage\n\t\n").is_empty());
    let mut st = Store::default();
    for i in 0..4 {
        st.add(Entry {
            serial: "B".into(),
            utc: 60.0 * i as f64,
            ppm: if i % 2 == 0 { 1.0 } else { 1.002 },
            sigma_ppm: 0.1,
            ..Default::default()
        });
    }
    assert!((st.value("B").unwrap() - 1.001).abs() < 1e-6);
    let mut m = BTreeMap::new();
    apply_ppm(&mut m, 12.345678);
    assert_eq!(m["ppm"], "12.35");
    apply_ppm(&mut m, 0.0);
    assert!(m.is_empty());
}

#[test]
fn wizard_stages() {
    let mut w = Wizard::new(0.2, 60.0);
    w.start();
    assert_eq!(w.update(&Estimate::default(), 1.0), Stage::Searching);
    let mut e = Estimate {
        valid: true,
        ppm: 3.0,
        sigma_ppm: 0.8,
        ..Default::default()
    };
    assert_eq!(w.update(&e, 5.0), Stage::Integrating);
    assert!((w.progress() - 0.5).abs() < 1e-9);
    e.sigma_ppm = 0.1;
    assert_eq!(w.update(&e, 9.0), Stage::Done);
    assert!(w.status().contains("+3.00"));
    let mut w = Wizard::new(0.2, 10.0);
    w.start();
    assert_eq!(w.update(&Estimate::default(), 11.0), Stage::Failed);
}

#[test]
fn ppmcal_helpers() {
    assert!((ppm_from_observed(10e6, 10e6 / (1.0 + 5e-6)) - 5.0).abs() < 1e-6);
    assert_eq!(ppm_from_observed(0.0, 1.0), 0.0);
    let m = [1.0f32, 4.0, 8.0, 4.0, 1.0];
    assert!((peak_bin(&m) - 2.0).abs() < 1e-9);
    let m = [1.0f32, 4.0, 8.0, 6.0, 1.0];
    assert!(peak_bin(&m) > 2.0 && peak_bin(&m) < 2.5);
    assert_eq!(peak_bin(&[]), -1.0);
    // A tone 1234.5 Hz, approx 1200.
    let fs = 48_000.0;
    let x = radio_tone(48_000, fs, 0.0, 1234.5, 0.0, 20.0);
    let f = fit_tone_by_phase(&x, fs, 1200.0, 0);
    assert!(f.valid && (f.offset_hz - 34.5).abs() < 0.01, "{f:?}");
    let mut a = PpmAverager::default();
    for p in [1.0, 1.1, 0.9, 1.0] {
        a.add(p, 0.01);
    }
    assert!((a.mean() - 1.0).abs() < 1e-9);
    assert!(a.sigma() > 0.03 && a.sigma() < 0.1);
    assert!(a.confident(0.1) && !a.confident(0.05));
    assert!(!check_ppm(80.0, Tcxo::Yes, false, 0.1).accepted);
    assert!(check_ppm(500.0, Tcxo::Unknown, true, 1.0).notes.len() == 3);
    assert_eq!(quick_check(0.1, 0.05).verdict, QuickVerdict::Good);
    assert_eq!(quick_check(1.0, 0.05).verdict, QuickVerdict::Warm);
    assert_eq!(quick_check(5.0, 0.05).verdict, QuickVerdict::Off);
    let mut d = DriftTrack::default();
    for i in 0..5 {
        d.add(30.0 * i as f64, 2.0 + 0.05 * i as f64, 0.01);
    }
    assert!((d.slope().unwrap() - 0.1).abs() < 1e-9);
    assert!(d.note().contains("warming"));
    assert_eq!(fm_channels().len(), 206);
    assert_eq!(dab_blocks().len(), 38);
    assert_eq!(gsm_channels().len(), 124 + 374);
    assert!(all_references().len() > 800);
}

#[test]
fn bad_input_does_not_panic() {
    let mut m = ToneMeter::new(f64::NAN, 0.0, 0.0, 100.0);
    m.push(&[Cf::new(f32::NAN, 1.0); 100]);
    let _ = m.estimate();
    let mut l = LiveCal::new(LiveKind::FmStation, 100e6);
    l.push(&[], 48_000.0, 100e6); // too slow: nothing
    l.push(&[Cf::new(1.0, 0.0); 10], 1e6, 100e6);
    l.push(&[Cf::new(f32::INFINITY, 0.0); 1], 1e6, 100e6);
    assert!(!l.estimate().valid);
    assert!(!fit_tone_by_phase(&[Cf::new(f32::NAN, 0.0); 100], 1e3, 0.0, 0).valid);
}

#[cfg(feature = "engine")]
#[test]
fn calibrate_tap_measures_a_carrier_from_the_engine_blocks() {
    use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, Tuning};
    let fs = 48_000.0;
    let x = radio_tone(20 * 48_000, fs, 9.99e6, 10e6, 7.5, 20.0);
    let (mut tap, h) = CalibrateTap::new(LiveKind::Carrier, 10e6, true, 2.0);
    assert_eq!(h.status().stage, Stage::Searching);
    let t = Tuning {
        mode: rusty_air_sdr_core::ModeId("cw"),
        center: 9.99e6,
        offset: 0.0,
        source_rate: fs,
        channel_rate: fs,
        dc_shift: 0.0,
    };
    let mut ctx = TapCtx::default();
    for c in x.chunks(4800) {
        tap.event(
            &TapEvent::Iq {
                samples: c,
                tuning: &t,
            },
            &mut ctx,
        );
    }
    let s = h.status();
    assert_eq!(s.stage, Stage::Done, "{s:?}");
    assert!((s.estimate.ppm - 7.5).abs() < 0.3, "{s:?}");
    // a quick check gives a verdict and no new setting
    assert_eq!(
        s.quick.as_ref().map(|q| q.verdict),
        Some(QuickVerdict::Off),
        "{s:?}"
    );
    assert_eq!(s.text, s.quick.as_ref().unwrap().text);
    assert!(s.new_ppm().is_none());
    // a full measurement gives the new setting
    let (mut tap, h) = CalibrateTap::with_wizard(
        LiveKind::Carrier,
        10e6,
        false,
        2.0,
        Wizard::new(0.3, 60.0),
        60.0,
    );
    for c in x.chunks(4800) {
        tap.event(
            &TapEvent::Iq {
                samples: c,
                tuning: &t,
            },
            &mut ctx,
        );
    }
    let p = h.status().new_ppm().unwrap();
    assert!((p - 9.5).abs() < 0.3);
}

/// B6: a measurement that gets no blocks fails after its time limit.
#[cfg(feature = "engine")]
#[test]
fn calibrate_without_blocks_fails() {
    let (_tap, h) = CalibrateTap::with_wizard(
        LiveKind::FmStation,
        100e6,
        true,
        0.0,
        Wizard::new(0.3, 0.0),
        0.0,
    );
    std::thread::sleep(std::time::Duration::from_millis(20));
    let s = h.status();
    assert_eq!(s.stage, Stage::Failed, "{s:?}");
    assert!(s.new_ppm().is_none());
    let (_tap, h) = CalibrateTap::new(LiveKind::FmStation, 100e6, true, 0.0);
    assert_eq!(h.status().stage, Stage::Searching);
}

/// B6: a retune sets the signal seconds back to 0, but the time limit counts
/// from the start, so the search still ends.
#[cfg(feature = "engine")]
#[test]
fn calibrate_time_limit_counts_from_the_start() {
    use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, Tuning};
    let (mut tap, h) = CalibrateTap::with_wizard(
        LiveKind::FmStation,
        100e6,
        true,
        0.0,
        Wizard::new(0.3, 0.05),
        60.0,
    );
    std::thread::sleep(std::time::Duration::from_millis(80));
    let noise = vec![Cf::new(0.0, 0.0); 4800];
    let mut ctx = TapCtx::default();
    for i in 0..20 {
        // the centre moves with every block: the signal seconds stay near 0
        let t = Tuning {
            mode: rusty_air_sdr_core::ModeId("wfm"),
            center: 100e6 + i as f64,
            offset: 0.0,
            source_rate: 2.4e6,
            channel_rate: 240e3,
            dc_shift: 0.0,
        };
        tap.event(
            &TapEvent::Iq {
                samples: &noise,
                tuning: &t,
            },
            &mut ctx,
        );
    }
    let s = h.status();
    assert_eq!(s.stage, Stage::Failed, "{s:?}");
    assert!(s.seconds < 0.05, "{s:?}");
}
