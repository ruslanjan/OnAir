// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn split_of_a_total() {
    let g = |lna, vga, amp| GainSetting { lna, vga, amp };
    assert_eq!(gain_for_total(0, false), g(0, 0, false));
    assert_eq!(gain_for_total(40, false), g(24, 16, false));
    assert_eq!(gain_for_total(61, false), g(40, 20, false));
    assert_eq!(gain_for_total(500, false), g(40, 62, false));
    assert_eq!(gain_for_total(-5, false).total(), 0);
    for t in 0..=140 {
        // the amplifier is the user's: no total ever turns it on or off
        for amp in [false, true] {
            let g = gain_for_total(t, amp);
            assert_eq!(g.amp, amp, "{t}");
            assert!(g.lna % 8 == 0 && g.vga % 2 == 0 && (0..=62).contains(&g.vga));
            assert!((g.lna + g.vga - t.min(102)).abs() <= 1, "{t} {g:?}");
        }
    }
    assert_eq!(generic_gain(70, 49).vga, 49);
}

#[test]
fn automatic_gain_never_switches_the_amp() {
    let low = SignalStats {
        peak: 0.01,
        rms_dbfs: -45.0,
        clip_fraction: 0.0,
    };
    let clip = SignalStats {
        peak: 1.0,
        rms_dbfs: -5.0,
        clip_fraction: 0.1,
    };
    for amp in [false, true] {
        // all the way up on a quiet band, then all the way down on a clipping one
        let mut agc = AutoGain::new(AutoGainConfig::default());
        let mut g = gain_for_total(0, amp);
        let mut t = 0.0;
        for st in [low, clip] {
            for _ in 0..60 {
                agc.update(t, &st, &mut g);
                assert_eq!(g.amp, amp);
                t += 2.0;
            }
            if st == low {
                assert!(g.lna + g.vga >= 60, "{g:?}");
            } else {
                assert_eq!(g.lna + g.vga, 0);
            }
        }
        let mut s = GainSweep::default();
        s.start(0.0, 0, 0, amp);
        assert!(s.entries().iter().all(|e| e.g.amp == amp));
        assert_eq!(s.best().amp, amp);
    }
}

#[test]
fn adc_verdicts() {
    let a = Adc::default();
    assert_eq!(a.classify(-30.0, 0.1, 0.0), AdcStatus::Low);
    assert_eq!(a.classify(-16.0, 0.5, 0.0), AdcStatus::Good);
    assert_eq!(a.classify(-8.0, 0.5, 0.0), AdcStatus::High);
    assert_eq!(a.classify(-16.0, 0.995, 0.0), AdcStatus::Overload);
    assert_eq!(a.classify(-60.0, 0.0, 0.0), AdcStatus::NoSignal);
    let deep = Adc {
        bits: 12,
        compensated: false,
    };
    assert_eq!(deep.low_dbfs(), -46.0);
    assert_eq!(deep.classify(-30.0, 0.1, 0.0), AdcStatus::Good);
    let c = Adc {
        bits: 16,
        compensated: true,
    };
    assert_eq!(c.classify(-100.0, 0.0, 0.0), AdcStatus::Good);
    assert_eq!(AdcStatus::Overload.name(), "OVERLOAD");
    let st = measure(&[Complex32::new(1.0, 0.0), Complex32::new(0.0, 0.0)]);
    assert_eq!(st.peak, 1.0);
    assert!((st.rms_dbfs + 3.0103).abs() < 1e-3);
    assert_eq!(st.clip_fraction, 0.5);
    assert_eq!(measure(&[]).rms_dbfs, -120.0);
    assert_eq!(measure(&[Complex32::new(f32::NAN, 0.0)]).peak, 0.0);
}

#[test]
fn auto_gain_climbs_and_backs_off() {
    let mut agc = AutoGain::new(AutoGainConfig::default());
    let mut g = gain_for_total(20, false);
    let low = SignalStats {
        peak: 0.05,
        rms_dbfs: -35.0,
        clip_fraction: 0.0,
    };
    assert!(agc.update(0.0, &low, &mut g));
    assert_eq!(g.total(), 28);
    // inside the settle time nothing changes
    assert!(!agc.update(0.5, &low, &mut g));
    assert!(agc.update(2.0, &low, &mut g));
    assert!(g.total() > 28);
    let clip = SignalStats {
        peak: 1.0,
        rms_dbfs: -5.0,
        clip_fraction: 0.1,
    };
    let before = g.total();
    assert!(agc.update(4.0, &clip, &mut g));
    assert!(g.total() < before);
    let good = SignalStats {
        peak: 0.5,
        rms_dbfs: -16.0,
        clip_fraction: 0.0,
    };
    assert!(!agc.update(6.0, &good, &mut g));
    assert_eq!(agc.status(), AdcStatus::Good);
    // generic radio
    let mut agc = AutoGain::new(AutoGainConfig {
        generic_max_db: 49,
        ..Default::default()
    });
    let mut g = generic_gain(10, 49);
    assert!(agc.update(0.0, &low, &mut g));
    assert_eq!((g.lna, g.amp), (0, false));
    assert_eq!(g.vga, 18);
}

#[test]
fn sweep_keeps_best_snr() {
    let mut s = GainSweep::default();
    s.start(0.0, 0, 0, false);
    assert_eq!(s.entries().len(), 16);
    let mut g = GainSetting::default();
    let mut t = 0.0;
    assert!(s.update(t, &SweepSample::default(), &mut g));
    let mut step = 0;
    while s.active() {
        t += 0.25;
        // entry 4 gives the best SNR
        let snr = if step == 4 { 20.0 } else { 5.0 };
        let smp = SweepSample {
            snr_db: snr,
            locked: true,
            rms: -16.0,
            peak: 0.5,
            clip: 0.0,
        };
        if s.update(t, &smp, &mut g) {
            step += 1;
        }
        assert!(t < 100.0);
    }
    assert_eq!(g, s.entries()[4].g);
    assert!(s.summary().starts_with("best: LNA 24"));
    assert!(s.summary().ends_with("amp off"));
    let mut s = GainSweep::default();
    s.start(0.0, 49, 3, false);
    assert_eq!(s.entries().len(), 12);
    assert_eq!(s.rf(), -1);
}

#[test]
fn optimiser_tries_each_knob() {
    let mut o = SignalOptimiser::default();
    let s = OptSettings {
        gain_db: 20.0,
        rate_hz: 2e6,
        bw_hz: 1e6,
    };
    o.start(
        vec![
            OptCandidate::Gain(10.0),
            OptCandidate::Gain(30.0),
            OptCandidate::Rate(3e6),
        ],
        s,
        0.5,
    );
    let scores = [5.0, 4.0, 8.0, 7.0];
    for sc in scores {
        assert!(o.update(&OptMeasure {
            score: sc,
            locked: true,
            overload: false
        }));
    }
    assert!(o.done());
    assert_eq!(o.current().gain_db, 30.0);
    assert_eq!(o.current().rate_hz, 2e6);
    assert_eq!(o.verdict(), "Found a better setting");
    o.start(vec![OptCandidate::Gain(1.0)], s, 0.5);
    assert!(o.cancel());
    assert_eq!(o.current(), s);
}

#[test]
fn soft_agc_raises_a_quiet_radio() {
    let mut a = SoftAgc::new(AutoGainConfig::default(), gain_for_total(16, false), 100);
    let quiet = vec![Complex32::new(0.02, 0.0); 100];
    assert_eq!(a.feed_at(0.0, &quiet[..50]), None);
    let g = a.feed_at(0.0, &quiet[..50]).unwrap();
    assert!(g.total() > 16);
}
