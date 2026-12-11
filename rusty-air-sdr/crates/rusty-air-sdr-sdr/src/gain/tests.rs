// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn split_of_a_total() {
    assert_eq!(
        gain_for_total(0),
        GainSetting {
            lna: 0,
            vga: 0,
            amp: false
        }
    );
    assert_eq!(
        gain_for_total(40),
        GainSetting {
            lna: 24,
            vga: 16,
            amp: false
        }
    );
    assert_eq!(
        gain_for_total(61),
        GainSetting {
            lna: 40,
            vga: 20,
            amp: false
        }
    );
    assert_eq!(
        gain_for_total(62),
        GainSetting {
            lna: 32,
            vga: 16,
            amp: true
        }
    );
    assert_eq!(
        gain_for_total(500),
        GainSetting {
            lna: 40,
            vga: 62,
            amp: true
        }
    );
    assert_eq!(gain_for_total(-5).total(), 0);
    for t in 0..=116 {
        let g = gain_for_total(t);
        assert!(g.lna % 8 == 0 && g.vga % 2 == 0 && (0..=62).contains(&g.vga));
        assert!((g.total() - t).abs() <= 1, "{t} {g:?}");
    }
    assert_eq!(generic_gain(70, 49).vga, 49);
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
    let mut g = gain_for_total(20);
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
    s.start(0.0, 0, 0, 0);
    assert_eq!(s.entries().len(), 13);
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
    assert!(s.summary().starts_with("best: LNA 32"));
    let mut s = GainSweep::default();
    s.start(0.0, 0, 0, 1);
    assert!(s.entries().iter().all(|e| !e.g.amp));
    s.start(0.0, 49, 3, 0);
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
    let mut a = SoftAgc::new(AutoGainConfig::default(), gain_for_total(16), 100);
    let quiet = vec![Complex32::new(0.02, 0.0); 100];
    assert_eq!(a.feed_at(0.0, &quiet[..50]), None);
    let g = a.feed_at(0.0, &quiet[..50]).unwrap();
    assert!(g.total() > 16);
}
