// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn licensed() -> SafetyConfig {
    SafetyConfig {
        licence: LicenceClass::Entry,
        callsign: "LY1ABC".into(),
        radio_output: true,
        ..SafetyConfig::default()
    }
}

fn radio(center: f64, bw: f64, w: f64, d: Option<f64>) -> TxPlan {
    TxPlan {
        power_w: w,
        duration_s: d,
        ..TxPlan::centred(Target::Radio, "test", center, bw)
    }
}

#[test]
fn call_signs() {
    for c in ["LY1ABC", "w1aw", "DL/LY1ABC/P", "M0X", "2E0ABC"] {
        assert!(call_valid(c), "{c}");
    }
    for c in ["", "ABC", "1ABC", "LY1", "LY1ABCD", "LY1-ABC", "LY1AB2"] {
        assert!(!call_valid(c), "{c}");
    }
}

#[test]
fn dummy_load_and_file_need_nothing() {
    let cfg = SafetyConfig::default();
    assert!(!cfg.radio_output);
    for t in [Target::DummyLoad, Target::IqFile, Target::Network] {
        let p = TxPlan::centred(t, "x", 27.1e6, 10e3);
        let c = check(&cfg, &p, &[], 0.0).unwrap();
        assert!(!c.must_identify && c.time_limit_s.is_none());
    }
}

#[test]
fn radio_output_is_off_by_default() {
    let cfg = SafetyConfig {
        radio_output: false,
        ..licensed()
    };
    let p = radio(145.5e6, 12.5e3, 5.0, Some(10.0));
    assert_eq!(check(&cfg, &p, &[], 0.0), Err(Refusal::RadioOutputOff));
    // the setting is never saved as on
    let txt = serde_json::to_string(&licensed()).unwrap();
    let back: SafetyConfig = serde_json::from_str(&txt).unwrap();
    assert!(!back.radio_output);
}

#[test]
fn unlicensed_is_refused() {
    let cfg = SafetyConfig {
        licence: LicenceClass::None,
        ..licensed()
    };
    let p = radio(145.5e6, 12.5e3, 5.0, Some(10.0));
    assert_eq!(check(&cfg, &p, &[], 0.0), Err(Refusal::NoLicence));
    let cfg = SafetyConfig {
        callsign: "nobody".into(),
        ..licensed()
    };
    assert_eq!(check(&cfg, &p, &[], 0.0), Err(Refusal::BadCallsign));
}

#[test]
fn out_of_band_is_refused() {
    let cfg = licensed();
    assert!(check(&cfg, &radio(145.5e6, 12.5e3, 5.0, Some(10.0)), &[], 0.0).is_ok());
    // CB, FM broadcast, a pager channel, and a signal over the band edge
    for (c, bw) in [
        (27.185e6, 10e3),
        (100.0e6, 200e3),
        (466.075e6, 12.5e3),
        (145.998e6, 12.5e3),
    ] {
        let r = check(&cfg, &radio(c, bw, 5.0, Some(10.0)), &[], 0.0);
        assert!(matches!(r, Err(Refusal::OutOfBand(_))), "{c}: {r:?}");
    }
    // 2 m above 146 MHz is not in the entry class, but is in the full class
    let p = radio(147.0e6, 12.5e3, 5.0, Some(10.0));
    assert!(check(&cfg, &p, &[], 0.0).is_err());
    let full = SafetyConfig {
        licence: LicenceClass::Full,
        ..licensed()
    };
    assert!(check(&full, &p, &[], 0.0).is_ok());
    for bad in [f64::NAN, f64::INFINITY, -1.0, 0.0] {
        assert!(check(&cfg, &radio(bad, 1e3, 1.0, Some(1.0)), &[], 0.0).is_err());
    }
}

#[test]
fn power_limits_by_class() {
    let cfg = licensed();
    let r = check(&cfg, &radio(145.5e6, 12.5e3, 25.0, Some(10.0)), &[], 0.0);
    assert!(matches!(r, Err(Refusal::PowerTooHigh { max_w, .. }) if max_w == 10.0));
    let full = SafetyConfig {
        licence: LicenceClass::Full,
        ..licensed()
    };
    assert!(check(&full, &radio(14.1e6, 3e3, 400.0, Some(10.0)), &[], 0.0).is_ok());
    assert!(check(&full, &radio(435.0e6, 12.5e3, 150.0, Some(10.0)), &[], 0.0).is_err());
    let custom = SafetyConfig {
        licence: LicenceClass::Custom(vec![BandLimit::new("x", 144e6, 146e6, 1.0)]),
        ..licensed()
    };
    assert!(check(&custom, &radio(145e6, 1e3, 1.0, Some(1.0)), &[], 0.0).is_ok());
    assert!(check(&custom, &radio(145e6, 1e3, 1.5, Some(1.0)), &[], 0.0).is_err());
    assert!(check(&custom, &radio(14.1e6, 1e3, 1.0, Some(1.0)), &[], 0.0).is_err());
}

#[test]
fn too_long_is_refused() {
    let cfg = licensed();
    let r = check(&cfg, &radio(145.5e6, 12.5e3, 5.0, Some(600.0)), &[], 0.0);
    assert_eq!(
        r,
        Err(Refusal::TooLong {
            asked_s: 600.0,
            limit_s: 180.0
        })
    );
    // an open transmission gets the limit
    let c = check(&cfg, &radio(145.5e6, 12.5e3, 5.0, None), &[], 0.0).unwrap();
    assert_eq!(c.time_limit_s, Some(180.0));
    assert!(c.must_identify);
    // the setting cannot remove the limit
    let cfg = SafetyConfig {
        time_limit_s: 1e9,
        ..licensed()
    };
    assert_eq!(effective_time_limit(&cfg), MAX_TIME_LIMIT_S);
    assert!(check(&cfg, &radio(145.5e6, 12.5e3, 5.0, Some(1000.0)), &[], 0.0).is_err());
}

#[test]
fn duty_cycle() {
    let log = [(0.0, 100.0), (200.0, 100.0), (450.0, 100.0)];
    assert_eq!(duty_used(&log, 600.0, 600.0), 300.0);
    assert_eq!(duty_used(&log, 700.0, 600.0), 200.0);
    let cfg = licensed();
    let r = check(&cfg, &radio(145.5e6, 12.5e3, 5.0, Some(60.0)), &log, 600.0);
    assert!(matches!(r, Err(Refusal::DutyCycle { .. })));
    assert!(check(&cfg, &radio(145.5e6, 12.5e3, 5.0, Some(60.0)), &log, 1300.0).is_ok());
}

#[test]
fn audit() {
    let a = AuditLog::new();
    let e = AuditEntry {
        utc: 1_761_134_415.0,
        path: "radio".into(),
        mode: "pocsag".into(),
        result: "sent".into(),
        reason: "line\nbreak \"q\"".into(),
        center_hz: 145_500_000.0,
        seconds: 12.6,
        call: "LY1ABC".into(),
    };
    assert_eq!(
        audit_line(&e),
        "2025-10-22T12:00:15Z radio pocsag sent 145500000 Hz 12.6 s LY1ABC : line break 'q'"
    );
    a.add(e.clone());
    assert_eq!(a.radio_bursts(), vec![(e.utc, 12.6)]);
    assert_eq!(audit_clean(&"x".repeat(500)).len(), 160);
    for _ in 0..1100 {
        a.add(e.clone());
    }
    assert_eq!(a.recent(5000).len(), 1000);
}
