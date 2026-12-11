// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::{Rng, tone};

fn noise(n: usize, p: f64, seed: u64) -> Vec<Cf> {
    let mut r = Rng::new(seed);
    (0..n).map(|_| r.noise(p)).collect()
}

fn ctx() -> Context {
    Context {
        rate_hz: 1e6,
        live: true,
        gain_db: 20.0,
        gain_max_db: 49.0,
        delivered_pct: -1.0,
        identify: true,
        mode_id: "fm".into(),
        ..Default::default()
    }
}

fn add(a: &mut [Cf], b: &[Cf]) {
    for (x, y) in a.iter_mut().zip(b) {
        *x += *y;
    }
}

#[test]
fn clipping_is_found() {
    let mut x = noise(65536, 1e-4, 1);
    add(&mut x, &tone(65536, 1e6, 100e3, 1.5));
    let x: Vec<Cf> = x
        .iter()
        .map(|v| Cf::new(v.re.clamp(-1.0, 1.0), v.im.clamp(-1.0, 1.0)))
        .collect();
    let r = diagnose(&x, &ctx(), None);
    assert_eq!(r.findings[0].code, Code::Clipping);
    assert_eq!(r.findings[0].fix, Fix::LowerGain);
}

#[test]
fn weak_and_flat() {
    let x = noise(65536, 1e-7, 2);
    let r = diagnose(&x, &ctx(), None);
    assert!(r.has(Code::WeakSignal));
    assert!(r.has(Code::NoSignal));
    let w = r
        .findings
        .iter()
        .find(|f| f.code == Code::WeakSignal)
        .unwrap();
    assert_eq!(w.fix, Fix::RaiseGain);
}

#[test]
fn off_centre_signal_gets_an_offset_fix() {
    let mut r = Rng::new(3);
    let mut x = noise(65536, 1e-4, 3);
    // a 25 kHz wide noise-like signal at +150 kHz
    let sig: Vec<Cf> = (0..65536).map(|_| r.noise(0.05)).collect();
    let (lp, _) = crate::util::channelise(&sig, 1e6, 0.0, 12_500.0);
    let up: Vec<Cf> = lp
        .iter()
        .flat_map(|v| std::iter::repeat_n(*v, 20))
        .take(65536)
        .collect();
    add(&mut x, &crate::util::mix(&up, 1e6, 150e3));
    let mut c = ctx();
    c.mode_bw_hz = 25_000.0;
    let rep = diagnose(&x, &c, None);
    let f = rep
        .findings
        .iter()
        .find(|f| f.code == Code::OffCentre)
        .expect("off centre");
    assert!((f.value - 150e3).abs() < 10e3, "{}", f.value);
}

#[test]
fn rate_too_narrow_and_drops() {
    let mut x = noise(65536, 1e-3, 4);
    add(&mut x, &tone(65536, 1e6, 50e3, 0.1));
    let mut c = ctx();
    c.mode_bw_hz = 6e6;
    c.delivered_pct = 80.0;
    c.cpu_drops = true;
    let r = diagnose(&x, &c, None);
    let f = r
        .findings
        .iter()
        .find(|f| f.code == Code::RateTooNarrow)
        .unwrap();
    assert_eq!(f.value, 7.5e6);
    assert!(r.has(Code::UsbDrops) && r.has(Code::CpuDrops));
    assert_eq!(r.findings[0].severity, Severity::Bad);
}

#[test]
fn iq_image_and_dc() {
    let mut x = noise(65536, 1e-5, 5);
    add(&mut x, &tone(65536, 1e6, 123e3, 0.3));
    add(&mut x, &tone(65536, 1e6, -123e3, 0.015));
    for v in x.iter_mut() {
        *v += Cf::new(0.05, 0.02);
    }
    let r = diagnose(&x, &ctx(), None);
    assert!(r.has(Code::IqImbalance), "{:?}", r.findings);
    assert!(r.has(Code::DcSpike));
}

#[test]
fn healthy_and_wrong_mode() {
    let mut x = noise(65536, 1e-3, 6);
    add(&mut x, &tone(65536, 1e6, 0.0, 0.0));
    let sig: Vec<Cf> = {
        let mut r = Rng::new(7);
        (0..65536).map(|_| r.noise(0.03)).collect()
    };
    let (lp, _) = crate::util::channelise(&sig, 1e6, 0.0, 50_000.0);
    let up: Vec<Cf> = lp
        .iter()
        .flat_map(|v| std::iter::repeat_n(*v, 5))
        .take(65536)
        .collect();
    add(&mut x, &up);
    let mut c = ctx();
    c.identify = false;
    let r = diagnose(&x, &c, None);
    assert_eq!(r.findings[0].code, Code::LooksFine, "{:?}", r.findings);
    c.identify = true;
    let id = |_: &[Cf], _: f64, _: f64, _: f64| Some(("ais".to_string(), "AIS".to_string(), 0.9));
    let r = diagnose(&x, &c, Some(&id));
    assert_eq!(r.findings[0].code, Code::WrongMode);
    assert_eq!(r.findings[0].mode_id, "ais");
}

#[test]
fn short_or_bad_input() {
    assert!(!diagnose(&[], &ctx(), None).valid);
    let x = vec![Cf::new(f32::NAN, 0.0); 20000];
    let r = diagnose(&x, &ctx(), None);
    assert!(r.valid);
}

#[test]
fn progress_and_auto_open() {
    let rep = Report {
        valid: true,
        findings: vec![Finding::new(Code::NoSignal, Severity::Warn, String::new())],
        m: Measure::default(),
    };
    let p = progress(
        &rep,
        &StageInput {
            samples: true,
            sync_state: None,
            blocks_ok: Some(5),
            blocks_bad: Some(1),
        },
    );
    assert_eq!(
        (p.carrier, p.sync, p.fec, p.furthest),
        (StageState::Yes, StageState::Yes, StageState::Yes, Some(3))
    );
    let p = progress(
        &rep,
        &StageInput {
            samples: true,
            sync_state: Some(0),
            ..Default::default()
        },
    );
    assert_eq!((p.carrier, p.furthest), (StageState::No, Some(0)));
    let mut a = AutoOpen::default();
    assert!(!a.update(0.0, true, false, "dmr"));
    assert!(!a.update(10.0, true, false, "dmr"));
    assert!(a.update(26.0, true, false, "dmr"));
    assert!(!a.update(60.0, true, false, "dmr"));
    assert!(!a.update(61.0, true, false, "ais"));
    assert!(!a.update(70.0, true, true, "ais"));
    assert!(!a.update(100.0, true, false, "ais"));
    assert!(auto_open_allowed(100.0, None, true));
    assert!(!auto_open_allowed(100.0, Some(50.0), true));
    assert!(!auto_open_allowed(100.0, None, false));
}

#[test]
fn clip_and_coach() {
    let dir = std::env::temp_dir().join(format!("rusty-air-sdr-doctor-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let base = dir.join("clip");
    let x = vec![Cf::new(0.5, -0.25); 100];
    let info = ClipInfo {
        rate_hz: 48_000.0,
        freq_hz: 145.8e6,
        mode_id: "aprs".into(),
        note: "no \"decode\"".into(),
    };
    write_clip(&base, &x, &info).unwrap();
    let d = std::fs::read(dir.join("clip.sigmf-data")).unwrap();
    assert_eq!(d.len(), clip_bytes(100));
    assert_eq!(d[0] as i8, 127);
    assert_eq!(d[1] as i8, -64);
    let m: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(dir.join("clip.sigmf-meta")).unwrap())
            .unwrap();
    assert_eq!(m["global"]["core:datatype"], "ci8");
    let _ = std::fs::remove_dir_all(&dir);
    let mut rep = Report {
        valid: true,
        ..Default::default()
    };
    rep.m.clip_pct = 3.0;
    let c = ctx();
    let k = coach(&rep, &c, true, true);
    assert_eq!(k.advice, vec![Advice::GainDown, Advice::AntennaOk]);
    assert_eq!(k.gain_delta_db, 12.0);
    rep.m.clip_pct = 0.0;
    rep.m.rms_dbfs = -60.0;
    rep.findings
        .push(Finding::new(Code::NoSignal, Severity::Warn, String::new()));
    let k = coach(&rep, &c, true, false);
    assert_eq!(k.advice, vec![Advice::GainUp, Advice::NeedsAntennaForBand]);
}
