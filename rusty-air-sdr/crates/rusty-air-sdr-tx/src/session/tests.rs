// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::payload::{Carrier, Silence};
use crate::safety::LicenceClass;
use crate::sink::DummyLoad;
use rusty_air_sdr_core::{Hz, Result};

/// A sink that keeps what it gets.
struct Keep {
    rate: f64,
    out: Arc<Mutex<Vec<Complex32>>>,
    pace: Option<crate::sink::Pacer>,
}

impl Sink for Keep {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn center_frequency(&self) -> Hz {
        145.5e6
    }
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        Ok(f)
    }
    fn set_gain(&mut self, _db: f32) -> Result<()> {
        Ok(())
    }
    fn write(&mut self, iq: &[Complex32]) -> Result<usize> {
        if let Some(p) = &mut self.pace {
            p.wait(iq.len());
        }
        self.out.lock().unwrap().extend_from_slice(iq);
        Ok(iq.len())
    }
    fn finish(&mut self) -> Result<()> {
        Ok(())
    }
    fn describe(&self) -> String {
        "keep".into()
    }
}

fn keep(rate: f64, paced: bool) -> (Box<Keep>, Arc<Mutex<Vec<Complex32>>>) {
    let out = Arc::new(Mutex::new(Vec::new()));
    (
        Box::new(Keep {
            rate,
            out: out.clone(),
            pace: paced.then(|| crate::sink::Pacer::new(rate)),
        }),
        out,
    )
}

#[test]
fn finite_payload_with_fades() {
    let (sink, out) = keep(8000.0, false);
    let mut s = TxSession::start(
        sink,
        Box::new(Silence {
            rate: 8000.0,
            left: Some(1000),
        }),
        SessionConfig::default(),
    );
    assert!(s.wait(Duration::from_secs(5)));
    assert_eq!(out.lock().unwrap().len(), 1000);
    let st = s.stats();
    assert!(st.finished && !st.stopped && !st.running);
    // a carrier: fades in and out
    let (sink, out) = keep(8000.0, false);
    let mut s = TxSession::start(
        sink,
        Box::new(Carrier {
            rate: 8000.0,
            level: 0.5,
        }),
        SessionConfig {
            time_limit_s: Some(0.5),
            ramp_ms: 5.0,
            ..SessionConfig::default()
        },
    );
    assert!(s.wait(Duration::from_secs(5)));
    let v = out.lock().unwrap().clone();
    assert_eq!(v.len(), 4000);
    assert!(v[0].norm() < 0.01 && v[3999].norm() < 0.01);
    assert!((v[2000].norm() - 0.5).abs() < 1e-6);
    assert!(s.stats().timed_out);
}

#[test]
fn stop_always_works() {
    // an endless payload into a paced sink: stop ends it within a block
    let (sink, out) = keep(100_000.0, true);
    let mut s = TxSession::start(
        sink,
        Box::new(Carrier {
            rate: 100_000.0,
            level: 1.0,
        }),
        SessionConfig::default(),
    );
    std::thread::sleep(Duration::from_millis(100));
    assert!(s.running());
    let t = Instant::now();
    s.stop();
    assert!(t.elapsed() < Duration::from_millis(200));
    let n = out.lock().unwrap().len();
    std::thread::sleep(Duration::from_millis(50));
    assert_eq!(out.lock().unwrap().len(), n, "nothing after stop");
    assert!(s.stats().stopped);
    // the handle and the emergency stop
    let (sink, _) = keep(100_000.0, true);
    let s = TxSession::start(
        sink,
        Box::new(Carrier {
            rate: 100_000.0,
            level: 1.0,
        }),
        SessionConfig::default(),
    );
    s.stop_handle().stop();
    let mut s = s;
    assert!(s.wait(Duration::from_secs(1)));
    let (sink, _) = keep(100_000.0, true);
    let mut s = TxSession::start(
        sink,
        Box::new(Carrier {
            rate: 100_000.0,
            level: 1.0,
        }),
        SessionConfig::default(),
    );
    std::thread::sleep(Duration::from_millis(20));
    stop_all();
    assert!(s.wait(Duration::from_secs(1)));
    assert!(s.stats().stopped);
}

#[test]
fn identification_at_interval_and_end() {
    let (sink, out) = keep(8000.0, false);
    let mut s = TxSession::start(
        sink,
        Box::new(Silence {
            rate: 8000.0,
            left: None,
        }),
        SessionConfig {
            time_limit_s: Some(40.0),
            id: Some(IdConfig {
                callsign: "LY1ABC".into(),
                wpm: 25.0,
                interval_s: 10.0,
                tone_hz: 0.0,
            }),
            ..SessionConfig::default()
        },
    );
    assert!(s.wait(Duration::from_secs(20)));
    let st = s.stats();
    let v = out.lock().unwrap().clone();
    assert_eq!(v.len(), 40 * 8000, "{:?} {st:?}", s.log());
    // the ID is 39 936 samples (about 5 s): at 10 s, at 10 s + ID + 10 s, and at the end
    assert_eq!(st.ids_sent, 3, "{:?}", s.log());
    // the last identification ends at the time limit; the signal before 10 s is silence
    assert!(v[..10 * 8000].iter().all(|c| c.norm() == 0.0));
    assert!(v[10 * 8000..11 * 8000].iter().any(|c| c.norm() > 0.5));
    assert!(v[v.len() - 8000 * 3..].iter().any(|c| c.norm() > 0.5));
}

#[test]
fn checked_start_refuses_and_logs() {
    let audit = Arc::new(AuditLog::new());
    let plan = TxPlan {
        duration_s: Some(5.0),
        power_w: 5.0,
        ..TxPlan::centred(Target::Radio, "nfm", 145.5e6, 12.5e3)
    };
    let cfg = SessionConfig {
        target: Target::Radio,
        audit: Some(audit.clone()),
        ..SessionConfig::default()
    };
    let safe = SafetyConfig::default();
    let r = start_checked(
        &safe,
        &plan,
        Box::new(DummyLoad::new(8000.0, false)),
        Box::new(Carrier {
            rate: 8000.0,
            level: 0.1,
        }),
        cfg.clone(),
    );
    assert!(matches!(r, Err(Refusal::RadioOutputOff)));
    assert_eq!(audit.recent(10)[0].result, "refused");
    // licensed and enabled: it runs, identifies, and ends at the asked length
    let safe = SafetyConfig {
        licence: LicenceClass::Entry,
        callsign: "LY1ABC".into(),
        radio_output: true,
        id_wpm: 40.0,
        ..SafetyConfig::default()
    };
    let mut s = start_checked(
        &safe,
        &plan,
        Box::new(DummyLoad::new(8000.0, false)),
        Box::new(Carrier {
            rate: 8000.0,
            level: 0.1,
        }),
        cfg,
    )
    .unwrap();
    assert!(s.wait(Duration::from_secs(5)));
    let st = s.stats();
    assert_eq!(st.samples, 5 * 8000);
    assert_eq!(st.ids_sent, 1);
    let last = audit.recent(1)[0].clone();
    assert_eq!(
        (last.result.as_str(), last.path.as_str()),
        ("sent", "radio")
    );
    assert!((last.seconds - 5.0).abs() < 1e-9);
}
