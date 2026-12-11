// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::plan::Service;
use super::signal::{ChvGen, demo_scene};
use super::*;
use rusty_air_sdr_core::{Complex32, Decode, Generator, RxOutput};

fn run(svc: Service, snr: f64, cfo: f64, secs: f64, block: usize) -> Vec<Decode> {
    run_ppm(svc, snr, cfo, 0.0, secs, block)
}

/// `ppm`: the clock error of the data bursts.
fn run_ppm(svc: Service, snr: f64, cfo: f64, ppm: f64, secs: f64, block: usize) -> Vec<Decode> {
    let rate = rate_of(svc);
    let mut sc = demo_scene(svc, 0, rate, snr);
    for t in &mut sc.tx {
        t.cfo_hz = cfo;
        t.clock_ppm = ppm;
    }
    let mut g = ChvGen::new(id_of(svc), sc);
    let mut r = receiver(svc);
    let total = (secs * rate) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        r.process(&buf[..n], &mut out);
        dec.append(&mut out.decodes);
        done += n;
    }
    dec
}

fn f<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|x| x.0 == k)
        .map(|x| x.1.as_str())
        .unwrap_or("")
}

fn calls(d: &[Decode]) -> Vec<(String, String, String)> {
    let mut v: Vec<_> = d
        .iter()
        .filter(|d| f(d, "type") == "call")
        .map(|d| {
            (
                f(d, "channel").to_owned(),
                f(d, "demod").to_owned(),
                f(d, "tone").to_owned(),
            )
        })
        .collect();
    v.sort();
    v.dedup();
    v
}

#[test]
fn cb_calls_and_demods() {
    let d = run(Service::Cb, 20.0, 300.0, 8.0, 4096);
    for x in &d {
        eprintln!("{}", x.summary);
    }
    let c = calls(&d);
    let has = |ch: &str, dm: &str| c.iter().any(|x| x.0 == ch && x.1 == dm);
    assert!(
        has("19", "AM") && has("9", "FM") && has("16", "USB") && has("17", "LSB"),
        "{c:?}"
    );
}

#[test]
fn frs_tones() {
    let d = run(Service::Frs, 15.0, 1500.0, 6.5, 4096);
    let c = calls(&d);
    eprintln!("{c:?}");
    assert!(c.iter().any(|x| x.0 == "3" && x.2 == "88.5 Hz"), "{c:?}");
    assert!(c.iter().any(|x| x.0 == "17" && x.2 == "D023N"), "{c:?}");
    assert!(c.iter().any(|x| x.0 == "20"), "{c:?}");
}

#[test]
fn pmr_tones_blocks() {
    let a = run(Service::Pmr, 15.0, 0.0, 7.0, 37);
    let b = run(Service::Pmr, 15.0, 0.0, 7.0, 4096);
    let c = calls(&a);
    eprintln!("{c:?}");
    assert!(c.iter().any(|x| x.0 == "5" && x.2 == "67.0 Hz"), "{c:?}");
    assert!(
        c.iter()
            .any(|x| x.0 == "12" && (x.2 == "D754I" || x.2 == "D116N")),
        "{c:?}"
    );
    assert!(c.iter().any(|x| x.0 == "2"), "{c:?}");
    let s = |d: &[Decode]| d.iter().map(|x| x.summary.clone()).collect::<Vec<_>>();
    assert_eq!(s(&a), s(&b));
}

#[test]
fn ham_repeaters() {
    let c = calls(&run(Service::Ham, 15.0, -800.0, 6.5, 4096));
    eprintln!("{c:?}");
    assert!(
        c.iter().any(|x| x.2 == "123.0 Hz") && c.iter().any(|x| x.2 == "88.5 Hz") && c.len() >= 3,
        "{c:?}"
    );
}

#[test]
fn hf_voice() {
    let c = calls(&run(Service::HfVoice, 15.0, 0.0, 6.9, 4096));
    assert!(
        c.iter().any(|x| x.0 == "HFGCS 11175" && x.1 == "USB"),
        "{c:?}"
    );
}

#[test]
fn mdc1200() {
    let d = run_ppm(Service::Mdc, 16.0, 1000.0, 300.0, 6.0, 4096);
    let mut u: Vec<_> = d
        .iter()
        .filter(|d| f(d, "type") == "mdc1200")
        .map(|d| f(d, "unit").to_owned())
        .collect();
    u.sort();
    u.dedup();
    assert_eq!(
        u,
        ["1A2B", "C0DE"],
        "{:?}",
        d.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    // one sample at a time gives the same
    let a = run(Service::Mdc, 16.0, 1000.0, 3.0, 1);
    let b = run(Service::Mdc, 16.0, 1000.0, 3.0, 4096);
    let s = |d: &[Decode]| d.iter().map(|x| x.summary.clone()).collect::<Vec<_>>();
    assert!(!a.is_empty());
    assert_eq!(s(&a), s(&b));
}

#[test]
fn fleetsync() {
    let d = run_ppm(Service::Fsync, 16.0, -1000.0, -300.0, 6.0, 4096);
    let mut u: Vec<_> = d
        .iter()
        .filter(|d| f(d, "type") == "fleetsync")
        .map(|d| {
            (
                f(d, "fleet").to_owned(),
                f(d, "unit").to_owned(),
                f(d, "fleetsync2").to_owned(),
            )
        })
        .collect();
    u.sort();
    u.dedup();
    assert_eq!(
        u,
        [
            ("107".into(), "1772".into(), "false".into()),
            ("215".into(), "3041".into(), "true".into())
        ],
        "{:?}",
        d.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
}

#[test]
fn mic_finder() {
    let d = run(Service::Mic, 20.0, 0.0, 2.5, 65536);
    let m: Vec<_> = d.iter().filter(|d| f(d, "type") == "mic").collect();
    assert_eq!(m.len(), 3);
    assert!(m.iter().all(|x| f(x, "fm") == "true"));
}

#[test]
fn junk_does_not_panic() {
    for s in [
        Service::Cb,
        Service::Frs,
        Service::HfVoice,
        Service::Mdc,
        Service::Mic,
    ] {
        let mut r = receiver(s);
        let mut out = RxOutput::default();
        r.process(&[], &mut out);
        let mut rng = crate::common::Rng::new(5);
        let x: Vec<Complex32> = (0..50_000)
            .map(|i| match i % 7 {
                0 => Complex32::new(f32::NAN, 1.0),
                1 => Complex32::new(1e30, -1e30),
                _ => Complex32::new(rng.gauss(), rng.gauss()),
            })
            .collect();
        r.process(&x, &mut out);
        let _ = r.status();
        for p in r.params() {
            let _ = r.set_param(&p.key, &p.value);
            let _ = r.set_param(&p.key, "garbage");
        }
        r.set_tuning(f64::NAN, 0.0);
        r.reset();
        r.process(&x, &mut out);
    }
}
