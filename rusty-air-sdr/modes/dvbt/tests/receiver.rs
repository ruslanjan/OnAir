// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The modes as the application sees them: generator, receiver, decodes, status; junk input.

mod common;

use common::*;
use rusty_air_sdr_core::{Complex32, Decode, ModeDef, RxOutput};
use rusty_air_sdr_dsp::resample::Resampler;
use rusty_air_sdr_mode_dvbt::MODES;
use rusty_air_sdr_mode_dvbt::dvbt::core::Params;
use rusty_air_sdr_mode_dvbt::dvbt::modulator::DvbtModulator;
use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};

const FS: f64 = 64e6 / 7.0;

fn mode(id: &str) -> &'static ModeDef {
    MODES.iter().find(|m| m.info.id.0 == id).expect("mode")
}

/// Runs a receiver over a signal; the decodes and the last status text.
fn receive(
    id: &str,
    x: &[Complex32],
    block: usize,
    params: &[(&str, &str)],
) -> (Vec<Decode>, String, bool) {
    let mut rx = (mode(id).receiver)();
    for (k, v) in params {
        rx.set_param(k, v).expect("param");
    }
    let mut out = RxOutput::default();
    for c in x.chunks(block.max(1)) {
        rx.process(c, &mut out);
    }
    let st = rx.status();
    (out.decodes, st.text, st.locked)
}

fn generated(id: &str, seconds: f64, snr: f64) -> Vec<Complex32> {
    let mut g = (mode(id).generator.expect("generator"))();
    let mut x = vec![Complex32::new(0.0, 0.0); (seconds * FS) as usize];
    g.generate(&mut x);
    add_noise(&mut x, snr, 21);
    x
}

fn summaries(d: &[Decode]) -> Vec<String> {
    d.iter().map(|d| d.summary.clone()).collect()
}

#[test]
fn modes_are_listed() {
    let ids: Vec<&str> = MODES.iter().map(|m| m.info.id.0).collect();
    assert_eq!(ids, ["dvb", "tv_auto"]);
    for m in MODES {
        assert_eq!(m.info.sample_rate, FS);
        assert_eq!((m.receiver)().mode(), m.info.id);
        assert_eq!((m.generator.unwrap())().mode(), m.info.id);
    }
}

#[test]
fn dvb_receives_its_generator() {
    let x = generated("dvb", 0.6, 25.0);
    let (d, text, locked) = receive("dvb", &x, 4096, &[]);
    let s = summaries(&d);
    eprintln!("{s:#?}\n{text}");
    assert!(
        s.iter()
            .any(|v| v.starts_with("Signal: DVB-T2 8K GI 1/8 PP2, PLP 0 64-QAM 2/3 rotated")),
        "{s:?}"
    );
    assert!(s.iter().any(|v| v.starts_with("Service ")), "{s:?}");
    assert!(locked, "{text}");
}

#[test]
fn tv_auto_receives_its_generator() {
    let x = generated("tv_auto", 0.5, 25.0);
    let (d, text, locked) = receive("tv_auto", &x, 4096, &[]);
    let s = summaries(&d);
    eprintln!("{s:#?}\n{text}");
    assert!(
        s.iter()
            .any(|v| v.starts_with("Signal: DVB-T 2K GI 1/8 16-QAM 2/3")),
        "{s:?}"
    );
    assert!(s.iter().any(|v| v.starts_with("Service ")), "{s:?}");
    assert!(locked, "{text}");
}

/// A DVB-T channel of `bw` MHz at the input rate.
fn dvbt_channel(bw: f64, seconds: f64) -> Vec<Complex32> {
    let native = 8e6 * bw / 7.0;
    let p = Params {
        mode: 0,
        guard: 2,
        modulation: 1,
        cr_hp: 1,
        cr_lp: 1,
        ..Default::default()
    };
    let mut ts = TsGen::new(TsGenConfig::default());
    let mut m = DvbtModulator::new(p, Box::new(move || ts.next_packet()));
    let mut x = Vec::new();
    while (x.len() as f64) < seconds * native {
        m.next_symbol(&mut x);
    }
    let mut rs = Resampler::with_passband(native, FS, 0.95);
    let mut y = Vec::new();
    rs.process(&x, &mut y);
    y
}

#[test]
fn tv_auto_finds_a_7_mhz_channel() {
    let mut x = dvbt_channel(7.0, 0.6);
    add_noise(&mut x, 25.0, 4);
    let (d, text, _) = receive("tv_auto", &x, 4096, &[]);
    let s = summaries(&d);
    eprintln!("{s:#?}\n{text}");
    assert!(s.iter().any(|v| v.starts_with("Signal: DVB-T 2K")), "{s:?}");
    let sig = d.iter().find(|d| d.summary.starts_with("Signal")).unwrap();
    assert!(
        format!("{:?}", sig.fields).contains("bandwidth_mhz"),
        "{:?}",
        sig.fields
    );
}

#[test]
fn dvb_with_6_mhz_parameter() {
    let mut x = dvbt_channel(6.0, 0.4);
    add_noise(&mut x, 25.0, 5);
    let (d, text, _) = receive(
        "dvb",
        &x,
        4096,
        &[("bandwidth", "6 MHz"), ("standard", "DVB-T")],
    );
    let s = summaries(&d);
    eprintln!("{s:#?}\n{text}");
    assert!(s.iter().any(|v| v.starts_with("Signal: DVB-T 2K")), "{s:?}");
    assert!(s.iter().any(|v| v.starts_with("Service ")), "{s:?}");
}

#[test]
fn tv_auto_reports_other_signals() {
    // 2 MHz of band-limited noise (not DVB): not recognised, with its bandwidth
    let mut n = Noise::new(9);
    let raw: Vec<Complex32> = (0..(1.3 * FS) as usize)
        .map(|_| {
            let (a, b) = n.gauss();
            Complex32::new(a as f32, b as f32)
        })
        .collect();
    let mut rs = Resampler::with_passband(2.2e6, FS, 0.9);
    let mut x = Vec::new();
    rs.process(&raw[..(1.3 * 2.2e6) as usize], &mut x);
    add_noise(&mut x, 20.0, 6);
    let (d, text, locked) = receive("tv_auto", &x, 8192, &[]);
    let s = summaries(&d);
    eprintln!("{s:#?}\n{text}");
    assert!(!locked);
    let nr = d
        .iter()
        .find(|d| d.summary.starts_with("Not recognised"))
        .expect("a not-recognised decode");
    let f = format!("{:?}", nr.fields);
    assert!(f.contains("occupied_bandwidth_hz"), "{f}");
    assert!(s.iter().filter(|v| v.starts_with("Not recognised")).count() == 1);
    let mhz: f64 = nr
        .summary
        .split("bandwidth ")
        .nth(1)
        .and_then(|t| t.split(' ').next())
        .and_then(|t| t.parse().ok())
        .unwrap();
    assert!((1.6..2.3).contains(&mhz), "{mhz}");
}

#[test]
fn junk_does_not_panic() {
    let mut n = Noise::new(1);
    let mut junk: Vec<Complex32> = (0..300_000)
        .map(|i| {
            let (a, b) = n.gauss();
            match i % 9973 {
                0 => Complex32::new(f32::NAN, 1.0),
                1 => Complex32::new(f32::INFINITY, f32::NEG_INFINITY),
                2 => Complex32::new(1e30, -1e30),
                _ => Complex32::new(a as f32, b as f32),
            }
        })
        .collect();
    junk.extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), 50_000));
    junk.extend(std::iter::repeat_n(
        Complex32::new(f32::NAN, f32::NAN),
        50_000,
    ));
    for m in MODES {
        let mut rx = (m.receiver)();
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        for (i, c) in junk.chunks(4096).enumerate() {
            rx.process(c, &mut out);
            if i == 40 {
                rx.reset();
            }
        }
        let _ = rx.status();
        for key in ["standard", "bandwidth", "plp", "low_priority"] {
            assert!(rx.set_param(key, "nonsense").is_err());
        }
        assert!(rx.set_param("plp", "300").is_err());
        assert!(rx.set_param("bandwidth", "7 MHz").is_ok());
        rx.process(&junk[..10_000], &mut out);
        // a burst of a real signal cut short
        let x = generated(m.info.id.0, 0.05, 30.0);
        rx.process(&x, &mut out);
        rx.process(&junk[..1000], &mut out);
    }
}
