// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Receiver-level tests: every mode's generator through its receiver (with noise at stated SNRs and tuning
//! errors), block-size independence, bad input, settings.

use crate::MODES;
use crate::rx::{HamsciRx, Kind};
use crate::signal::{GenOptions, HamsciGen};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeDef, ModeId, Receiver, RxOutput};

fn def(id: &str) -> &'static ModeDef {
    MODES.iter().find(|d| d.info.id.0 == id).expect("mode")
}

#[derive(Default)]
struct Got {
    decodes: Vec<String>,
    text: String,
    tables: Vec<rusty_air_sdr_core::TableOut>,
    images: usize,
}

fn run_rx(
    rx: &mut dyn Receiver,
    g: &mut dyn Generator,
    seconds: f64,
    rate: f64,
    block: usize,
) -> Got {
    let mut got = Got::default();
    let total = (seconds * rate) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        got.decodes
            .extend(out.decodes.iter().map(|d| d.summary.clone()));
        for t in &out.text {
            got.text.push_str(&t.text);
        }
        for t in out.tables.drain(..) {
            got.tables.retain(|o| o.key != t.key);
            got.tables.push(t);
        }
        for i in &out.images {
            assert!(i.is_valid(), "{:?}", i);
        }
        got.images += out.images.len();
        done += n;
    }
    got
}

fn run_mode(id: &str, o: &GenOptions, seconds: f64) -> Got {
    let d = def(id);
    let mut rx = (d.receiver)();
    rx.set_tuning(d.info.default_frequency, 0.0);
    let kind = kind_of(id);
    let mut g = HamsciGen::new(d.info.id, kind, d.info.sample_rate, o);
    run_rx(rx.as_mut(), &mut g, seconds, d.info.sample_rate, 4096)
}

fn kind_of(id: &str) -> Kind {
    use crate::evt::EvtKind::*;
    match id {
        "qrss_grabber" => Kind::Qrss,
        "dfcw_grabber" => Kind::Dfcw,
        "fsk441" => Kind::Fsk441,
        "iscat" => Kind::Iscat,
        "pi4" => Kind::Pi4,
        "throb" => Kind::Throb,
        "jt6m" => Kind::Jt6m,
        "supersid_vlf" => Kind::Sid,
        "riometer" => Kind::Riometer,
        "pulsar_folding" => Kind::Pulsar,
        "schumann_resonance_monitor" => Kind::Evt(Schumann),
        "whistler_and_tweek_detector" => Kind::Evt(Whistler),
        "moon_echo_eme_test" => Kind::Evt(Eme),
        "radio_jove" => Kind::Evt(Jove),
        "e_callisto_solar_bursts" => Kind::Evt(Callisto),
        _ => Kind::Evt(Aurora),
    }
}

fn opts(snr: f64, off: f64) -> GenOptions {
    GenOptions {
        snr_db: snr,
        offset_hz: off,
        ..GenOptions::default()
    }
}

fn squash(s: &str) -> String {
    s.chars().filter(|c| !c.is_whitespace()).collect()
}

#[test]
fn table_is_complete() {
    assert_eq!(MODES.len(), 16);
    for d in MODES {
        assert!(rusty_air_sdr_core::GROUPS.contains(&d.info.group), "{}", d.info.id);
        assert!(d.info.source_rate >= d.info.sample_rate);
    }
}

#[test]
fn fsk441_pings() {
    // 20 dB and +4 dB in 2500 Hz with 100 Hz of tuning error
    for (snr, off) in [(20.0, 0.0), (4.0, 100.0)] {
        let g = run_mode("fsk441", &opts(snr, off), 24.0);
        let ok = g.decodes.iter().filter(|d| d.contains("W9XYZ")).count();
        assert!(ok >= 3, "{snr} dB: {:?}", g.decodes);
    }
}

#[test]
fn jt6m_pings() {
    for (snr, off) in [(20.0, 0.0), (0.0, -60.0)] {
        let g = run_mode("jt6m", &opts(snr, off), 30.0);
        let all: String = g.decodes.concat();
        assert!(
            all.contains("W9XYZ") || all.contains("K1JT"),
            "{snr} dB: {:?}",
            g.decodes
        );
    }
}

#[test]
fn iscat_messages() {
    for (snr, off, v) in [(10.0, 0.0, 0), (-3.0, 40.0, 1)] {
        let o = GenOptions {
            variant: v,
            ..opts(snr, off)
        };
        let g = run_mode("iscat", &o, 30.0);
        assert!(
            g.decodes.iter().any(|d| d.starts_with("CQ DX K1JT FN20")),
            "{snr} dB {v}: {:?}",
            g.decodes
        );
    }
}

#[test]
fn pi4_message() {
    // -15 dB in 2500 Hz, 30 Hz off
    let g = run_mode("pi4", &opts(-15.0, 30.0), 37.0);
    assert!(
        g.decodes.iter().any(|d| d.starts_with("PI4ABC")),
        "{:?}",
        g.decodes
    );
}

#[test]
fn throb_text() {
    for (snr, v) in [(15.0, 0), (10.0, 5)] {
        let o = GenOptions {
            variant: v,
            ..opts(snr, 20.0)
        };
        let g = run_mode("throb", &o, 45.0);
        assert!(
            squash(&g.text).contains("W1AW"),
            "{snr} dB variant {v}: {:?}",
            g.text
        );
    }
}

#[test]
fn qrss_and_dfcw_text() {
    let g = run_mode("qrss_grabber", &opts(10.0, 7.0), 130.0);
    assert!(g.text.contains("CQ"), "{:?}", g.text);
    assert!(g.images > 0 && g.tables.iter().any(|t| t.key == "qrss"));
    let g = run_mode("dfcw_grabber", &opts(10.0, 0.0), 200.0);
    assert!(g.text.contains("CQ"), "{:?}", g.text);
}

#[test]
fn science_monitors() {
    let g = run_mode("supersid_vlf", &GenOptions::default(), 30.0);
    let t = g
        .tables
        .iter()
        .find(|t| t.key == "stations")
        .expect("table");
    let heard: Vec<&str> = t
        .rows
        .iter()
        .filter(|r| r[6] == "yes")
        .map(|r| r[0].as_str())
        .collect();
    assert!(
        heard.contains(&"NAA") && heard.contains(&"NLK") && heard.contains(&"NPM"),
        "{heard:?}"
    );
    let g = run_mode("riometer", &GenOptions::default(), 125.0);
    let t = g
        .tables
        .iter()
        .find(|t| t.key == "riometer")
        .expect("table");
    let p: f64 = t.rows[0][0].parse().unwrap();
    assert!((p + 17.0).abs() < 1.0, "{p}");
}

#[test]
fn pulsar_detected() {
    use crate::pulsar::{PulsarConfig, PulsarSignal};
    let d = def("pulsar_folding");
    let rate = d.info.sample_rate;
    let mut rx = HamsciRx::new(d.info.id, Kind::Pulsar, rate);
    rx.set_tuning(408e6, 0.0);
    let c = PulsarConfig {
        rate_hz: rate,
        period_s: 0.714520,
        dm: 26.76,
        ..PulsarConfig::default()
    };
    let mut g = PulsarSignal::new(c, 0.3, 4);
    let mut buf = vec![Complex32::default(); 1 << 16];
    let mut out = RxOutput::default();
    let mut found = Vec::new();
    let mut n = 0usize;
    while n < (21.0 * rate) as usize {
        g.fill(&mut buf, 0.2);
        out.clear();
        rx.process(&buf, &mut out);
        found.extend(out.decodes.iter().map(|d| d.summary.clone()));
        n += buf.len();
    }
    for _ in 0..600 {
        std::thread::sleep(std::time::Duration::from_millis(10));
        out.clear();
        rx.process(&buf[..16], &mut out);
        found.extend(out.decodes.iter().map(|d| d.summary.clone()));
        if !found.is_empty() {
            break;
        }
    }
    assert!(
        found.iter().any(|s| s.contains("B0329+54 detected")),
        "{found:?} {}",
        rx.status().text
    );
}

#[test]
fn event_monitors() {
    let g = run_mode("schumann_resonance_monitor", &GenOptions::default(), 90.0);
    let t = g.tables.iter().find(|t| t.key == "summary").expect("table");
    let m1 = t.rows.iter().find(|r| r[0] == "mode 1").expect("mode 1");
    let f: f64 = m1[1].split(' ').next().unwrap().parse().unwrap();
    assert!((f - 7.83).abs() < 0.8, "{m1:?}");
    assert!(g.images >= 2);
    let g = run_mode("whistler_and_tweek_detector", &GenOptions::default(), 60.0);
    assert!(
        g.decodes.iter().any(|d| d.starts_with("whistler"))
            && g.decodes.iter().any(|d| d.starts_with("tweek")),
        "{:?}",
        g.decodes
    );
    let g = run_mode("moon_echo_eme_test", &GenOptions::default(), 60.0);
    assert!(
        g.decodes.iter().filter(|d| d.starts_with("echo")).count() >= 1,
        "{:?}",
        g.decodes
    );
    let g = run_mode("aurora_es_tep_beacons", &GenOptions::default(), 60.0);
    assert!(
        g.decodes.iter().any(|d| d.contains("Doppler-spread")),
        "{:?}",
        g.decodes
    );
    let g = run_mode("radio_jove", &GenOptions::default(), 10.0);
    assert!(
        g.decodes.iter().filter(|d| d.starts_with("burst")).count() >= 2,
        "{:?}",
        g.decodes
    );
    let g = run_mode("e_callisto_solar_bursts", &GenOptions::default(), 12.0);
    assert!(
        g.decodes.iter().any(|d| d.contains("drifting burst")),
        "{:?}",
        g.decodes
    );
}

#[test]
fn block_sizes_give_the_same_decodes() {
    for id in ["fsk441", "moon_echo_eme_test"] {
        let d = def(id);
        let secs = if id == "fsk441" { 12.0 } else { 20.0 };
        let mut res = Vec::new();
        for block in [1usize, 37, 4096] {
            let mut rx = (d.receiver)();
            let mut g = HamsciGen::new(
                d.info.id,
                kind_of(id),
                d.info.sample_rate,
                &GenOptions::default(),
            );
            let got = run_rx(rx.as_mut(), &mut g, secs, d.info.sample_rate, block);
            assert!(!got.decodes.is_empty(), "{id} block {block}");
            res.push(got.decodes);
        }
        assert!(res[0] == res[1] && res[1] == res[2], "{id}: {res:?}");
    }
}

#[test]
fn noise_alone_gives_nothing() {
    for id in [
        "fsk441",
        "jt6m",
        "iscat",
        "throb",
        "moon_echo_eme_test",
        "aurora_es_tep_beacons",
    ] {
        let d = def(id);
        let mut rx = (d.receiver)();
        let mut r = Rng::new(77);
        let n = (40.0 * d.info.sample_rate) as usize;
        let x: Vec<Complex32> = (0..n)
            .map(|_| Complex32::new((0.1 * r.gauss()) as f32, (0.1 * r.gauss()) as f32))
            .collect();
        let mut out = RxOutput::default();
        let mut decs = 0;
        let mut text = String::new();
        for c in x.chunks(4096) {
            out.clear();
            rx.process(c, &mut out);
            decs += out.decodes.len();
            for t in &out.text {
                text.push_str(&t.text);
            }
        }
        assert!(
            decs == 0 && text.is_empty(),
            "{id}: {decs} decodes, text {text:?}"
        );
    }
}

#[test]
fn bad_input_and_settings() {
    let mut r = Rng::new(5);
    for d in MODES {
        let mut rx = (d.receiver)();
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
        junk[10] = Complex32::new(1e30, -1e30);
        rx.process(&junk, &mut out);
        let big: Vec<Complex32> = (0..20_000)
            .map(|_| Complex32::new((1e4 * r.gauss()) as f32, (r.uni() * 3.0) as f32))
            .collect();
        rx.process(&big, &mut out);
        rx.process(&vec![Complex32::new(1.0, 0.0); 10_000], &mut out);
        for p in rx.params() {
            assert!(
                rx.set_param(&p.key, &p.value).is_ok(),
                "{} {}",
                d.info.id,
                p.key
            );
            assert!(
                rx.set_param(&p.key, "\u{1}bad").is_err()
                    || matches!(p.kind, rusty_air_sdr_core::ParamKind::Text),
                "{} {}",
                d.info.id,
                p.key
            );
        }
        assert!(rx.set_param("no-such", "1").is_err());
        rx.set_tuning(f64::NAN, 1e12);
        rx.reset();
        rx.process(&junk[..100], &mut out);
        let _ = rx.status();
        assert_eq!(rx.mode(), d.info.id);
    }
    let mut rx = HamsciRx::new(ModeId("throb"), Kind::Throb, 12_000.0);
    assert!(rx.set_param("variant", "ThrobX2").is_ok());
    assert!(rx.params()[0].value == "ThrobX2");
}
