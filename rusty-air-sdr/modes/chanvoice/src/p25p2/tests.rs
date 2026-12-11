// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::signal::*;
use super::*;
use rusty_air_sdr_core::{Complex32, Decode, RxOutput};

fn run(g: &mut dyn Generator, r: &mut dyn Receiver, secs: f64, block: usize) -> Vec<Decode> {
    let total = (secs * RATE) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let mut v = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        r.process(&buf[..n], &mut out);
        v.append(&mut out.decodes);
        done += n;
    }
    v
}

fn f<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|x| x.0 == k)
        .map(|x| x.1.as_str())
        .unwrap_or("")
}

/// `exact`: every voice frame counted.
fn check(d: &[Decode], sc: &Scene, exact: bool) {
    let s: Vec<&str> = d.iter().map(|d| d.summary.as_str()).collect();
    let has = |p: &dyn Fn(&Decode) -> bool| d.iter().any(p);
    assert!(
        has(&|d| f(d, "type") == "network" && f(d, "wacn") == "BEE00" && f(d, "system") == "3A5"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "site" && f(d, "rfss") == "1" && f(d, "site") == "2"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "adjacent_site" && f(d, "site") == "3"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "iden_up" && f(d, "base_hz") == "851006250"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "grant"
            && f(d, "tg") == "3003"
            && f(d, "src") == "5555"
            && f(d, "freq_hz") == "851206250"),
        "{s:#?}"
    );
    let calls: Vec<&Decode> = d.iter().filter(|d| f(d, "type") == "call").collect();
    assert_eq!(calls.len(), 2, "{s:#?}");
    for (slot, src, dst, enc, em) in [
        (1, "1234567", "1001", "false", "false"),
        (2, "7654321", "2002", "true", "true"),
    ] {
        let c = calls.iter().find(|c| f(c, "slot") == slot.to_string());
        assert!(c.is_some(), "{s:#?}");
        let c = c.unwrap();
        assert_eq!(
            (
                f(c, "src"),
                f(c, "dst"),
                f(c, "encrypted"),
                f(c, "emergency")
            ),
            (src, dst, enc, em),
            "{s:#?}"
        );
        assert_eq!(f(c, "ended_by"), "MAC_END_PTT", "{s:#?}");
        let want = voice_frames(sc, slot);
        let got: usize = f(c, "voice_frames").parse().unwrap_or(0);
        if exact {
            assert_eq!(got, want, "{s:#?}");
        } else {
            assert!(
                got * 10 >= want * 9 && got <= want,
                "{got} of {want}: {s:#?}"
            );
        }
        if enc == "true" {
            assert!(f(c, "alg") == "0x84" && f(c, "key") == "4660", "{s:#?}");
        }
    }
}

#[test]
fn two_slots() {
    let sc = demo_scene();
    for (snr, cfo, ppm, exact) in [
        (30.0, 0.0, 0.0, true),
        (11.0, 1200.0, 0.0, false),
        (12.0, -2000.0, 80.0, false),
    ] {
        let mut g = P25p2Gen::new(ID, &sc, snr, cfo, ppm);
        let mut r = rx::P25p2Rx::new();
        let secs = g.len() as f64 / RATE;
        check(&run(&mut g, &mut r, secs, 4096), &sc, exact);
    }
}

#[test]
fn scrambled() {
    let mut sc = demo_scene();
    sc.scramble = true;
    let mut g = P25p2Gen::new(ID, &sc, 25.0, 500.0, 0.0);
    let mut r = rx::P25p2Rx::new();
    r.set_param("wacn", "BEE00").unwrap();
    r.set_param("system", "3A5").unwrap();
    r.set_param("nac", "293").unwrap();
    let secs = g.len() as f64 / RATE;
    check(&run(&mut g, &mut r, secs, 4096), &sc, true);
}

#[test]
fn block_sizes_agree() {
    let sc = demo_scene();
    let mut res = Vec::new();
    for b in [1, 37, 4096] {
        let mut g = P25p2Gen::new(ID, &sc, 18.0, 300.0, 0.0);
        let mut r = rx::P25p2Rx::new();
        let secs = g.len() as f64 / RATE;
        let d: Vec<String> = run(&mut g, &mut r, secs, b)
            .into_iter()
            .map(|d| d.summary)
            .collect();
        res.push(d);
    }
    assert!(!res[0].is_empty());
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn junk_does_not_panic() {
    let mut r = rx::P25p2Rx::new();
    let mut out = RxOutput::default();
    r.process(&[], &mut out);
    let mut rng = crate::common::Rng::new(3);
    let v: Vec<Complex32> = (0..200_000)
        .map(|_| Complex32::new(rng.gauss(), rng.gauss()))
        .collect();
    r.process(&v, &mut out);
    r.process(&[Complex32::new(f32::NAN, f32::INFINITY); 500], &mut out);
    r.process(&[Complex32::new(0.0, 0.0); 5000], &mut out);
    assert!(r.set_param("nac", "293").is_ok());
    assert!(r.set_param("nac", "12345").is_err());
    assert!(r.set_param("x", "1").is_err());
    let _ = r.status();
}

#[test]
fn voice_to_codec_clear_calls_only() {
    let n = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0));
    let _g = crate::common::test_codec::install("ambe2", 12, n.clone());
    let sc = demo_scene();
    let mut g = P25p2Gen::new(ID, &sc, 30.0, 0.0, 0.0);
    let mut r = rx::P25p2Rx::new();
    let secs = g.len() as f64 / RATE;
    let d = run(&mut g, &mut r, secs, 4096);
    let frames = |enc: &str| -> u64 {
        d.iter()
            .filter(|x| f(x, "encrypted") == enc)
            .filter_map(|x| f(x, "voice_frames").parse::<u64>().ok())
            .sum()
    };
    let (clear, enc) = (frames("false"), frames("true"));
    let got = n.load(std::sync::atomic::Ordering::Relaxed);
    assert!(clear > 0 && enc > 0, "clear {clear}, encrypted {enc}");
    // frames before the ESS / MAC said "clear" are not played
    assert!(
        got > 0 && got <= clear,
        "decoded {got}, clear {clear}, encrypted {enc}"
    );
    assert_eq!(r.voice_frames_decoded(), got);
}
