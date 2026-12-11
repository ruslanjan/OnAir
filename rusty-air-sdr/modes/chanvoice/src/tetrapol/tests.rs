// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::codec::{UHF, VHF};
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

fn check_control(d: &[Decode]) {
    let s: Vec<&str> = d.iter().map(|d| d.summary.as_str()).collect();
    let has = |p: &dyn Fn(&Decode) -> bool| d.iter().any(p);
    assert!(
        has(&|d| f(d, "type") == "system_info"
            && f(d, "country") == "33"
            && f(d, "system") == "7"
            && f(d, "cell") == "18"
            && f(d, "rsw") == "3"
            && f(d, "la") == "101"
            && f(d, "scramble") == "5"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "group_activation"
            && f(d, "group") == "1234"
            && f(d, "channel") == "40"
            && f(d, "encrypted") == "false"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "group_activation"
            && f(d, "group") == "1235"
            && f(d, "encrypted") == "true"),
        "{s:#?}"
    );
    assert!(
        has(&|d| d.summary.contains("D_NEIGHBOURING_CELL") && d.summary.contains("ch 52")),
        "{s:#?}"
    );
    assert!(has(&|d| d.summary.contains("RCH: ACK 0.1.0x123")), "{s:#?}");
    assert!(
        has(&|d| d.summary.contains("PCH:") && d.summary.contains("paged 0.0.0x4d2")),
        "{s:#?}"
    );
    assert_eq!(
        d.iter().filter(|d| f(d, "type") == "system_info").count(),
        1,
        "{s:#?}"
    );
}

#[test]
fn control_channel() {
    for (band, inv, snr, cfo, ppm) in [
        (UHF, false, 30.0, 0.0, 0.0),
        (UHF, false, 11.0, 1500.0, 0.0),
        (UHF, true, 12.0, 3000.0, 100.0),
        // VHF coding has no precoding against the transmission differential: one bit error spoils the rest of the frame
        (VHF, true, 25.0, -800.0, 50.0),
    ] {
        let mut g = signal::TetrapolGen::new(ID, 0, band, inv, snr, cfo, ppm);
        let mut r = rx::TetrapolRx::new();
        let d = run(&mut g, &mut r, 9.0, 4096);
        assert!(
            !d.iter().any(|d| f(d, "type") == "call"),
            "{snr} dB: a call on a control channel"
        );
        check_control(&d);
    }
}

#[test]
fn traffic_channel() {
    for (scene, enc, snr, cfo) in [(1, false, 14.0, 600.0), (2, true, 20.0, -400.0)] {
        let mut g = signal::TetrapolGen::new(ID, scene, UHF, false, snr, cfo, 20.0);
        let mut r = rx::TetrapolRx::new();
        let d = run(&mut g, &mut r, 9.0, 4096);
        let s: Vec<&str> = d.iter().map(|d| d.summary.as_str()).collect();
        let calls: Vec<&Decode> = d.iter().filter(|d| f(d, "type") == "call").collect();
        assert!(!calls.is_empty(), "{s:#?}");
        let c = calls
            .iter()
            .find(|c| f(c, "voice_frames") == VOICE_FRAMES.to_string());
        assert!(c.is_some(), "{s:#?}");
        let c = c.unwrap();
        assert_eq!(
            f(c, "encrypted"),
            if enc { "true" } else { "false" },
            "{s:#?}"
        );
        assert_eq!(f(c, "talker"), TALKER, "{s:#?}");
    }
}

#[test]
fn block_sizes_agree() {
    let mut res = Vec::new();
    for b in [1, 37, 4096] {
        let mut g = signal::TetrapolGen::new(ID, 0, UHF, false, 16.0, 300.0, 0.0);
        let mut r = rx::TetrapolRx::new();
        let d: Vec<String> = run(&mut g, &mut r, 6.0, b)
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
    let mut r = rx::TetrapolRx::new();
    let mut out = RxOutput::default();
    r.process(&[], &mut out);
    let mut rng = crate::common::Rng::new(3);
    let v: Vec<Complex32> = (0..200_000)
        .map(|_| Complex32::new(rng.gauss(), rng.gauss()))
        .collect();
    r.process(&v, &mut out);
    r.process(&[Complex32::new(f32::NAN, f32::INFINITY); 500], &mut out);
    r.process(&[Complex32::new(0.0, 0.0); 5000], &mut out);
    assert!(r.set_param("coding", "VHF").is_ok());
    assert!(r.set_param("polarity", "x").is_err());
    let _ = r.status();
}
