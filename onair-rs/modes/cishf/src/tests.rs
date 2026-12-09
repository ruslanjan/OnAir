// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generator -> noise, frequency and clock offsets -> receiver tests of every mode. SNR in 3 kHz.

use crate::r#gen::{self as g, GenOpts};
use crate::rx::{self, CisGen, CisReceiver, Kind};
use crate::s4481;
use onair_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus};
use onair_mode_hfutil::common::Rng;

struct Run {
    text: String,
    decodes: Vec<Decode>,
    status: RxStatus,
}

fn run(sg: &mut dyn Generator, rx: &mut dyn Receiver, samples: usize, block: usize) -> Run {
    let mut text = String::new();
    let mut decodes = Vec::new();
    let mut buf = vec![Complex32::default(); block.max(1)];
    let mut out = RxOutput::default();
    let mut done = 0;
    while done < samples {
        let n = block.max(1).min(samples - done);
        sg.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        for t in &out.text {
            text.push_str(&t.text);
        }
        decodes.append(&mut out.decodes);
        done += n;
    }
    Run {
        text,
        decodes,
        status: rx.status(),
    }
}

fn cis_run(kind: Kind, burst: Vec<Complex32>, cfo: f64, ppm: f64, snr: f64, loops: f64, block: usize) -> Run {
    let id = ModeId("cis_test");
    let mut sg = CisGen::with(id, burst, cfo, ppm, Some(snr), 77);
    let n = (sg.period() as f64 * loops) as usize;
    let mut rx = CisReceiver::new(id, kind);
    run(&mut sg, &mut rx, n, block)
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields.iter().find(|(a, _)| a == k).map(|(_, v)| v.as_str())
}

// ---------------------------------------------------------------- BEE

fn bee_burst(traffic: f64, n: usize) -> (Vec<Complex32>, String, String) {
    let mut o = GenOpts {
        idle_sec: 1.0,
        ..Default::default()
    };
    if traffic >= 99.0 {
        o.idle_baud = 50.0;
        o.traffic_baud = 100.0;
        o.shift_hz = 250.0;
    }
    let m = rx::bee_test_msg(5, n);
    let hex: Vec<String> = m.chars.iter().map(|c| format!("{c:02X}")).collect();
    let key: Vec<String> = m.key.iter().map(|c| format!("{c:02X}")).collect();
    (g::gen_bee(&o, &[m]), hex.join(" "), key.join(" "))
}

fn bee_ok(r: &Run, hex: &str, key: &str) -> bool {
    r.decodes.iter().any(|d| {
        field(d, "end") == Some("end of message")
            && field(d, "text (hex)") == Some(hex)
            && field(d, "session key") == Some(key)
    })
}

#[test]
fn bee_decodes_with_offsets() {
    let (b, hex, key) = bee_burst(50.0, 40);
    let r = cis_run(Kind::Bee, b, 37.0, 60.0, 10.0, 1.3, 4096);
    assert!(bee_ok(&r, &hex, &key), "{:?}\n{}", r.decodes, r.text);
    // the generator puts the 1 bits on the lower tone
    assert!(r.decodes.iter().all(|d| field(d, "polarity") == Some("1 = lower tone")));
}

#[test]
fn bee_100_baud() {
    let (b, hex, key) = bee_burst(100.0, 40);
    let r = cis_run(Kind::Bee, b, -55.0, -40.0, 10.0, 1.3, 4096);
    assert!(bee_ok(&r, &hex, &key), "{:?}\n{}", r.decodes, r.text);
    assert!(r.decodes.iter().any(|d| field(d, "speed") == Some("100 Bd")));
}

#[test]
fn bee_low_snr() {
    let (b, hex, key) = bee_burst(50.0, 40);
    let r = cis_run(Kind::Bee, b, 20.0, 30.0, BEE_SNR, 1.3, 4096);
    assert!(bee_ok(&r, &hex, &key), "{:?}\n{}", r.decodes, r.text);
}
const BEE_SNR: f64 = -4.0;

// ---------------------------------------------------------------- block sizes, abuse

fn block_text(kind: Kind, burst: Vec<Complex32>, loops: f64) {
    let a = cis_run(kind, burst.clone(), 10.0, 0.0, 20.0, loops, 4096);
    let b = cis_run(kind, burst.clone(), 10.0, 0.0, 20.0, loops, 37);
    let c = cis_run(kind, burst, 10.0, 0.0, 20.0, loops, 1);
    assert!(!a.text.is_empty() || !a.decodes.is_empty());
    assert_eq!(a.text, b.text);
    assert_eq!(a.text, c.text);
    let s = |r: &Run| r.decodes.iter().map(|d| d.summary.clone()).collect::<Vec<_>>();
    assert_eq!(s(&a), s(&b));
    assert_eq!(s(&a), s(&c));
}

#[test]
fn block_sizes_bee() {
    block_text(Kind::Bee, bee_burst(50.0, 20).0, 1.1);
}

fn abuse(rx: &mut dyn Receiver, rate: f64) {
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut rng = Rng::new(9);
    let noise: Vec<Complex32> = (0..(rate * 3.0) as usize)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    rx.process(&noise, &mut out);
    rx.process(&vec![Complex32::new(f32::NAN, f32::INFINITY); 30_000], &mut out);
    rx.process(&vec![Complex32::new(1e30, -1e30); 30_000], &mut out);
    rx.process(&vec![Complex32::new(1.0, 0.0); 30_000], &mut out);
    rx.process(&vec![Complex32::default(); 30_000], &mut out);
    for _ in 0..300 {
        rx.process(&noise[..1], &mut out);
    }
    let _ = rx.status();
    for p in rx.params() {
        let _ = rx.set_param(&p.key, "NaN");
        let _ = rx.set_param(&p.key, "-5");
        let _ = rx.set_param(&p.key, "3");
        let _ = rx.set_param(&p.key, "60");
    }
    rx.process(&noise, &mut out);
    rx.reset();
    rx.process(&noise[..1000], &mut out);
}

#[test]
fn abuse_all() {
    for m in crate::MODES {
        let mut rx = (m.receiver)();
        abuse(rx.as_mut(), m.info.sample_rate);
    }
}

// ---------------------------------------------------------------- CIS-14

fn cis14_burst(n: usize) -> (Vec<Complex32>, Vec<String>) {
    let o = GenOpts {
        invert: true,
        ..Default::default()
    };
    let f = rx::cis14_test_frames(n);
    let lines = f
        .iter()
        .map(|&w| {
            let mut a = 0;
            let mut b = 0;
            for i in 0..5 {
                a = (a << 1) | ((w >> (2 + 2 * i)) & 1);
                b = (b << 1) | ((w >> (3 + 2 * i)) & 1);
            }
            format!("{}{} {a:02X} {b:02X} {}{}", w & 1, (w >> 1) & 1, (w >> 12) & 1, (w >> 13) & 1)
        })
        .collect();
    (g::gen_cis14(&o, &f), lines)
}

/// The longest run of decoded lines that follows the sent frames in order.
fn cis14_run_len(text: &str, sent: &[String]) -> usize {
    let got: Vec<&str> = text.lines().map(|l| l.trim()).filter(|l| !l.is_empty()).collect();
    let mut best = 0;
    for s0 in 0..got.len() {
        if let Some(p) = sent.iter().position(|x| x == got[s0]) {
            let mut k = 0;
            while s0 + k < got.len() && p + k < sent.len() && got[s0 + k] == sent[p + k] {
                k += 1;
            }
            best = best.max(k);
        }
    }
    best
}

#[test]
fn cis14_frames_with_offsets() {
    let (b, sent) = cis14_burst(200);
    let r = cis_run(Kind::Cis14, b, -42.0, 80.0, 10.0, 1.0, 4096);
    assert!(r.decodes.iter().any(|d| d.summary.starts_with("14-bit frame found")), "{:?}", r.decodes);
    let k = cis14_run_len(&r.text, &sent);
    assert!(k >= 120, "run {k}\n{}", r.text);
    assert!(r.status.locked);
}

#[test]
fn cis14_low_snr() {
    let (b, sent) = cis14_burst(200);
    let r = cis_run(Kind::Cis14, b, 15.0, 20.0, CIS14_SNR, 1.0, 4096);
    let k = cis14_run_len(&r.text, &sent);
    assert!(k >= 100, "run {k}\n{}", r.text);
}
const CIS14_SNR: f64 = 0.0;

#[test]
fn block_sizes_cis14() {
    block_text(Kind::Cis14, cis14_burst(120).0, 1.0);
}

// ---------------------------------------------------------------- CIS-14

fn cis14_burst(n: usize) -> (Vec<Complex32>, Vec<String>) {
    let o = GenOpts {
        invert: true,
        ..Default::default()
    };
    let f = rx::cis14_test_frames(n);
    let lines = f
        .iter()
        .map(|&w| {
            let mut a = 0;
            let mut b = 0;
            for i in 0..5 {
                a = (a << 1) | ((w >> (2 + 2 * i)) & 1);
                b = (b << 1) | ((w >> (3 + 2 * i)) & 1);
            }
            format!("{}{} {a:02X} {b:02X} {}{}", w & 1, (w >> 1) & 1, (w >> 12) & 1, (w >> 13) & 1)
        })
        .collect();
    (g::gen_cis14(&o, &f), lines)
}

/// The longest run of decoded lines that follows the sent frames in order.
fn cis14_run_len(text: &str, sent: &[String]) -> usize {
    let got: Vec<&str> = text.lines().map(|l| l.trim()).filter(|l| !l.is_empty()).collect();
    let mut best = 0;
    for s0 in 0..got.len() {
        if let Some(p) = sent.iter().position(|x| x == got[s0]) {
            let mut k = 0;
            while s0 + k < got.len() && p + k < sent.len() && got[s0 + k] == sent[p + k] {
                k += 1;
            }
            best = best.max(k);
        }
    }
    best
}

#[test]
fn cis14_frames_with_offsets() {
    let (b, sent) = cis14_burst(200);
    let r = cis_run(Kind::Cis14, b, -42.0, 80.0, 10.0, 1.0, 4096);
    assert!(r.decodes.iter().any(|d| d.summary.starts_with("14-bit frame found")), "{:?}", r.decodes);
    let k = cis14_run_len(&r.text, &sent);
    assert!(k >= 120, "run {k}\n{}", r.text);
    assert!(r.status.locked);
}

#[test]
fn cis14_low_snr() {
    let (b, sent) = cis14_burst(200);
    let r = cis_run(Kind::Cis14, b, 15.0, 20.0, CIS14_SNR, 1.0, 4096);
    let k = cis14_run_len(&r.text, &sent);
    assert!(k >= 100, "run {k}\n{}", r.text);
}
const CIS14_SNR: f64 = 0.0;

#[test]
fn block_sizes_cis14() {
    block_text(Kind::Cis14, cis14_burst(120).0, 1.0);
}

#[test]
#[ignore]
fn dbg_bee100() {
    for (cfo, ppm, snr) in [(-55.0, -40.0, 10.0), (0.0, 0.0, 10.0), (0.0, 0.0, 40.0), (-55.0, 0.0, 40.0), (0.0, -40.0, 40.0)] {
        let (b, hex, key) = bee_burst(100.0, 40);
        let r = cis_run(Kind::Bee, b, cfo, ppm, snr, 1.3, 4096);
        println!("{cfo} {ppm} {snr}: {} {}", bee_ok(&r, &hex, &key), r.text.replace('\n', " | "));
    }
}
