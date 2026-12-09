// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generator -> noise, frequency and clock offsets -> receiver tests of every mode. SNR in 3 kHz.

use crate::r#gen::{self as g, GenOpts};
use crate::rx::{self, CisGen, CisReceiver, Kind};
use crate::s4481::{self, Content, GenCfg, S4481, S4481Gen, S4481Out};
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

fn cis_run(
    kind: Kind,
    burst: Vec<Complex32>,
    cfo: f64,
    ppm: f64,
    snr: f64,
    loops: f64,
    block: usize,
) -> Run {
    let id = ModeId("cis_test");
    let mut sg = CisGen::with(id, burst, cfo, ppm, Some(snr), 77);
    let n = (sg.period() as f64 * loops) as usize;
    let mut rx = CisReceiver::new(id, kind);
    run(&mut sg, &mut rx, n, block)
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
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
    assert!(
        r.decodes
            .iter()
            .all(|d| field(d, "polarity") == Some("1 = lower tone"))
    );
}

#[test]
fn bee_100_baud() {
    let (b, hex, key) = bee_burst(100.0, 40);
    let r = cis_run(Kind::Bee, b, -55.0, -40.0, 10.0, 1.3, 4096);
    assert!(bee_ok(&r, &hex, &key), "{:?}\n{}", r.decodes, r.text);
    assert!(
        r.decodes
            .iter()
            .any(|d| field(d, "speed") == Some("100 Bd"))
    );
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
    let s = |r: &Run| {
        r.decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect::<Vec<_>>()
    };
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
    rx.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 30_000],
        &mut out,
    );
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
            format!(
                "{}{} {a:02X} {b:02X} {}{}",
                w & 1,
                (w >> 1) & 1,
                (w >> 12) & 1,
                (w >> 13) & 1
            )
        })
        .collect();
    (g::gen_cis14(&o, &f), lines)
}

/// The longest run of decoded lines that follows the sent frames in order.
fn cis14_run_len(text: &str, sent: &[String]) -> usize {
    let got: Vec<&str> = text
        .lines()
        .map(|l| l.trim())
        .filter(|l| !l.is_empty())
        .collect();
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
    assert!(
        r.decodes
            .iter()
            .any(|d| d.summary.starts_with("14-bit frame found")),
        "{:?}",
        r.decodes
    );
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

// ---------------------------------------------------------------- CIS-12

/// (fraction of the sent symbols read right, the decoded symbol count) at the best alignment.
fn cis12_score(text: &str, steps: &[Vec<u8>]) -> (f64, usize) {
    let got: Vec<Vec<u8>> = text
        .split_whitespace()
        .filter(|w| w.len() == 12)
        .map(|w| w.bytes().map(|b| b.wrapping_sub(b'0')).collect())
        .collect();
    let sent: Vec<Vec<u8>> = steps.to_vec();
    let mut best = 0usize;
    for off in -(got.len() as i64)..(sent.len() as i64) {
        let mut ok = 0;
        for (i, gl) in got.iter().enumerate() {
            let j = i as i64 + off;
            if j >= 0 && (j as usize) < sent.len() && *gl == sent[j as usize] {
                ok += 1;
            }
        }
        best = best.max(ok);
    }
    (best as f64 / sent.len().max(1) as f64, got.len())
}

fn cis12_case(variant: i32, cfo: f64, ppm: f64, snr: f64) -> (f64, Run) {
    let o = GenOpts {
        variant,
        symbols: 400,
        ..Default::default()
    };
    let mut steps = Vec::new();
    let b = g::gen_cis12(&o, Some(&mut steps));
    let r = cis_run(Kind::Cis12, b, cfo, ppm, snr, 1.6, 4096);
    let (q, _) = cis12_score(&r.text, &steps);
    (q, r)
}

#[test]
fn cis12_dqpsk_with_offsets() {
    let (q, r) = cis12_case(0, 23.0, 50.0, 15.0);
    assert!(q > 0.9, "{q}\n{:?}\n{}", r.decodes, r.status.text);
    assert!(
        r.decodes.iter().any(|d| d.summary.contains("DQPSK")),
        "{:?}",
        r.decodes
    );
    assert!(
        r.decodes
            .iter()
            .any(|d| d.summary.starts_with("12 carriers found"))
    );
}

#[test]
fn cis12_dbpsk() {
    let (q, r) = cis12_case(1, -31.0, -50.0, 10.0);
    assert!(q > 0.9, "{q}\n{}", r.status.text);
    assert!(
        r.decodes.iter().any(|d| d.summary.contains("DBPSK")),
        "{:?}",
        r.decodes
    );
}

#[test]
fn cis12_low_snr() {
    let (q, r) = cis12_case(0, 5.0, 20.0, CIS12_SNR);
    assert!(q > 0.8, "{q}\n{}", r.status.text);
}
const CIS12_SNR: f64 = 12.0;

#[test]
fn block_sizes_cis12() {
    let o = GenOpts {
        symbols: 200,
        ..Default::default()
    };
    block_text(Kind::Cis12, g::gen_cis12(&o, None), 1.0);
}

// ---------------------------------------------------------------- identification kinds

fn identified(
    kind: Kind,
    burst: Vec<Complex32>,
    cfo: f64,
    ppm: f64,
    snr: f64,
    loops: f64,
    want: &str,
) -> Run {
    let r = cis_run(kind, burst, cfo, ppm, snr, loops, 4096);
    assert!(
        r.decodes.iter().any(|d| d.summary.starts_with(want)),
        "want {want}: {:?}\n{}",
        r.decodes.iter().map(|d| &d.summary).collect::<Vec<_>>(),
        r.status.text
    );
    r
}

fn cis36_burst(rate: f64) -> Vec<Complex32> {
    let o = GenOpts {
        traffic_baud: rate,
        symbols: (rate * 12.0) as usize,
        ..Default::default()
    };
    g::gen_cis36(&o)
}

#[test]
fn cis36_identified() {
    for (rate, cfo, ppm) in [(20.0, 31.0, 50.0), (40.0, -47.0, -50.0), (10.0, 0.0, 0.0)] {
        let r = identified(
            Kind::Cis36,
            cis36_burst(rate),
            cfo,
            ppm,
            10.0,
            1.0,
            "CIS-36 (MFSK-36)",
        );
        let d = r
            .decodes
            .iter()
            .find(|d| d.summary.starts_with("CIS-36"))
            .unwrap();
        assert_eq!(
            field(d, "symbol rate"),
            Some(format!("{rate:.0} Bd").as_str()),
            "{:?}",
            d
        );
    }
}

#[test]
fn cis36_low_snr() {
    identified(
        Kind::Cis36,
        cis36_burst(20.0),
        10.0,
        20.0,
        CIS36_SNR,
        1.0,
        "CIS-36 (MFSK-36)",
    );
}
const CIS36_SNR: f64 = 0.0;

fn ofdm_burst(hdr: bool, variant: i32) -> Vec<Complex32> {
    let o = GenOpts {
        variant,
        symbols: 200,
        ..Default::default()
    };
    g::gen_ofdm(hdr, &o)
}

#[test]
fn hdr_variants_identified() {
    let want = ["CIS-45 (40 Bd)", "CIS-45 (33.3 Bd)", "CIS-60", "CIS-93"];
    for (v, w) in want.iter().enumerate() {
        identified(
            Kind::Hdr,
            ofdm_burst(true, v as i32),
            17.0 - 9.0 * v as f64,
            40.0,
            15.0,
            1.0,
            w,
        );
    }
}

#[test]
fn hdr_low_snr() {
    identified(
        Kind::Hdr,
        ofdm_burst(true, 3),
        -12.0,
        30.0,
        HDR_SNR,
        1.0,
        "CIS-93",
    );
}
const HDR_SNR: f64 = 3.0;

#[test]
fn cis128_identified() {
    identified(
        Kind::C128,
        ofdm_burst(false, 0),
        26.0,
        -40.0,
        15.0,
        1.0,
        "CIS-128",
    );
    // an HDR signal is not CIS-128
    let r = cis_run(Kind::C128, ofdm_burst(true, 0), 0.0, 0.0, 20.0, 1.0, 4096);
    assert!(r.decodes.is_empty(), "{:?}", r.decodes);
}

#[test]
fn cis128_low_snr() {
    identified(
        Kind::C128,
        ofdm_burst(false, 0),
        5.0,
        20.0,
        C128_SNR,
        1.0,
        "CIS-128",
    );
}
const C128_SNR: f64 = 7.0;

fn c3000_burst() -> Vec<Complex32> {
    let o = GenOpts {
        symbols: 3000 * 6,
        ..Default::default()
    };
    g::gen_cis3000(&o)
}

#[test]
fn cis3000_identified() {
    identified(
        Kind::C3000,
        c3000_burst(),
        -38.0,
        50.0,
        20.0,
        1.0,
        "CIS-3000",
    );
    // CIS-12 is not CIS-3000
    let r = cis_run(
        Kind::C3000,
        g::gen_cis12(&GenOpts::default(), None),
        0.0,
        0.0,
        20.0,
        1.0,
        4096,
    );
    assert!(r.decodes.is_empty(), "{:?}", r.decodes);
}

#[test]
fn cis3000_low_snr() {
    identified(
        Kind::C3000,
        c3000_burst(),
        7.0,
        20.0,
        C3000_SNR,
        1.0,
        "CIS-3000",
    );
}
const C3000_SNR: f64 = 15.0;

#[test]
fn block_sizes_identifiers() {
    block_text(Kind::Cis36, cis36_burst(20.0), 1.0);
    block_text(Kind::Hdr, ofdm_burst(true, 0), 1.0);
    block_text(Kind::C3000, c3000_burst(), 0.5);
}

// ---------------------------------------------------------------- STANAG 4481 FSK

/// Per channel text (index 0 single, 1 .. 16) and the final channel list.
fn s4481_run(
    burst: Vec<Complex32>,
    cfo: f64,
    ppm: f64,
    snr: f64,
    loops: f64,
) -> (Vec<String>, Vec<s4481::ChannelInfo>, i32) {
    let mut sg = S4481Gen::with(burst, cfo, ppm, Some(snr), 5);
    let n = (sg.period() as f64 * loops) as usize;
    let mut rx = S4481::new();
    let mut o = S4481Out::default();
    let mut text = vec![String::new(); 17];
    let mut buf = vec![Complex32::default(); 4096];
    let mut done = 0;
    let mut chans: Vec<s4481::ChannelInfo> = Vec::new();
    let mut mode = 0;
    while done < n {
        let k = 4096.min(n - done);
        sg.generate(&mut buf[..k]);
        rx.push(&buf[..k], &mut o);
        for (ch, t) in o.text.drain(..) {
            text[ch.clamp(0, 16) as usize].push_str(&t);
        }
        o.events.clear();
        done += k;
        // the channels while the signal is on
        if rx.mode != 0 {
            mode = rx.mode;
        }
        for c in rx.channels() {
            if let Some(o) = chans
                .iter_mut()
                .find(|o: &&mut s4481::ChannelInfo| o.n == c.n)
            {
                // the newest state that still has a measured speed
                if c.baud > 0.0 {
                    *o = c;
                }
            } else {
                chans.push(c);
            }
        }
    }
    (text, chans, mode)
}

const FOX: &str = "THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG";

#[test]
fn s4481_multi_channel() {
    let (text, chans, mode) = s4481_run(s4481::test_burst(), 0.0, 40.0, 20.0, 1.0);
    assert_eq!(mode, 2);
    assert!(text[3].contains(FOX), "{text:?}");
    assert!(text[11].contains(FOX), "{text:?}");
    let c7 = chans.iter().find(|c| c.n == 7).expect("channel 7");
    assert!(!c7.start_stop && c7.baud == 75.0, "{c7:?}");
    assert!(text[7].is_empty());
}

#[test]
fn s4481_multi_low_snr() {
    let (text, _, _) = s4481_run(s4481::test_burst(), 0.0, 20.0, S4481_MULTI_SNR, 1.0);
    assert!(
        text[3].contains("BROWN FOX") && text[11].contains("BROWN FOX"),
        "{text:?}"
    );
}
const S4481_MULTI_SNR: f64 = 2.0;

fn single_burst(baud: f64) -> Vec<Complex32> {
    let c = GenCfg {
        baud,
        ..Default::default()
    };
    s4481::gen_stanag4481(
        &c,
        &[Content {
            n: 0,
            text: format!("RYRY {FOX} 0123456789"),
            sync_bits: 0,
            seed: 1,
        }],
        9.0,
    )
}

#[test]
fn s4481_single_channel() {
    for (baud, cfo) in [(75.0, 20.0), (50.0, -35.0), (100.0, 0.0)] {
        let (text, chans, mode) = s4481_run(single_burst(baud), cfo, 50.0, 15.0, 1.0);
        assert_eq!(mode, 1, "{baud}");
        assert!(text[0].contains(FOX), "{baud}: {text:?}");
        let c0 = chans.iter().find(|c| c.n == 0).expect("single channel");
        assert_eq!(c0.baud, baud, "{c0:?}");
        assert!(c0.start_stop);
        assert!((c0.space_hz - c0.mark_hz - 850.0).abs() < 30.0, "{c0:?}");
    }
}

#[test]
fn s4481_single_low_snr() {
    let (text, _, _) = s4481_run(single_burst(75.0), 10.0, 20.0, S4481_SINGLE_SNR, 1.0);
    assert!(text[0].contains("BROWN FOX"), "{text:?}");
}
const S4481_SINGLE_SNR: f64 = 0.0;

#[test]
fn s4481_block_sizes() {
    let run_blocks = |block: usize| {
        let mut sg = S4481Gen::with(single_burst(75.0), 5.0, 0.0, Some(20.0), 3);
        let n = sg.period();
        let mut rx = s4481::S4481Receiver::new();
        run(&mut sg, &mut rx, n, block)
    };
    let a = run_blocks(4096);
    let b = run_blocks(37);
    let c = run_blocks(1);
    assert!(a.text.contains(FOX));
    assert_eq!(a.text, b.text);
    assert_eq!(a.text, c.text);
    let s = |r: &Run| {
        r.decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect::<Vec<_>>()
    };
    assert_eq!(s(&a), s(&b));
    assert_eq!(s(&a), s(&c));
}
