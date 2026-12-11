// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests: definitions (the examples and user specs written here) -> generator (+ noise at a stated
//! SNR in the channel bandwidth, a frequency and a clock offset) -> receiver gives the frames
//! that were sent; parser errors; bad input; block sizes.

use super::*;
use crate::signal::{GenOptions, Rng, generate, random_frame};

fn def_of(text: &str) -> Definition {
    let r = parse_definition(text);
    assert!(r.ok, "{}", r.error_text());
    r.def
}

/// Sends `n` random frames, returns (sent, decoded good frames).
fn round_trip(d: &Definition, n: usize, o: GenOptions, block: usize) -> (Vec<Vec<u8>>, Vec<Frame>) {
    let mut rng = Rng::new(o.seed.wrapping_mul(7919) | 1);
    let sent: Vec<Vec<u8>> = (0..n).map(|_| random_frame(d, &mut rng)).collect();
    let fs = if o.fs > 0.0 { o.fs } else { d.sample_rate };
    let iq = generate(d, &sent, &o);
    let mut core = rx::Core::new(d.clone(), fs, 0.0);
    let mut got = Vec::new();
    for c in iq.chunks(block) {
        core.feed(c);
        got.extend(core.take());
    }
    core.flush();
    got.extend(core.take());
    got.retain(|f| f.good());
    (sent, got)
}

/// Count of sent frames found among the decoded ones; panics on a decoded frame never sent.
fn matched(d: &Definition, sent: &[Vec<u8>], got: &[Frame]) -> usize {
    for f in got {
        assert!(
            sent.contains(&f.bytes),
            "{}: decoded a frame that was not sent: {}",
            d.id,
            frames::hex_bytes(&f.bytes)
        );
    }
    sent.iter()
        .filter(|s| got.iter().any(|f| &f.bytes == *s))
        .count()
}

fn check(d: &Definition, n: usize, o: GenOptions, need: usize) {
    let snr = o.snr_db;
    let (sent, got) = round_trip(d, n, o, 4096);
    let m = matched(d, &sent, &got);
    assert!(m >= need, "{}: {m} of {n} frames at {snr} dB", d.id);
}

fn opts(snr_db: f64, cfo_hz: f64, clock_ppm: f64, seed: u32) -> GenOptions {
    GenOptions {
        snr_db,
        cfo_hz,
        clock_ppm,
        seed,
        ..GenOptions::default()
    }
}

#[test]
fn examples_parse_and_decode_clean() {
    for (name, _) in EXAMPLES {
        let d = example(name).unwrap_or_else(|| panic!("{name} does not parse"));
        check(&d, 6, opts(200.0, 0.0, 0.0, 3), 6);
    }
}

#[test]
fn examples_with_noise_and_offsets() {
    // SNR in the channel filter bandwidth; frequency offset a few % of the symbol rate
    let cases: &[(&str, f64, f64, f64)] = &[
        ("ook-433-sensor", 14.0, 1500.0, 2000.0),
        ("fsk4-telemetry", 18.0, 200.0, 500.0),
        ("pocsag-like", 12.0, 300.0, 1000.0),
        ("gmsk-conv-beacon", 12.0, 300.0, 500.0),
        ("bpsk-rs-telemetry", 12.0, 30.0, 300.0),
        ("hdlc-fsk-packet", 18.0, 300.0, 500.0),
    ];
    for &(name, snr, cfo, ppm) in cases {
        let d = example(name).unwrap();
        check(&d, 8, opts(snr, cfo, ppm, 11), 7);
    }
}

/// User definitions written for the tests, covering the parts the examples do not.
const USER_SPECS: &[(&str, f64, f64, f64)] = &[
    // (definition, SNR dB, frequency offset Hz, clock ppm)
    (
        r#"{ "rusty_air_sdr_mode": 1, "name": "4-ASK Hamming", "sample_rate": 48000,
      "modulation": { "type": "ASK", "order": 4, "symbol_rate": 1200 },
      "preamble": { "pattern": "0x22", "bits": 32 }, "sync": { "word": "0xB2F1", "bits": 16, "max_errors": 1 },
      "frame": { "length": { "mode": "fixed", "bytes": 10 } },
      "fec": { "type": "hamming", "code": "7,4" }, "interleaver": { "rows": 8, "cols": 7 },
      "crc": { "preset": "CRC-16/XMODEM" },
      "fields": [ { "name": "a", "offset_bits": 0, "width_bits": 16, "type": "uint" } ] }"#,
        22.0,
        40.0,
        300.0,
    ),
    (
        r#"{ "rusty_air_sdr_mode": 1, "name": "8-FSK repetition", "sample_rate": 48000,
      "modulation": { "type": "FSK", "order": 8, "symbol_rate": 1200, "deviation_hz": 2400 },
      "preamble": { "pattern": "0x104", "bits": 36 }, "sync": { "word": "0x1ACFFC1D", "bits": 32, "max_errors": 2 },
      "scrambler": { "type": "multiplicative", "taps": [17, 12] },
      "frame": { "length": { "mode": "fixed", "bytes": 12 } },
      "fec": { "type": "repetition", "n": 3 },
      "crc": { "preset": "CRC-32" } }"#,
        14.0,
        100.0,
        300.0,
    ),
    (
        r#"{ "rusty_air_sdr_mode": 1, "name": "QPSK convolutional", "sample_rate": 48000,
      "modulation": { "type": "QPSK", "symbol_rate": 4800 },
      "filter": { "pulse": "rrc", "rolloff": 0.35, "bandwidth_hz": 7000 },
      "preamble": { "pattern": "0x33", "bits": 48 }, "sync": { "word": "0x1ACFFC1D", "bits": 32, "max_errors": 2 },
      "frame": { "length": { "mode": "fixed", "bytes": 16 } },
      "fec": { "type": "convolutional", "k": 7, "polys": ["0o171", "0o133"] },
      "crc": { "preset": "CRC-16/CCITT-FALSE" } }"#,
        12.0,
        50.0,
        200.0,
    ),
    (
        r#"{ "rusty_air_sdr_mode": 1, "name": "GFSK Miller XOR", "sample_rate": 96000,
      "modulation": { "type": "GFSK", "symbol_rate": 4800, "deviation_hz": 2400, "bt": 0.5 },
      "line_code": "Miller", "bit_order": "lsb",
      "preamble": { "pattern": "0xFF", "bits": 32 }, "sync": { "word": "0x2DD4", "bits": 16 },
      "frame": { "length": { "mode": "length_field", "offset_bits": 0, "width_bits": 8, "multiplier": 2, "adjust": 2, "min_bytes": 4, "max_bytes": 40 } },
      "crc": { "preset": "XOR8" } }"#,
        14.0,
        200.0,
        500.0,
    ),
    (
        r#"{ "rusty_air_sdr_mode": 1, "name": "OOK text payload", "sample_rate": 100000,
      "modulation": { "type": "OOK", "symbol_rate": 4000 },
      "line_code": "Manchester-Thomas",
      "preamble": { "pattern": "0xAAAA", "bits": 16 }, "sync": { "word": "0xD391", "bits": 16, "max_errors": 1 },
      "frame": { "length": { "mode": "fixed", "bytes": 16 } },
      "payload": { "text": "HELLO WORLD", "offset_bytes": 2 },
      "crc": { "preset": "SUM8" } }"#,
        14.0,
        2000.0,
        1000.0,
    ),
    (
        r#"{ "rusty_air_sdr_mode": 1, "name": "FSK 8b10b Walsh", "sample_rate": 96000,
      "modulation": { "type": "FSK", "symbol_rate": 9600, "deviation_hz": 4800 },
      "line_code": "8b10b", "polarity": "auto",
      "preamble": { "pattern": "0xAA", "bits": 32 }, "sync": { "word": "0x1ACF", "bits": 16 },
      "walsh": { "k": 3 },
      "frame": { "length": { "mode": "fixed", "bytes": 8 } },
      "crc": { "preset": "CRC-8/MAXIM" } }"#,
        14.0,
        300.0,
        300.0,
    ),
    (
        r#"{ "rusty_air_sdr_mode": 1, "name": "DQPSK RS(15,9)", "sample_rate": 48000,
      "modulation": { "type": "PSK", "order": 4, "symbol_rate": 2400, "differential": true },
      "line_code": "NRZ",
      "preamble": { "pattern": "0xFFFF", "bits": 32 }, "sync": { "word": "0x9D3B", "bits": 16, "max_errors": 1 },
      "frame": { "length": { "mode": "fixed", "bytes": 12 } },
      "fec": { "type": "reed_solomon", "n": 15, "k": 9, "symbol_bits": 4, "poly": "0x13", "fcr": 1 },
      "crc": { "width": 16, "poly": "0x8005", "init": "0xFFFF" } }"#,
        13.0,
        20.0,
        200.0,
    ),
    (
        r#"{ "rusty_air_sdr_mode": 1, "name": "FSK cycle", "sample_rate": 48000,
      "modulation": { "type": "FSK", "symbol_rate": 2400 },
      "line_code": "Differential-Manchester",
      "preamble": { "pattern": "0xAAAA", "bits": 32 }, "sync": { "word": "0xE15A", "bits": 16, "max_errors": 1 },
      "cycle": { "symbols": 260, "flywheel_misses": 2 },
      "frame": { "length": { "mode": "fixed", "bytes": 6 } },
      "crc": { "preset": "CRC-8/AUTOSAR", "position": 0, "from_byte": 1 } }"#,
        14.0,
        100.0,
        300.0,
    ),
];

#[test]
fn user_specs_decode() {
    for (i, &(text, snr, cfo, ppm)) in USER_SPECS.iter().enumerate() {
        let d = def_of(text);
        check(&d, 6, opts(200.0, 0.0, 0.0, 5), 6);
        check(&d, 8, opts(snr, cfo, ppm, 21 + i as u32), 7);
        check(&d, 8, opts(snr, -cfo, -ppm, 41 + i as u32), 7);
    }
}

#[test]
fn payload_is_shown() {
    let d = def_of(USER_SPECS[4].0);
    let (_, got) = round_trip(&d, 3, opts(30.0, 0.0, 0.0, 2), 4096);
    assert_eq!(got.len(), 3);
    assert!(
        got.iter().all(|f| f.display == "HELLO WORLD"),
        "{:?}",
        got[0].display
    );
}

#[test]
#[ignore]
fn snr_sweep() {
    // cargo test --release -p rusty-air-sdr-mode-modebuilder snr_sweep -- --ignored --nocapture
    let mut defs: Vec<(Definition, f64, f64)> = EXAMPLES
        .iter()
        .map(|(n, _)| (example(n).unwrap(), 0.0, 0.0))
        .collect();
    defs.extend(
        USER_SPECS
            .iter()
            .map(|&(t, _, cfo, ppm)| (def_of(t), cfo, ppm)),
    );
    let only = std::env::var("ONLY").unwrap_or_default();
    let nooff = std::env::var("NOOFF").is_ok();
    for (d, cfo, ppm) in &defs {
        if !d.id.contains(only.as_str()) {
            continue;
        }
        let (cfo, ppm) = if nooff { (&0.0, &0.0) } else { (cfo, ppm) };
        let mut line = format!("{:24}", d.id);
        for snr in [6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 24.0] {
            let mut ok = 0;
            for seed in 0..4u32 {
                let (sent, got) = round_trip(d, 10, opts(snr, *cfo, *ppm, 100 + seed), 4096);
                ok += sent
                    .iter()
                    .filter(|s| got.iter().any(|f| &f.bytes == *s))
                    .count();
            }
            line += &format!(" {snr}:{ok:2}");
        }
        eprintln!("{line}  (of 40)");
    }
}

#[test]
fn parser_reports_problems() {
    let r = parse_definition("{ \"rusty_air_sdr_mode\": 1,\n  \"name\": }");
    assert!(!r.ok);
    assert!(r.issues[0].place.starts_with("line 2"), "{:?}", r.issues);
    let r = parse_definition(r#"{ "rusty_air_sdr_mode": 2, "name": "x" }"#);
    assert!(r.error_text().contains("newer"));
    let r = parse_definition(
        r#"{ "rusty_air_sdr_mode": 1, "name": "x", "modulaton": {},
        "modulation": { "type": "FSK", "symbol_rate": 1200 }, "sync": { "word": "0x2DD4" },
        "frame": { "length": { "mode": "fixed", "bytes": 4 } },
        "fec": { "type": "reed_solomon", "n": 15, "k": 15, "symbol_bits": 4, "poly": "0x13" } }"#,
    );
    assert!(!r.ok);
    let t = r.error_text();
    assert!(t.contains("fec.k: must be less than n"), "{t}");
    assert!(
        r.issues
            .iter()
            .any(|i| !i.error && i.msg.contains("modulaton"))
    );
    // meaning: a field after the frame
    let r = parse_definition(
        r#"{ "rusty_air_sdr_mode": 1, "name": "x",
        "modulation": { "type": "FSK", "symbol_rate": 1200 }, "sync": { "word": "0x2DD4" },
        "frame": { "length": { "mode": "fixed", "bytes": 4 } },
        "fields": [ { "name": "a", "offset_bits": 30, "width_bits": 8 } ] }"#,
    );
    assert!(
        r.error_text().contains("after the longest frame"),
        "{}",
        r.error_text()
    );
    assert_eq!(r.def.id, "x");
    assert_eq!(def::make_id("OOK 433 MHz sensor!"), "ook-433-mhz-sensor");
    let deep = "[".repeat(10_000);
    for bad in ["", "[]", "null", "{\"rusty_air_sdr_mode\": 1e400}", deep.as_str()] {
        assert!(!parse_definition(bad).ok);
    }
}

#[test]
fn fields_and_display() {
    let d = example("fsk4-telemetry").unwrap();
    // type 1 (position): length 21 bytes = 18 + 3
    let mut b = vec![0u8; 21];
    b[0] = 18;
    b[1] = 1;
    b[2] = 7;
    b[3..7].copy_from_slice(&546_000_000i32.to_be_bytes());
    b[7..11].copy_from_slice(&(-1_234_567i32).to_be_bytes());
    b[11..13].copy_from_slice(&(-12i16).to_be_bytes());
    frames::fill_crc(&d, &mut b);
    let mut f = Frame {
        bytes: b,
        ..Frame::default()
    };
    (f.has_crc, f.crc_ok) = frames::check_crc(&d, &f.bytes);
    assert!(f.crc_ok);
    frames::interpret_frame(&d, &mut f);
    assert_eq!(f.display, "#7 position 54.60000 N 0.12346 W, -12 m");
}

#[test]
fn receiver_mode_and_settings() {
    // the live receiver at 250 kHz: the default example, its generator, an offset setting
    let mut g = ModeBuilderGen::new();
    let mut rx = ModeBuilderRx::new();
    assert!(rx.params().iter().any(|p| p.key == "example"));
    let mut buf = vec![Complex32::default(); (RATE * 0.8) as usize];
    g.generate(&mut buf);
    let mut out = RxOutput::default();
    rx.process(&buf, &mut out);
    assert!(out.decodes.len() >= 3, "{}", out.decodes.len());
    assert!(
        out.decodes[0].summary.starts_with("Sensor 0x"),
        "{}",
        out.decodes[0].summary
    );
    assert!(
        out.tables
            .iter()
            .any(|t| t.key == "frames" && !t.rows.is_empty())
    );
    assert!(rx.status().decodes >= 3);
    // shift the signal by 20 kHz and tell the receiver
    let mut nco = 0.0f64;
    for x in &mut buf {
        *x *= Complex32::new(nco.cos() as f32, nco.sin() as f32);
        nco += 2.0 * std::f64::consts::PI * 20_000.0 / RATE;
    }
    rx.set_param("offset_hz", "20000").unwrap();
    out.clear();
    rx.process(&buf, &mut out);
    assert!(out.decodes.len() >= 3);
    // a user definition, and refusals
    assert!(rx.set_param("example", "nope").is_err());
    assert!(rx.set_param("definition", "{ broken").is_err());
    assert!(rx.set_param("offset_hz", "NaN").is_err());
    rx.set_param("definition", USER_SPECS[1].0).unwrap();
    assert!(
        rx.status().text.starts_with("8-FSK repetition"),
        "{}",
        rx.status().text
    );
    rx.set_param("example", "pocsag-like").unwrap();
    // a definition too fast for the live rate: reported, no panic
    let fast = USER_SPECS[1]
        .0
        .replace("\"symbol_rate\": 1200", "\"symbol_rate\": 900000")
        .replace("\"deviation_hz\": 2400", "\"deviation_hz\": 900000")
        .replace("48000", "9000000");
    rx.set_param("definition", &fast).unwrap();
    assert!(
        rx.status().text.contains("does not fit"),
        "{}",
        rx.status().text
    );
    rx.process(&buf[..1000], &mut out);
}

#[test]
fn bad_input_and_block_sizes() {
    let d = example("pocsag-like").unwrap();
    let mut rng = Rng::new(9);
    let sent: Vec<Vec<u8>> = (0..4).map(|_| random_frame(&d, &mut rng)).collect();
    let iq = generate(&d, &sent, &opts(25.0, 100.0, 200.0, 4));
    let mut want: Option<Vec<Vec<u8>>> = None;
    for block in [1usize, 37, 4096] {
        let mut core = rx::Core::new(d.clone(), d.sample_rate, 0.0);
        let mut got = Vec::new();
        for c in iq.chunks(block) {
            core.feed(c);
            got.extend(core.take().into_iter().map(|f| f.bytes));
        }
        core.flush();
        got.extend(core.take().into_iter().map(|f| f.bytes));
        assert_eq!(got.len(), 4, "block {block}");
        match &want {
            None => want = Some(got),
            Some(w) => assert_eq!(&got, w, "block {block}"),
        }
    }
    // NaN, huge, random, empty: no panic, and the receiver still works after it
    for (name, _) in EXAMPLES {
        let d = example(name).unwrap();
        let mut core = rx::Core::new(d.clone(), d.sample_rate, 0.0);
        let mut r = Rng::new(3);
        let junk: Vec<Complex32> = (0..50_000)
            .map(|i| match i % 7 {
                0 => Complex32::new(f32::NAN, 1.0),
                1 => Complex32::new(1e30, -1e30),
                2 => Complex32::new(f32::INFINITY, 0.0),
                _ => Complex32::new(r.gauss() as f32 * 100.0, r.gauss() as f32),
            })
            .collect();
        core.feed(&junk);
        core.feed(&[]);
        let _ = core.take();
        let mut rng = Rng::new(5);
        let sent: Vec<Vec<u8>> = (0..3).map(|_| random_frame(&d, &mut rng)).collect();
        core.feed(&generate(&d, &sent, &opts(30.0, 0.0, 0.0, 6)));
        core.flush();
        let got = core.take();
        assert!(matched(&d, &sent, &got) >= 2, "{name} after junk");
    }
}
