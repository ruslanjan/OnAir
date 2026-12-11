// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ExpressLRS test scene through its receiver: without the binding phrase (structure only), with it (RC channels), with
//! noise, carrier and clock offsets, in several block sizes; and pure noise.

use super::testsig::*;
use super::*;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

fn run(phrase: &str, cfo: f64, sigma: f64, ppm: f64, block: usize) -> Vec<Decode> {
    let fs = WIDE_RATE;
    let one = elrs_scene(fs, cfo);
    let mut x = one.clone();
    x.extend_from_slice(&one);
    if ppm != 0.0 {
        let r = 1.0 + ppm * 1e-6;
        x = (0..((x.len() as f64 - 2.0) / r) as usize)
            .map(|i| {
                let t = i as f64 * r;
                let k = t as usize;
                let f = (t - k as f64) as f32;
                x[k] * (1.0 - f) + x[k + 1] * f
            })
            .collect();
    }
    Rng::new(5).add_noise(&mut x, 2.0 * sigma * sigma);
    let mut rx = receiver(ELRS_ID);
    rx.set_tuning(866.425e6, 0.0);
    if !phrase.is_empty() {
        rx.set_param("binding_phrase", phrase).unwrap();
    }
    let mut out = RxOutput::default();
    let mut d = Vec::new();
    for c in x.chunks(block) {
        out.clear();
        rx.process(c, &mut out);
        d.append(&mut out.decodes);
    }
    d
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .map(|f| f.1.as_str())
        .unwrap_or("")
}

fn kinds(d: &[Decode]) -> Vec<String> {
    d.iter()
        .map(|x| format!("{} {}", field(x, "type"), field(x, "detail")))
        .collect()
}

fn test_id() -> String {
    let u = proto::elrs_uid_from_phrase(ELRS_TEST_PHRASE);
    format!("{:02X}{:02X}", u[4], u[5])
}

#[test]
fn structure_only_without_the_phrase() {
    // in-channel SNR about 4.6 dB (per sample -7.4 dB at 8 Msps, the channel is 500 kHz), 3 kHz and 10 ppm off
    let d = run("", 3e3, 0.5, 10.0, 4096);
    let k = kinds(&d);
    assert_eq!(d.len(), 10, "{k:#?}");
    assert!(d.iter().all(|x| field(x, "id") == test_id()), "{k:#?}");
    assert_eq!(
        k.iter()
            .filter(|s| s.starts_with("SYNC hop 4, nonce 17, rate index 2"))
            .count(),
        2,
        "{k:#?}"
    );
    assert_eq!(
        k.iter()
            .filter(|s| s.starts_with("RC or link stats"))
            .count(),
        6,
        "{k:#?}"
    );
    assert_eq!(
        k.iter()
            .filter(|s| s.starts_with("DATA 8 bytes, nonce 19"))
            .count(),
        2,
        "{k:#?}"
    );
    assert!(
        d.iter()
            .filter(|x| field(x, "type") != "SYNC")
            .all(|x| field(x, "encrypted") == "true")
    );
    assert!(!k.iter().any(|s| s.contains("ch1-4")), "{k:#?}");
    // the SYNC frame is on hop channel 4 of EU868: 863.275 + 4 x 0.525 MHz, plus the 3 kHz offset
    let f = field(&d[0], "frequency");
    assert!(f.starts_with("865.37"), "{f}");
}

#[test]
fn rc_channels_with_the_phrase() {
    let d = run(ELRS_TEST_PHRASE, -5e3, 0.3, -15.0, 4096);
    let k = kinds(&d);
    assert_eq!(d.len(), 10, "{k:#?}");
    // the inverted-IQ SF6 frame, the 13 byte frame and the SF9 frame all carry the test channels
    let ch = "ch1-4 172 992 811 500, armed 1";
    assert_eq!(k.iter().filter(|s| s.contains(ch)).count(), 6, "{k:#?}");
    assert_eq!(
        k.iter().filter(|s| s.starts_with("SYNC")).count(),
        2,
        "{k:#?}"
    );
}

#[test]
fn block_sizes_agree() {
    let a: Vec<String> = run(ELRS_TEST_PHRASE, 0.0, 0.05, 0.0, 4096)
        .into_iter()
        .map(|d| d.summary)
        .collect();
    assert_eq!(a.len(), 10);
    for b in [1, 37] {
        let c: Vec<String> = run(ELRS_TEST_PHRASE, 0.0, 0.05, 0.0, b)
            .into_iter()
            .map(|d| d.summary)
            .collect();
        assert_eq!(a, c, "block {b}");
    }
}

#[test]
fn noise_and_bad_input() {
    let mut x = vec![Complex32::default(); (0.1 * WIDE_RATE) as usize];
    Rng::new(13).add_noise(&mut x, 2.0 * 0.3 * 0.3);
    x[1000] = Complex32::new(f32::NAN, 0.0);
    x[2000] = Complex32::new(1e30, -1e30);
    let mut rx = receiver(ELRS_ID);
    let mut out = RxOutput::default();
    rx.process(&x, &mut out);
    assert!(out.decodes.is_empty(), "{:#?}", kinds(&out.decodes));
    for p in rx.params() {
        let _ = rx.set_param(&p.key, "nonsense");
    }
    rx.process(&x[..5000], &mut out);
    let _ = rx.status();
}

#[test]
fn domains_place_the_channels() {
    let fs = WIDE_RATE;
    let eu = rx::ELRS_DOMAINS[rx::ELRS_DEFAULT_DOMAIN];
    let o = rx::elrs_channel_offsets(&eu, 866.425e6, fs);
    assert_eq!(o.len(), 13);
    assert!((o[0] + 3.15e6).abs() < 1.0 && (o[12] - 3.15e6).abs() < 1.0);
    // FCC915: 40 channels over 23.4 MHz, at most 16 heard and only those inside the capture
    let fcc = rx::ELRS_DOMAINS[1];
    let o = rx::elrs_channel_offsets(&fcc, 915e6, fs);
    assert!(
        !o.is_empty() && o.len() <= 16 && o.iter().all(|f| f.abs() <= 3.7e6),
        "{o:?}"
    );
}
