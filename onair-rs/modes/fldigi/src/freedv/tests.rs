// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
use super::*;
use crate::common::Rng;
use crate::common::testutil::{Opt, abuse, run};

#[test]
fn golay_corrects_three() {
    let mut rng = Rng::new(1);
    for _ in 0..2000 {
        let d = (rng.next_u64() & 0xFFF) as u32;
        let cw = golay_encode(d);
        let mut e = 0u32;
        for _ in 0..(rng.next_u64() % 4) {
            e |= 1 << (rng.next_u64() % 23);
        }
        assert_eq!(golay_decode(cw ^ e), cw);
    }
}

#[test]
fn varicode_round_trip() {
    let mut d = VaricodeDec::default();
    let mut s = String::new();
    for &c in b"ONAIR TEST 123\r" {
        for b in varicode_encode(c) {
            if let Some(x) = d.bit(b) {
                s.push(x as char);
            }
        }
    }
    assert_eq!(s, "ONAIR TEST 123\r");
}

#[test]
fn codec_takes_any_bits() {
    let mut c = Codec2::new(Codec2Mode::MODE_1300);
    let mut rng = Rng::new(4);
    let mut sp = vec![0i16; SPEECH];
    for _ in 0..200 {
        let b: Vec<u8> = (0..7).map(|_| rng.next_u64() as u8).collect();
        c.decode(&mut sp, &b);
    }
}

fn texts(out: &[RxOutput]) -> Vec<String> {
    out.iter()
        .flat_map(|o| o.decodes.iter())
        .map(|d| d.summary.clone())
        .collect()
}

fn audio(out: &[RxOutput]) -> Vec<f32> {
    out.iter()
        .filter_map(|o| o.audio.as_ref())
        .flat_map(|a| a.samples.iter().copied())
        .collect()
}

#[test]
fn noise_6db() {
    let mut g = FreedvGen::default();
    let mut rx = FreedvReceiver::new();
    let r = run(
        &mut g,
        &mut rx,
        &Opt {
            seconds: 12.0,
            snr_db: Some(6.0),
            sig_power: 0.35 * 0.35,
            ..Default::default()
        },
    );
    let t = texts(&r.out);
    assert!(
        t.iter().any(|l| l == "text: ONAIR TEST"),
        "{t:?} / {}",
        r.text
    );
    let a = audio(&r.out);
    assert!(a.len() > 48_000 * 8, "{} samples", a.len());
    let rms = (a.iter().map(|v| v * v).sum::<f32>() / a.len() as f32).sqrt();
    assert!(rms > 0.01, "rms {rms}");
    assert!(rx.status().locked);
}

#[test]
fn offset_and_clock() {
    let mut g = FreedvGen::default();
    let mut rx = FreedvReceiver::new();
    let r = run(
        &mut g,
        &mut rx,
        &Opt {
            seconds: 14.0,
            snr_db: Some(8.0),
            sig_power: 0.35 * 0.35,
            cfo_hz: 55.0,
            ppm: 150.0,
            ..Default::default()
        },
    );
    let t = texts(&r.out);
    assert!(
        t.iter().any(|l| l == "text: ONAIR TEST"),
        "{t:?} / {}",
        r.text
    );
    assert!(
        (rx.rx.modem.foff - 55.0).abs() < 5.0,
        "foff {}",
        rx.rx.modem.foff
    );
}

#[test]
fn block_sizes() {
    let mut all = Vec::new();
    for block in [1, 37, 4096] {
        let mut g = FreedvGen::default();
        let mut rx = FreedvReceiver::new();
        let r = run(
            &mut g,
            &mut rx,
            &Opt {
                seconds: 8.0,
                snr_db: Some(15.0),
                sig_power: 0.35 * 0.35,
                block,
                ..Default::default()
            },
        );
        all.push((texts(&r.out), r.text, audio(&r.out).len()));
    }
    assert!(!all[0].0.is_empty());
    assert_eq!(all[0], all[1]);
    assert_eq!(all[0], all[2]);
}

#[test]
fn bad_input_and_noise() {
    let mut rx = FreedvReceiver::new();
    abuse(&mut rx);
    struct Silent;
    impl Generator for Silent {
        fn mode(&self) -> ModeId {
            ID
        }
        fn generate(&mut self, out: &mut [Complex32]) {
            out.fill(Complex32::default());
        }
    }
    let mut rx = FreedvReceiver::new();
    let r = run(
        &mut Silent,
        &mut rx,
        &Opt {
            seconds: 30.0,
            snr_db: Some(0.0),
            ..Default::default()
        },
    );
    assert!(texts(&r.out).is_empty());
    assert!(audio(&r.out).is_empty());
}
