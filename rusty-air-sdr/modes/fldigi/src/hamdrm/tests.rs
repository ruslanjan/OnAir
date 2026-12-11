// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
use super::*;
use crate::common::testutil::{Opt, abuse, run, signal_power};

fn decodes(out: &[RxOutput]) -> Vec<String> {
    out.iter()
        .flat_map(|o| o.decodes.iter())
        .map(|d| d.summary.clone())
        .collect()
}

fn check_picture(out: &[RxOutput]) {
    let im = out
        .iter()
        .flat_map(|o| o.images.iter())
        .next()
        .expect("no picture");
    assert_eq!((im.width, im.height), (64, 48));
    let (_, _, want) = jpeg_rgba(&pic::TEST_JPEG).unwrap();
    assert_eq!(im.rgba, want);
}

fn power(c: &TxConfig) -> f64 {
    signal_power(&mut HamdrmGen::new(c.clone(), pic::TEST_JPEG.to_vec()), 4.0)
}

#[test]
fn layouts_fit() {
    for m in 0..3 {
        for occ in 0..2 {
            for q in 0..3 {
                for p in 0..2 {
                    let l = Layout::new(m, occ, q, p);
                    assert_eq!(l.fac.len(), FAC_CELLS);
                    assert!(l.payload > 20, "{m} {occ} {q} {p}: {}", l.payload);
                }
            }
        }
    }
    let f = Fac {
        mode: 2,
        occ: 1,
        qam: 2,
        prot: 0,
        count: 9,
    };
    assert_eq!(fac_parse(&fac_bits(&f)), Some(f));
}

#[test]
fn mode_b_16qam_noise() {
    let c = TxConfig::default();
    let p = power(&c);
    let mut g = HamdrmGen::new(c, pic::TEST_JPEG.to_vec());
    let mut rx = HamdrmReceiver::new();
    let r = run(
        &mut g,
        &mut rx,
        &Opt {
            seconds: 16.0,
            snr_db: Some(15.0),
            sig_power: p,
            ..Default::default()
        },
    );
    let d = decodes(&r.out);
    assert_eq!(
        d,
        vec!["rusty-air-sdr-test.jpg from LY0AIR, 1484 bytes, image/jpeg".to_string()],
        "{}",
        r.text
    );
    check_picture(&r.out);
    assert!(
        r.text.contains("receiving rusty-air-sdr-test.jpg from LY0AIR"),
        "{}",
        r.text
    );
}

#[test]
fn mode_a_4qam_offset_clock_and_repeat() {
    // a segment of every three is left out of the first transmission: the second one fills them in
    let c = TxConfig {
        mode: 0,
        qam: 0,
        occ: 0,
        prot: 0,
        drop_every: 3,
        repeats: 1,
        offset_hz: 37.0,
        ..Default::default()
    };
    let p = power(&c);
    let mut g = HamdrmGen::new(c, pic::TEST_JPEG.to_vec());
    let mut rx = HamdrmReceiver::new();
    let r = run(
        &mut g,
        &mut rx,
        &Opt {
            seconds: 40.0,
            snr_db: Some(8.0),
            sig_power: p,
            ppm: 100.0,
            ..Default::default()
        },
    );
    assert_eq!(decodes(&r.out).len(), 1, "{}", r.text);
    assert!(r.text.contains("missing"), "{}", r.text);
    check_picture(&r.out);
    let d = r.out.iter().flat_map(|o| o.decodes.iter()).next().unwrap();
    assert!(
        d.fields
            .iter()
            .any(|(k, v)| k == "transmissions" && v == "2"),
        "{:?}",
        d.fields
    );
}

#[test]
fn mode_e_64qam() {
    let c = TxConfig {
        mode: 2,
        qam: 2,
        ..Default::default()
    };
    let p = power(&c);
    let mut g = HamdrmGen::new(c, pic::TEST_JPEG.to_vec());
    let mut rx = HamdrmReceiver::new();
    let r = run(
        &mut g,
        &mut rx,
        &Opt {
            seconds: 10.0,
            snr_db: Some(22.0),
            sig_power: p,
            cfo_hz: -20.0,
            ..Default::default()
        },
    );
    assert_eq!(decodes(&r.out).len(), 1, "{}", r.text);
    check_picture(&r.out);
}

#[test]
fn block_sizes() {
    let mut all = Vec::new();
    for block in [1, 37, 4096] {
        let mut g = HamdrmGen::default();
        let mut rx = HamdrmReceiver::new();
        let r = run(
            &mut g,
            &mut rx,
            &Opt {
                seconds: 8.0,
                snr_db: Some(20.0),
                sig_power: 0.01,
                block,
                ..Default::default()
            },
        );
        all.push((decodes(&r.out), r.text));
    }
    assert_eq!(all[0].0.len(), 1);
    assert_eq!(all[0], all[1]);
    assert_eq!(all[0], all[2]);
}

#[test]
fn bad_input_and_noise() {
    let mut rx = HamdrmReceiver::new();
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
    let mut rx = HamdrmReceiver::new();
    let r = run(
        &mut Silent,
        &mut rx,
        &Opt {
            seconds: 20.0,
            snr_db: Some(0.0),
            ..Default::default()
        },
    );
    assert!(decodes(&r.out).is_empty());
    assert!(jpeg_rgba(&[0xFF, 0xD8, 0xFF, 0xFF, 0, 0, 1]).is_none());
    let _ = rx.status();
}
