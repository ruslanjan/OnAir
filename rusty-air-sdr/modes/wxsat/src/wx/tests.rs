// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::Profile;
use super::proto::*;
use super::rx::WxReceiver;
use super::signal::WxGen;
use crate::apt::test_pixel;
use crate::util::Picture;
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};

fn run(
    p: Profile,
    snr: f64,
    cfo: f64,
    ppm: f64,
    secs: f64,
    block: usize,
) -> (WxReceiver, RxOutput) {
    let rate = p.info().rate;
    let mut g = WxGen::new(p, rate, snr, cfo, ppm, 7);
    let mut rx = WxReceiver::new(p);
    let n = (secs * rate) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let mut all = RxOutput::default();
    let mut done = 0;
    while done < n {
        let k = block.min(n - done);
        g.fill(&mut buf[..k]);
        out.clear();
        rx.process(&buf[..k], &mut out);
        all.decodes.append(&mut out.decodes);
        done += k;
    }
    out.clear();
    rx.flush(&mut out);
    all.images.append(&mut out.images);
    (rx, all)
}

/// Lines of the picture whose first two channels match the test picture (for some line of its 64-line
/// period) in 98 % of the pixels or more.
fn good_lines(pic: &Picture, f: impl Fn(usize, usize, usize) -> u8) -> usize {
    let w = pic.width;
    pic.lines
        .iter()
        .flatten()
        .filter(|l| {
            (0..64).any(|y| {
                let bad = (0..2)
                    .flat_map(|c| (0..w).map(move |x| (c, x)))
                    .filter(|&(c, x)| l[c * w + x] != f(c, x, y))
                    .count();
                bad * 50 <= 2 * w
            })
        })
        .count()
}

#[test]
fn noaa_hrpt_avhrr_and_hirs() {
    let (rx, out) = run(Profile::NoaaHrpt, 10.0, 25_000.0, 30.0, 1.3, 4096);
    let n = good_lines(&rx.pictures()[0], |c, x, y| {
        (test_pixel(c, x, y) >> 2) as u8
    });
    assert!(n >= 6, "{n} good lines, {} frames", rx.frames_ok());
    assert_eq!(rx.scid(), Some(15));
    assert!(
        out.images
            .iter()
            .any(|i| i.key == "avhrr_colour" && i.is_valid())
    );
}

#[test]
fn noaa_gac() {
    let (rx, _) = run(Profile::NoaaGac, 9.0, -40_000.0, 0.0, 0.12, 4096);
    let n = good_lines(&rx.pictures()[0], |c, x, y| {
        (test_pixel(c, x, y) >> 2) as u8
    });
    assert!(n >= 6, "{n} good lines, {} frames", rx.frames_ok());
}

#[test]
fn noaa_dsb_hirs() {
    let (rx, _) = run(Profile::NoaaDsb, 12.0, 300.0, 0.0, 12.5, 4096);
    assert!(rx.frames_ok() >= 100, "{} frames", rx.frames_ok());
    let p = &rx.pictures()[0];
    assert!(p.height() >= 1);
    // HIRS channel 1 (index 0), element 9 of line 1: 4096 + pixel, shifted by 5
    let line = p.lines.iter().flatten().nth(1).expect("two HIRS lines");
    assert_eq!(
        line[55 - 9],
        ((4096 + test_pixel(0, 9, 1) as u32) >> 5) as u8
    );
}

#[test]
fn meteor_hrpt_msumr() {
    let (rx, _) = run(Profile::MeteorHrpt, 10.0, 15_000.0, -40.0, 1.0, 4096);
    let n = good_lines(&rx.pictures()[0], |c, x, y| {
        (test_pixel(c, x, y) >> 2) as u8
    });
    assert!(n >= 4, "{n} good lines, {} frames", rx.frames_ok());
}

#[test]
fn elektro_rdas_ir() {
    let (rx, _) = run(Profile::ElektroRdas, 10.0, 100_000.0, 0.0, 0.08, 4096);
    let n = good_lines(&rx.pictures()[0], |c, x, y| {
        (test_pixel(c, 2 * x, 2 * y) >> 2) as u8
    });
    assert!(n >= 2, "{n} good lines, {} frames", rx.frames_ok());
}

#[test]
fn aws_mwr() {
    let (rx, _) = run(Profile::Aws, 5.0, 30_000.0, 20.0, 0.4, 4096);
    assert!(rx.frames_ok() >= 30, "{} frames", rx.frames_ok());
    assert!(rx.pictures()[0].height() >= 5);
}

#[test]
fn msg_raw_seviri() {
    let (rx, _) = run(Profile::MsgRaw, 5.0, -20_000.0, 0.0, 0.9, 4096);
    assert!(rx.frames_ok() >= 250, "{} frames", rx.frames_ok());
    let p = &rx.pictures()[0];
    let lines = p.lines.iter().flatten().count();
    assert!(lines >= 1, "{lines} lines");
    // channel 1 of the first row written is filled
    let l = p.lines.iter().flatten().next().unwrap();
    let nz = l[..SEVIRI_NRM_OUT_W].iter().filter(|&&v| v != 0).count();
    assert!(nz > SEVIRI_NRM_OUT_W / 2);
}

#[test]
fn blocks_of_1_37_4096_agree() {
    let mut first: Option<Vec<Option<Vec<u8>>>> = None;
    for block in [1usize, 37, 4096] {
        let (rx, _) = run(Profile::NoaaGac, 12.0, 5000.0, 0.0, 0.04, block);
        let l = rx.pictures()[0].lines.clone();
        assert!(!l.is_empty());
        match &first {
            None => first = Some(l),
            Some(f) => assert_eq!(f, &l, "block {block}"),
        }
    }
}

#[test]
fn bad_input_does_not_panic() {
    for p in [
        Profile::NoaaHrpt,
        Profile::NoaaGac,
        Profile::NoaaDsb,
        Profile::MeteorHrpt,
        Profile::ElektroRdas,
        Profile::Aws,
        Profile::MsgRaw,
    ] {
        let mut rx = WxReceiver::new(p);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        rx.process(
            &vec![Complex32::new(f32::NAN, f32::INFINITY); 70_000],
            &mut out,
        );
        let mut s = 1u64;
        let junk: Vec<Complex32> = (0..70_000)
            .map(|_| {
                s = s.wrapping_mul(6364136223846793005).wrapping_add(1);
                Complex32::new(
                    (s >> 40) as f32 / 1e7 - 0.8,
                    (s >> 20 & 0xFFFF) as f32 / 3e4 - 1.0,
                )
            })
            .collect();
        rx.process(&junk, &mut out);
        let _ = rx.status();
        assert!(rx.set_param("view", "nonsense").is_err());
        assert!(rx.set_param("view", "1").is_ok());
    }
}
