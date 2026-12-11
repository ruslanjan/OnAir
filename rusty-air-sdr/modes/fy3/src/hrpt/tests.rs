// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::Variant;
use super::proto::*;
use super::rx::HrptReceiver;
use super::signal::{HrptGen, HrptGenConfig};
use crate::HRPT_AHRPT;
use crate::fy3::tests::good_rows;
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};

fn run(c: HrptGenConfig, link: Option<&str>, secs: f64, block: usize) -> (HrptReceiver, RxOutput) {
    let mut g = HrptGen::new(HRPT_AHRPT, c.clone());
    let mut rx = HrptReceiver::new(HRPT_AHRPT, c.rate);
    if let Some(l) = link {
        rx.set_param("link", l).unwrap();
    }
    let n = (secs * c.rate) as usize;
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
    all.tables.append(&mut out.tables);
    all.decodes.append(&mut out.decodes);
    (rx, all)
}

fn avhrr(c: usize, x: usize, y: usize) -> u8 {
    (test_pixel(c, x, y) >> 2) as u8
}

#[test]
fn metop_avhrr() {
    let mut c = HrptGenConfig::new(6e6, Variant::Metop);
    c.snr_db = 5.0;
    c.cfo_hz = 30_000.0;
    c.clock_ppm = 30.0;
    let (rx, out) = run(c, None, 1.0, 4096);
    let n = good_rows(rx.picture(), 5, avhrr);
    eprintln!(
        "MetOp frames {} bad {} rows {n}",
        rx.frames_ok(),
        rx.frames_bad()
    );
    assert!(n >= 4, "{n} rows, {} frames", rx.frames_ok());
    assert_eq!(rx.satellite(), Some("MetOp-B"));
    assert!(
        out.images
            .iter()
            .any(|i| i.key == "hrpt_avhrr" && i.is_valid())
    );
    assert!(out.tables.iter().any(|t| t.key == "hrpt_frames"));
    assert_eq!(out.decodes.len(), 1);
}

#[test]
fn noaa_hrpt_automatic() {
    let mut c = HrptGenConfig::new(6e6, Variant::Noaa);
    c.snr_db = 10.0;
    c.cfo_hz = -20_000.0;
    let (rx, _) = run(c.clone(), Some("NOAA HRPT"), 1.2, 4096);
    let n = good_rows(rx.picture(), 5, avhrr);
    eprintln!(
        "NOAA frames {} bad {} rows {n}",
        rx.frames_ok(),
        rx.frames_bad()
    );
    assert!(n >= 5, "{n} rows");
    assert_eq!(rx.satellite(), Some("NOAA-19"));
    // automatic: MetOp is tried first (two turns of 3 s), then NOAA
    c.rate = 4e6;
    let (rx, _) = run(c, None, 7.5, 65536);
    assert_eq!(rx.variant(), Variant::Noaa, "{} frames", rx.frames_ok());
    assert!(rx.frames_ok() >= 5, "{}", rx.frames_ok());
}

#[test]
fn block_sizes_give_the_same_frames() {
    let mut c = HrptGenConfig::new(6e6, Variant::Metop);
    c.snr_db = 8.0;
    let r: Vec<(u64, u64, u64)> = [1usize, 37, 4096]
        .iter()
        .map(|&b| {
            let (rx, _) = run(c.clone(), None, 0.3, b);
            (rx.frames_ok(), rx.frames_bad(), rx.picture().got)
        })
        .collect();
    assert!(r[0].0 > 30, "{r:?}");
    assert!(r.iter().all(|x| *x == r[0]), "{r:?}");
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = HrptReceiver::new(HRPT_AHRPT, 6e6);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 200_000];
    let mut s = 7u64;
    for v in junk.iter_mut().skip(500) {
        s = s
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        *v = Complex32::new((s >> 40) as f32 / 1e7 - 0.8, (s >> 20 & 0xFFF) as f32);
    }
    rx.process(&junk, &mut out);
    rx.set_param("link", "NOAA HRPT").unwrap();
    rx.process(&junk, &mut out);
    rx.process(&vec![Complex32::new(1.0, 0.0); 1_000_000], &mut out);
    assert!(rx.set_param("link", "x").is_err());
    assert!(rx.set_param("view", "9").is_err());
    let _ = rx.status();
}
