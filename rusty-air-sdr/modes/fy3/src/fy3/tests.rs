// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::*;
use super::rx::Fy3Receiver;
use super::signal::{Fy3Gen, Fy3GenConfig};
use crate::{FY3_AHRPT, FY3_MPT};
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};

pub fn run(c: Fy3GenConfig, rx_rate: f64, secs: f64, block: usize) -> (Fy3Receiver, RxOutput) {
    let id = if c.product == 1 { FY3_MPT } else { FY3_AHRPT };
    let mut g = Fy3Gen::new(id, c.clone());
    let mut rx = Fy3Receiver::new(id, c.product, rx_rate);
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

/// Rows of a picture equal to the test picture (top 8 bits of `f(c, x, y)`) in the first channels
/// for 98 % of the pixels.
pub fn good_rows(
    pic: &crate::util::Picture,
    chans: usize,
    f: impl Fn(usize, usize, usize) -> u8,
) -> usize {
    let w = pic.width;
    pic.lines
        .iter()
        .flatten()
        .filter(|l| {
            (0..64).any(|y| {
                let bad = (0..chans)
                    .flat_map(|c| (0..w).map(move |x| (c, x)))
                    .filter(|&(c, x)| l[c * w + x] != f(c, x, y))
                    .count();
                bad * 50 <= chans * w
            })
        })
        .count()
}

#[test]
fn ahrpt_virr_pictures() {
    let mut c = Fy3GenConfig::new(6e6, 0);
    c.snr_db = 6.0;
    c.cfo_hz = 25_000.0;
    c.clock_ppm = 30.0;
    c.duty = 1.0;
    let (rx, out) = run(c, 6e6, 0.8, 4096);
    let pic = rx.picture(Inst::Virr).expect("VIRR picture");
    let n = good_rows(pic, 3, |ch, x, y| (test_pixel(ch, x, y) >> 2) as u8);
    eprintln!(
        "frames {} bad {} rows {n} rate {}",
        rx.frames_ok(),
        rx.frames_bad(),
        rx.measured_rate()
    );
    assert!(n >= 4, "{n} good rows, {} frames", rx.frames_ok());
    assert_eq!(rx.measured_rate(), 2.6e6);
    assert_eq!(rx.satellite(), Some("FY-3C"));
    assert!(
        out.images
            .iter()
            .any(|i| i.key == "fy3_virr" && i.is_valid())
    );
    assert!(out.tables.iter().any(|t| t.key == "fy3_link"));
    assert_eq!(out.decodes.len(), 1, "{:?}", out.decodes);
}

#[test]
fn ahrpt_fy3b_rate_measured_inverted_spectrum_swapped_rails() {
    let mut c = Fy3GenConfig::new(6e6, 0);
    c.sat = 1;
    c.symbol_rate = 2.8e6;
    c.snr_db = 8.0;
    c.cfo_hz = -40_000.0;
    c.conjugate = true;
    c.swap_iq = true;
    c.duty = 1.0;
    let (rx, _) = run(c, 6e6, 0.6, 4096);
    eprintln!(
        "frames {} bad {} rate {}",
        rx.frames_ok(),
        rx.frames_bad(),
        rx.measured_rate()
    );
    assert_eq!(rx.measured_rate(), 2.8e6);
    assert!(rx.frames_ok() >= 100, "{} frames", rx.frames_ok());
    assert_eq!(rx.satellite(), Some("FY-3B"));
    let pic = rx.picture(Inst::Virr).expect("VIRR picture");
    assert!(good_rows(pic, 3, |ch, x, y| (test_pixel(ch, x, y) >> 2) as u8) >= 2);
}

#[test]
fn ahrpt_low_snr_frames() {
    let mut c = Fy3GenConfig::new(6e6, 0);
    c.snr_db = 4.0;
    c.cfo_hz = 10_000.0;
    let (rx, _) = run(c, 6e6, 0.6, 4096);
    eprintln!("4 dB: frames {} bad {}", rx.frames_ok(), rx.frames_bad());
    assert!(rx.frames_ok() >= 80, "{} frames", rx.frames_ok());
}

#[test]
fn ahrpt_mersi2_of_fy3d() {
    let mut c = Fy3GenConfig::new(6e6, 0);
    c.sat = 3;
    c.snr_db = 10.0;
    c.duty = 1.0;
    c.lead_frames = 60;
    let (rx, out) = run(c, 6e6, 1.3, 4096);
    eprintln!("frames {} bad {}", rx.frames_ok(), rx.frames_bad());
    assert_eq!(rx.satellite(), Some("FY-3D"));
    let pic = rx.picture(Inst::Mersi2).expect("MERSI-II picture");
    // the first 250 m channel, row 0 of scan 0: the average of lines 0 .. 3
    let l = pic.lines[0].as_ref().expect("row 0");
    for x in (0..pic.width).step_by(101) {
        let s: u32 = (0..16)
            .map(|k| (test_pixel(0, 4 * x + k % 4, k / 4) as u32) << 2)
            .sum();
        assert_eq!(l[x], ((s / 16) >> 4) as u8, "x {x}");
    }
    assert!(
        out.images
            .iter()
            .any(|i| i.key == "fy3_mersi2" && i.partial)
    );
}

#[test]
fn mpt_mersi_rm() {
    let mut c = Fy3GenConfig::new(crate::MPT_RATE, 1);
    c.sat = 6;
    c.snr_db = 8.0;
    c.cfo_hz = 60_000.0;
    c.clock_ppm = -20.0;
    c.duty = 1.0;
    c.lead_frames = 200;
    let (rx, _) = run(c, crate::MPT_RATE, 0.12, 4096);
    eprintln!("MPT frames {} bad {}", rx.frames_ok(), rx.frames_bad());
    let pic = rx.picture(Inst::MersiRM).expect("MERSI-RM picture");
    let n = good_rows(pic, 2, |ch, x, y| ((test_pixel(ch, x, y) << 2) >> 4) as u8);
    assert!(n >= 10, "{n} rows");
}

#[test]
fn block_sizes_give_the_same_frames() {
    let mut c = Fy3GenConfig::new(6e6, 0);
    c.snr_db = 10.0;
    c.duty = 1.0;
    let r: Vec<(u64, u64)> = [1usize, 37, 4096]
        .iter()
        .map(|&b| {
            let (rx, _) = run(c.clone(), 6e6, 0.3, b);
            (rx.frames_ok(), rx.frames_bad())
        })
        .collect();
    assert!(r[0].0 > 30, "{r:?}");
    assert!(r.iter().all(|x| *x == r[0]), "{r:?}");
}

#[test]
fn bad_input_does_not_panic() {
    for (id, p, rate) in [(FY3_AHRPT, 0u8, 6e6), (FY3_MPT, 1, crate::MPT_RATE)] {
        let mut rx = Fy3Receiver::new(id, p, rate);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 300_000];
        let mut s = 1u64;
        for (i, v) in junk.iter_mut().enumerate().skip(1000) {
            s = s
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            *v = Complex32::new((s >> 40) as f32 / 1e7 - 0.8, (i % 7) as f32 * 1e20);
        }
        rx.process(&junk, &mut out);
        rx.process(&vec![Complex32::new(1.0, 0.0); 2_000_000], &mut out);
        let _ = rx.status();
        assert!(rx.set_param("view", "bogus").is_err());
        assert!(rx.set_param("symbol_rate", "NaN").is_err());
        rx.set_param("symbol_rate", "1e3").unwrap();
        rx.process(&junk[..5000], &mut out);
        // a symbol rate the input cannot hold: refused quietly
        rx.set_param("symbol_rate", "90e6").unwrap();
        rx.process(&junk[..5000], &mut out);
        assert!(rx.status().text.contains("too low"));
    }
}
