// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::*;
use super::rx::Fy3Receiver;
use super::signal::{Fy3Gen, Fy3GenConfig};
use crate::{FY3_AHRPT, FY3_MPT};
use onair_core::{Complex32, Receiver, RxOutput};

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
    eprintln!("frames {} bad {} rows {n} rate {}", rx.frames_ok(), rx.frames_bad(), rx.measured_rate());
    assert!(n >= 4, "{n} good rows, {} frames", rx.frames_ok());
    assert_eq!(rx.measured_rate(), 2.6e6);
    assert_eq!(rx.satellite(), Some("FY-3C"));
    assert!(out.images.iter().any(|i| i.key == "fy3_virr" && i.is_valid()));
    assert!(out.tables.iter().any(|t| t.key == "fy3_link"));
    assert_eq!(out.decodes.len(), 1, "{:?}", out.decodes);
}
