// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::*;
use super::rx::{LrptReceiver, RATE};
use super::signal::LrptGen;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};

/// Runs `sec` seconds of the test signal through a receiver in blocks of `block`.
fn run(
    m: u8,
    set: u8,
    snr: f64,
    cfo: f64,
    ppm: f64,
    sec: f64,
    block: usize,
) -> (LrptReceiver, RxOutput) {
    let mut g = LrptGen::new(RATE, m, snr, cfo, ppm, 7);
    let mut rx = LrptReceiver::new(RATE);
    rx.set_modulation(set);
    let mut out = RxOutput::default();
    let mut left = (sec * RATE) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    while left > 0 {
        let n = left.min(block);
        g.fill(&mut buf[..n]);
        rx.process(&buf[..n], &mut out);
        left -= n;
    }
    rx.flush(&mut out);
    (rx, out)
}

/// Mean absolute error of the received rows against the test picture, and the number of rows.
fn picture_error(rx: &LrptReceiver, ch: usize) -> (f64, usize) {
    let p = rx.picture();
    let (mut err, mut n, mut rows) = (0.0, 0usize, 0usize);
    for r in 0..p.height() / 8 {
        let Some(Some(first)) = p.lines.get(r * 8) else {
            continue;
        };
        // the generator's row number: find it by the best match of the first line
        let seg = &first[ch * IMAGE_WIDTH..(ch + 1) * IMAGE_WIDTH];
        let best = (0..200)
            .map(|gr| {
                let e: f64 = (0..IMAGE_WIDTH)
                    .step_by(7)
                    .map(|x| (seg[x] as f64 - test_pixel(ch, x, gr * 8) as f64).abs())
                    .sum();
                (e, gr)
            })
            .fold((f64::MAX, 0), |a, b| if b.0 < a.0 { b } else { a });
        rows += 1;
        for y in 0..8 {
            if let Some(Some(l)) = p.lines.get(r * 8 + y) {
                for x in 0..IMAGE_WIDTH {
                    err += (l[ch * IMAGE_WIDTH + x] as f64
                        - test_pixel(ch, x, best.1 * 8 + y) as f64)
                        .abs();
                    n += 1;
                }
            }
        }
    }
    (if n > 0 { err / n as f64 } else { f64::MAX }, rows)
}

fn check(rx: &LrptReceiver, out: &RxOutput, min_rows: usize) {
    let (e, rows) = picture_error(rx, 0);
    assert!(
        rows >= min_rows,
        "rows {rows}, frames ok {} bad {}, {}",
        rx.frames_ok,
        rx.frames_bad,
        rx.status().text
    );
    // JPEG at quality 80 on the sharp grid lines of the test picture costs about 5 levels on its own
    assert!(e < 8.0, "picture error {e}");
    assert!(
        out.images
            .iter()
            .any(|i| i.key == "lrpt" && i.width == IMAGE_WIDTH as u32)
    );
}

#[test]
fn oqpsk72_with_offsets() {
    let (rx, out) = run(1, 1, 5.0, 3000.0, 30.0, 12.0, 4096);
    check(&rx, &out, 20);
}

#[test]
fn qpsk72() {
    let (rx, out) = run(2, 2, 5.0, -2000.0, -20.0, 10.0, 4096);
    check(&rx, &out, 15);
}

#[test]
fn automatic_finds_qpsk() {
    let (rx, out) = run(2, 0, 12.0, 1000.0, 0.0, 20.0, 4096);
    check(&rx, &out, 1);
}

#[test]
fn block_sizes_agree() {
    let a = run(1, 1, 10.0, 500.0, 0.0, 5.0, 1);
    let b = run(1, 1, 10.0, 500.0, 0.0, 5.0, 37);
    let c = run(1, 1, 10.0, 500.0, 0.0, 5.0, 4096);
    assert!(a.0.frames_ok > 0);
    assert_eq!(a.0.frames_ok, b.0.frames_ok);
    assert_eq!(a.0.frames_ok, c.0.frames_ok);
    assert_eq!(a.0.picture().lines, c.0.picture().lines);
}

#[test]
fn junk_does_not_panic() {
    let mut rx = LrptReceiver::new(RATE);
    let mut out = RxOutput::default();
    let mut r = Rng::new(3);
    let mut v: Vec<Complex32> = (0..400_000).map(|_| r.cgauss(1.0)).collect();
    v[5] = Complex32::new(f32::NAN, 1.0);
    v[9] = Complex32::new(f32::INFINITY, f32::NEG_INFINITY);
    rx.process(&v, &mut out);
    rx.process(&[], &mut out);
    rx.process(&vec![Complex32::new(0.0, 0.0); 300_000], &mut out);
    for m in ["automatic", "oqpsk80", "qpsk72"] {
        rx.set_param("modulation", m).unwrap();
        rx.process(&v[..100_000], &mut out);
    }
    assert!(rx.set_param("view", "nope").is_err());
    let _ = rx.status();
    rx.reset();
}

#[test]
fn oqpsk80_interleaved() {
    // the de-interleaver holds 36 x 36 x 2048 bits (16.6 s at 80k): the first frames come after that
    let (rx, out) = run(3, 3, 9.0, -1500.0, 10.0, 26.0, 4096);
    check(&rx, &out, 1);
}
