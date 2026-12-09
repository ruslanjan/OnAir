// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn expected(x: usize, y: usize, ch: usize) -> f64 {
    let v = test_pixel(ch, x, y) as f64 / 1023.0;
    let env = 0.1 + 0.85 * v;
    ((env - 0.1425) / 0.765 * 255.0).clamp(0.0, 255.0)
}

fn run(g: &mut AptGen, rx: &mut AptReceiver, secs: f64, block: usize) {
    let n = (secs * RATE) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let mut done = 0;
    while done < n {
        let k = block.min(n - done);
        g.fill(&mut buf[..k]);
        rx.process(&buf[..k], &mut out);
        done += k;
    }
    rx.flush(&mut out);
}

/// Mean absolute error of channel A after the best gain and offset (the levels come from sync A,
/// whose 1040 Hz square wave the envelope smooths), on the lines received from the third on.
fn error(rx: &AptReceiver) -> (usize, f64) {
    let p = rx.picture();
    let (mut e, mut n) = (0.0, 0usize);
    let mut lines = 0;
    for l in p.lines.iter().skip(2).flatten() {
        lines += 1;
        let mut best = f64::MAX;
        for y in 0..64 {
            let xs: Vec<f64> = (0..909).map(|x| expected(x, y, 0)).collect();
            let ys: Vec<f64> = (0..909).map(|x| l[86 + x] as f64).collect();
            let (mx, my) = (
                xs.iter().sum::<f64>() / 909.0,
                ys.iter().sum::<f64>() / 909.0,
            );
            let sxy: f64 = xs.iter().zip(&ys).map(|(a, b)| (a - mx) * (b - my)).sum();
            let sxx: f64 = xs.iter().map(|a| (a - mx) * (a - mx)).sum();
            let k = sxy / sxx.max(1e-9);
            let r: f64 = xs
                .iter()
                .zip(&ys)
                .map(|(a, b)| (b - my - k * (a - mx)).abs())
                .sum();
            best = best.min(r);
        }
        e += best;
        n += 909;
    }
    (lines, e / n.max(1) as f64)
}

#[test]
fn clean_and_noisy_pictures() {
    // 25 dB C/N in 40 kHz; then 12 dB with an offset and a clock error
    let mut g = AptGen::new(RATE, 25.0, 1);
    let mut rx = AptReceiver::new(RATE);
    run(&mut g, &mut rx, 9.0, 4096);
    let (lines, err) = error(&rx);
    assert!(lines >= 12, "{lines} lines");
    assert!(err < 3.0, "error {err}");

    let mut g = AptGen::new(RATE, 12.0, 2);
    g.cfo_hz = 1500.0;
    g.clock_ppm = 50.0;
    let mut rx = AptReceiver::new(RATE);
    run(&mut g, &mut rx, 9.0, 4096);
    let (lines, err) = error(&rx);
    assert!(lines >= 12, "{lines} lines");
    assert!(err < 10.0, "error {err}");
}

#[test]
fn block_sizes_give_the_same_picture() {
    let mut first: Option<Vec<Option<Vec<u8>>>> = None;
    for block in [1usize, 37, 4096] {
        let mut g = AptGen::new(RATE, 20.0, 4);
        let mut rx = AptReceiver::new(RATE);
        run(&mut g, &mut rx, 4.0, block);
        let l = rx.picture().lines.clone();
        assert!(l.len() >= 4);
        match &first {
            None => first = Some(l),
            Some(f) => assert_eq!(f, &l),
        }
    }
}
