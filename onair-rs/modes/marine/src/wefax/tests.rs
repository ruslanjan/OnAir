// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Weather fax tests: charts through noise, mistuned, with a clock error, joined without phasing; block sizes; bad
//! input. The decoded picture is compared with the chart that was sent.

use super::fax::{Grey, test_chart};
use super::*;
use crate::util::{abuse, add_noise};

#[derive(Default)]
struct Collected {
    decodes: Vec<Decode>,
    images: Vec<ImageOut>,
}

fn feed_blocks(rx: &mut WefaxReceiver, x: &[Complex32], block: usize, c: &mut Collected) {
    let mut out = RxOutput::default();
    for ch in x.chunks(block.max(1)) {
        out.clear();
        rx.process(ch, &mut out);
        c.decodes.append(&mut out.decodes);
        c.images.append(&mut out.images);
    }
}

fn run(x: &[Complex32], block: usize) -> (Collected, WefaxReceiver) {
    let mut rx = WefaxReceiver::new();
    rx.set_tuning(7_878_100.0, 0.0);
    let mut c = Collected::default();
    feed_blocks(&mut rx, x, block, &mut c);
    (c, rx)
}

fn shift(x: &mut [Complex32], hz: f64) {
    for (i, v) in x.iter_mut().enumerate() {
        let p = 2.0 * std::f64::consts::PI * hz * i as f64 / RATE;
        *v *= Complex32::new(p.cos() as f32, p.sin() as f32);
    }
}

/// Mean absolute grey difference (0..255) of the picture against the chart, the best over small shifts.
fn diff(img: &ImageOut, chart: &Grey) -> f64 {
    let (w, h) = (img.width as i64, img.height as i64);
    assert_eq!(w as usize, chart.width);
    let mut best = f64::MAX;
    for dy in -2i64..=2 {
        for dx in -12i64..=12 {
            let (mut s, mut n) = (0.0, 0u64);
            for y in 4..h - 4 {
                let cy = y + dy;
                if cy < 0 || cy >= chart.height as i64 {
                    continue;
                }
                for x in (0..w).step_by(3) {
                    let cx = (x + dx).rem_euclid(w);
                    let a = f64::from(img.rgba[((y * w + x) * 4) as usize]);
                    let b = f64::from(chart.pix[(cy * w + cx) as usize]);
                    s += (a - b).abs();
                    n += 1;
                }
            }
            if n > 0 {
                best = best.min(s / n as f64);
            }
        }
    }
    best
}

fn final_image(c: &Collected) -> &ImageOut {
    c.images
        .iter()
        .rev()
        .find(|i| !i.partial)
        .expect("a finished picture")
}

#[test]
fn chart_576_120_noise_and_mistuning() {
    // 15 dB SNR in 3 kHz, the radio 40 Hz off (the tone windows are +-55 Hz)
    let lines = 60;
    let mut x = vec![Complex32::default(); RATE as usize / 2];
    x.extend(render(576, 120, lines, [5.0, 10.0, 5.0, 3.0], 0.2));
    shift(&mut x, 40.0);
    add_noise(
        &mut x,
        sigma_for(0.04, 15.0, 3000.0, RATE),
        &mut Rng::new(1),
    );
    let (c, rx) = run(&x, 4096);
    assert_eq!(c.decodes.len(), 1, "{:?} {:?}", c.decodes, rx.decoder().st);
    let d = &c.decodes[0];
    let f = |k: &str| {
        d.fields
            .iter()
            .find(|(n, _)| n == k)
            .map(|x| x.1.clone())
            .unwrap_or_default()
    };
    assert_eq!(f("ioc"), "576");
    assert_eq!(f("lpm"), "120");
    assert!(f("station").contains("DWD Pinneberg"), "{}", f("station"));
    let img = final_image(&c);
    assert_eq!(img.width, 1809);
    assert!(
        (img.height as i64 - lines as i64).abs() <= 2,
        "{} lines",
        img.height
    );
    let e = diff(img, &test_chart(1809, lines, 5));
    assert!(e < 25.0, "mean error {e}");
    assert!(
        (rx.decoder().st.black_hz - 1540.0).abs() < 30.0,
        "{}",
        rx.decoder().st.black_hz
    );
}

#[test]
fn chart_288_240_weak_with_clock_error() {
    // IOC 288, 240 lpm, 8 dB SNR in 3 kHz, the sender's clock 150 ppm slow (the lines are longer)
    let lines = 40;
    let mut src = fax::FaxAudioSource::new(
        RATE * (1.0 + 150e-6),
        288,
        240,
        lines,
        5,
        [5.0, 8.0, 5.0, 2.0],
    );
    let mut x = vec![Complex32::default(); src.total_len() + RATE as usize];
    src.generate_iq(&mut x[RATE as usize..], 0.2);
    add_noise(&mut x, sigma_for(0.04, 8.0, 3000.0, RATE), &mut Rng::new(2));
    let (c, rx) = run(&x, 4096);
    assert_eq!(c.decodes.len(), 1, "{:?}", c.decodes);
    let img = final_image(&c);
    assert_eq!(img.width, 904);
    let s = rx.decoder().st.slant_ppm;
    assert!((s - 150.0).abs() < 60.0, "slant {s}");
    let e = diff(img, &test_chart(904, lines, 5));
    assert!(e < 40.0, "mean error {e}");
}

#[test]
fn joined_without_phasing() {
    // the receiver starts in the middle of a 120 lpm picture: no start tone, no phasing
    let lines = 90;
    let full = render(576, 120, lines, [1.0, 1.0, 5.0, 3.0], 0.2);
    let skip = (RATE * 1.5 + RATE * 0.5 * 10.0) as usize; // tone, phasing line, white line and ten picture lines
    let mut x = full[skip..].to_vec();
    add_noise(
        &mut x,
        sigma_for(0.04, 20.0, 3000.0, RATE),
        &mut Rng::new(3),
    );
    let (c, _) = run(&x, 4096);
    assert_eq!(c.decodes.len(), 1, "{:?}", c.decodes);
    let img = final_image(&c);
    assert!(img.height >= 40, "{} lines", img.height);
}

#[test]
fn block_sizes_agree() {
    let mut x = render(288, 240, 12, [5.0, 5.0, 5.0, 1.0], 0.2);
    add_noise(
        &mut x,
        sigma_for(0.04, 20.0, 3000.0, RATE),
        &mut Rng::new(4),
    );
    let (a, _) = run(&x, 4096);
    assert_eq!(a.decodes.len(), 1);
    let want = final_image(&a).rgba.clone();
    for b in [1, 37] {
        let (c, _) = run(&x, b);
        assert_eq!(c.decodes.len(), 1, "block {b}");
        assert!(final_image(&c).rgba == want, "block {b}");
    }
}

#[test]
fn generator_decodes() {
    let mut g = WefaxGen::new();
    let n = g.src.total_len();
    let x = crate::util::generate(&mut g, n);
    let (c, _) = run(&x, 4096);
    assert_eq!(c.decodes.len(), 1);
    assert!(diff(final_image(&c), &test_chart(1809, 200, 5)) < 15.0);
}

#[test]
fn settings() {
    let mut rx = WefaxReceiver::new();
    assert!(rx.set_param("lpm", "120").is_ok());
    assert!(rx.set_param("lpm", "77").is_err());
    assert!(rx.set_param("slant", "NaN").is_err());
    assert!(rx.set_param("slant", "12.5").is_ok());
    assert!(rx.set_param("start_now", "true").is_ok());
    assert_eq!(rx.decoder().st.state, 2);
    assert!(rx.set_param("stop_now", "true").is_ok());
    assert_eq!(rx.decoder().st.state, 3);
}

#[test]
fn bad_input() {
    let mut rx = WefaxReceiver::new();
    abuse(&mut rx, RATE);
    let mut rng = Rng::new(9);
    let x: Vec<Complex32> = (0..RATE as usize * 8)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    let mut c = Collected::default();
    feed_blocks(&mut rx, &x, 4096, &mut c);
    assert!(c.decodes.is_empty());
}
