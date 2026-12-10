// SPDX-License-Identifier: GPL-3.0-or-later

use super::*;

fn db(x: f32) -> f32 {
    20.0 * x.max(1e-12).log10()
}

#[test]
fn lowpass_response() {
    let taps = lowpass_taps(0.1, 0.05);
    assert!(taps.len() % 2 == 1);
    assert!(db(response(&taps, 0.0)).abs() < 0.05);
    assert!(db(response(&taps, 0.07)).abs() < 0.1);
    assert!((db(response(&taps, 0.1)) + 6.0).abs() < 0.5);
    for f in [0.13, 0.2, 0.3, 0.45] {
        assert!(
            db(response(&taps, f)) < -65.0,
            "f={f} {}",
            db(response(&taps, f))
        );
    }
    let b = lowpass_taps_with(0.1, 0.05, Window::Blackman);
    assert!(db(response(&b, 0.02)).abs() < 0.1);
    assert!(db(response(&b, 0.2)) < -60.0);
}

#[test]
fn bandpass_response() {
    let t = bandpass_taps(0.1, 0.2, 0.02);
    assert!(db(response(&t, 0.15)).abs() < 0.2);
    assert!(db(response(&t, 0.02)) < -60.0);
    assert!(db(response(&t, 0.3)) < -60.0);
}

#[test]
fn bad_design_input() {
    assert!(!lowpass_taps(f32::NAN, f32::NAN).is_empty());
    assert!(lowpass_taps(0.1, 0.0).len() <= MAX_TAPS);
    assert!(lowpass_taps(-1.0, 9.0).iter().all(|t| t.is_finite()));
}

#[test]
fn complex_bandpass_one_sided() {
    let taps = complex_bandpass_taps(0.02, 0.1, 0.02);
    let mut f = ComplexTapFir::new(taps);
    let mut tone = |fr: f32| -> f32 {
        let mut p = 0.0;
        let n = 4000;
        for i in 0..n {
            let ph = 2.0 * std::f32::consts::PI * fr * i as f32;
            let y = f.process_sample(Complex32::new(ph.cos(), ph.sin()));
            if i > 1000 {
                p += y.norm_sqr();
            }
        }
        p / (n - 1001) as f32
    };
    assert!((tone(0.06) - 1.0).abs() < 0.02);
    assert!(tone(-0.06) < 1e-5);
}

#[test]
fn fir_streaming_and_nan() {
    let taps = lowpass_taps(0.2, 0.1);
    let x: Vec<f32> = (0..1000)
        .map(|i| ((i * 7919) % 101) as f32 / 50.0 - 1.0)
        .collect();
    let mut a = RealFir::new(taps.clone());
    let mut whole = Vec::new();
    a.process(&x, &mut whole);
    let mut b = RealFir::new(taps);
    let mut parts = Vec::new();
    let mut tmp = Vec::new();
    for c in x.chunks(37) {
        b.process(c, &mut tmp);
        parts.extend_from_slice(&tmp);
    }
    assert_eq!(whole, parts);
    let mut nan = vec![f32::NAN, f32::INFINITY, 1.0, 0.5];
    b.process_in_place(&mut nan);
    assert!(nan.iter().all(|v| v.is_finite()));
    b.process(&[], &mut tmp);
    assert!(tmp.is_empty());
}

#[test]
fn decimator() {
    let mut d = FirDecimator::<Complex32>::new(10, 0.8);
    let x: Vec<Complex32> = (0..10_000)
        .map(|i| {
            let ph = 2.0 * std::f32::consts::PI * 0.01 * i as f32;
            Complex32::new(ph.cos(), ph.sin())
        })
        .collect();
    let mut out = Vec::new();
    let mut all = Vec::new();
    for c in x.chunks(333) {
        d.process(c, &mut out);
        all.extend_from_slice(&out);
    }
    assert_eq!(all.len(), 1000);
    // Tone at 0.1 of the output rate keeps unit amplitude.
    for y in &all[100..] {
        assert!((y.norm() - 1.0).abs() < 0.01);
    }
}
