// SPDX-License-Identifier: GPL-3.0-or-later
use super::*;
use crate::Mixer;

fn noise(n: usize) -> Vec<Complex32> {
    let mut seed = 0x9e37_79b9_7f4a_7c15u64;
    let mut rnd = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 40) as f32 / (1u64 << 24) as f32 - 0.5
    };
    (0..n).map(|_| Complex32::new(rnd(), rnd())).collect()
}

/// The old chain: mixer, then resampler.
fn reference(x: &[Complex32], fs: f64, out: f64, shifts: &[f64]) -> Vec<Complex32> {
    let mut m = Mixer::new(fs, shifts[0]);
    let mut r: Resampler = Resampler::new(fs, out);
    let (mut a, mut b, mut all) = (Vec::new(), Vec::new(), Vec::new());
    let part = x.len() / shifts.len();
    for (c, &s) in x.chunks(part).zip(shifts) {
        m.set_shift(s);
        m.process(c, &mut a);
        r.process(&a, &mut b);
        all.extend_from_slice(&b);
    }
    all
}

fn channel(x: &[Complex32], fs: f64, out: f64, shifts: &[f64], chunk: usize) -> Vec<Complex32> {
    let mut ch = Channelizer::new(fs, out, shifts[0]);
    let (mut b, mut all) = (Vec::new(), Vec::new());
    let part = x.len() / shifts.len();
    for (c, &s) in x.chunks(part).zip(shifts) {
        ch.set_shift(s);
        for c in c.chunks(chunk) {
            ch.process(c, &mut b);
            all.extend_from_slice(&b);
        }
    }
    all
}

fn same(a: &[Complex32], b: &[Complex32]) {
    assert_eq!(a.len(), b.len());
    assert!(!a.is_empty());
    let worst = a
        .iter()
        .zip(b)
        .map(|(p, q)| (p - q).norm())
        .fold(0.0, f32::max);
    assert!(worst < 2e-4, "worst difference {worst}");
}

#[test]
fn same_output_as_mixer_and_resampler() {
    let x = noise(240_000);
    // two integer stages; one stage and a fractional one; fractional only;
    // no rate change
    for (fs, out) in [
        (2.4e6, 48e3),
        (2.4e6, 1.0e6),
        (2.4e6, 2.0e6),
        (2.4e6, 2.4e6),
    ] {
        for shift in [-300_000.0, 0.0, 123_456.7] {
            let want = reference(&x, fs, out, &[shift]);
            for chunk in [24_000, 7, 1001] {
                same(&channel(&x, fs, out, &[shift], chunk), &want);
            }
        }
    }
}

#[test]
fn shift_change_keeps_the_phase() {
    let x = noise(240_000);
    let shifts = [-300_000.0, 12_500.0, 0.0, 700_000.0];
    let want = reference(&x, 2.4e6, 48e3, &shifts);
    same(&channel(&x, 2.4e6, 48e3, &shifts, 999), &want);
    let want = reference(&x, 2.4e6, 2.4e6, &shifts);
    same(&channel(&x, 2.4e6, 2.4e6, &shifts, 999), &want);
}

#[test]
fn tone_moves_to_the_centre() {
    let fs = 2.4e6;
    let x: Vec<Complex32> = (0..240_000)
        .map(|i| cis32(TAU * 300_000.0 * i as f64 / fs))
        .collect();
    let y = channel(&x, fs, 48e3, &[-300_000.0], 24_000);
    assert_eq!(y.len(), 4800);
    for v in &y[200..] {
        assert!((v.norm() - 1.0).abs() < 1e-3, "{v}");
        assert!((v - y[200]).norm() < 1e-3, "{v}");
    }
}

#[test]
fn bad_input_and_bad_settings_do_no_harm() {
    let mut ch = Channelizer::new(2.4e6, 48e3, -1000.0);
    let mut x = noise(48_000);
    x[100] = Complex32::new(f32::NAN, 0.0);
    x[30_000] = Complex32::new(f32::INFINITY, f32::NEG_INFINITY);
    let mut out = Vec::new();
    ch.process(&x, &mut out);
    assert_eq!(out.len(), 960);
    assert!(out.iter().all(|v| v.re.is_finite() && v.im.is_finite()));
    // the bad samples left the history: the next block is normal
    ch.process(&noise(48_000), &mut out);
    assert!(out.iter().any(|v| v.norm() > 0.0));
    ch.process(&[], &mut out);
    assert!(out.is_empty());
    ch.set_shift(f64::NAN);
    assert_eq!(ch.shift(), 0.0);
    ch.reset();
    let mut odd = Channelizer::new(f64::NAN, -1.0, f64::INFINITY);
    odd.process(&x[..10], &mut out);
    assert_eq!(out.len(), 10);
}
