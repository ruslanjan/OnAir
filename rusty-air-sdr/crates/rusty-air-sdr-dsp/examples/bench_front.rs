// SPDX-License-Identifier: GPL-3.0-or-later
//! Benchmark of the full-rate sample path of the engine: the old chain of
//! passes and the fused one, on the same blocks.
//!
//! Run: `cargo run --release -p rusty-air-sdr-dsp --example bench_front`
//!
//! Each case processes blocks of 10 ms at 2.4 MS/s. The result is the
//! best of some runs, in nanoseconds for each input sample and as the part
//! of one CPU core that real time needs.

use rusty_air_sdr_dsp::{Channelizer, Complex32, Mixer, Resampler, Spectrum, condition};
use std::hint::black_box;
use std::time::Instant;

const RATE: f64 = 2_400_000.0;
const BLOCK: usize = 24_000;
const BLOCKS: usize = 100; // one second of signal
const RUNS: usize = 7;

/// The old peak pass (`worker/step.rs` before the change).
fn old_peak(block: &[Complex32]) -> f32 {
    block
        .iter()
        .flat_map(|s| [s.re.abs(), s.im.abs()])
        .filter(|v| v.is_finite())
        .fold(0.0, f32::max)
}

/// The old DC pass (`worker/step.rs` before the change).
fn old_remove_dc(block: &mut [Complex32], dc: &mut Complex32) {
    const K: f32 = 1.0 / 32768.0;
    for s in block {
        if s.re.is_finite() && s.im.is_finite() {
            *dc += (*s - *dc) * K;
        }
        *s -= *dc;
    }
}

/// One second of noise with a DC offset and a carrier at +300 kHz.
fn signal() -> Vec<Complex32> {
    let mut seed = 0x2545_f491_4f6c_dd1du64;
    let mut rnd = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 40) as f32 / (1u64 << 24) as f32 - 0.5
    };
    (0..BLOCK * BLOCKS)
        .map(|i| {
            let ph = std::f64::consts::TAU * 300_000.0 * i as f64 / RATE;
            Complex32::new(
                0.02 + 0.2 * rnd() + 0.3 * ph.cos() as f32,
                -0.01 + 0.2 * rnd() + 0.3 * ph.sin() as f32,
            )
        })
        .collect()
}

/// Best time of `f` over the whole signal, in ns for each input sample.
fn time(sig: &[Complex32], mut f: impl FnMut(&mut [Complex32])) -> f64 {
    let mut work = vec![Complex32::default(); BLOCK];
    let mut best = f64::INFINITY;
    for _ in 0..RUNS {
        let t = Instant::now();
        for b in sig.chunks(BLOCK) {
            work[..b.len()].copy_from_slice(b);
            f(&mut work[..b.len()]);
        }
        best = best.min(t.elapsed().as_secs_f64());
    }
    best * 1e9 / sig.len() as f64
}

fn report(name: &str, ns: f64) {
    println!(
        "{name:<44} {ns:7.2} ns/sample  {:5.1} % of a core",
        ns * RATE / 1e7
    );
}

fn main() {
    let sig = signal();
    println!("blocks of {BLOCK} samples at {RATE} S/s; best of {RUNS} runs\n");

    report(
        "copy of the block only (overhead)",
        time(&sig, |b| {
            black_box(b);
        }),
    );

    let mut dc = Complex32::default();
    let old = time(&sig, |b| {
        black_box(old_peak(b));
        old_remove_dc(b, &mut dc);
    });
    report("old: peak pass + DC pass", old);
    let mut dc = Complex32::default();
    let new = time(&sig, |b| {
        black_box(condition(b, Some(&mut dc)));
    });
    report("new: condition (one pass)", new);

    let mut sp = Spectrum::new(8192, RATE, 25.0);
    report(
        "spectrum push, 8192 bins, 25 frames/s",
        time(&sig, |b| {
            sp.push(b);
            black_box(sp.take());
        }),
    );

    for out_rate in [48_000.0, 240_000.0, 1_200_000.0] {
        println!();
        let mut mixer = Mixer::new(RATE, -300_000.0);
        let mut rs: Resampler = Resampler::new(RATE, out_rate);
        let (mut mixed, mut out) = (Vec::new(), Vec::new());
        let old = time(&sig, |b| {
            mixer.process(b, &mut mixed);
            rs.process(&mixed, &mut out);
            black_box(&out);
        });
        report(&format!("old: mixer + resampler to {out_rate}"), old);
        let mut ch = Channelizer::new(RATE, out_rate, -300_000.0);
        let new = time(&sig, |b| {
            ch.process(b, &mut out);
            black_box(&out);
        });
        report(&format!("new: channelizer to {out_rate}"), new);
        println!("  ratio old / new: {:.2}", old / new);
    }

    println!();
    for out_rate in [48_000.0, 240_000.0] {
        let mut dc = Complex32::default();
        let mut sp = Spectrum::new(8192, RATE, 25.0);
        let mut mixer = Mixer::new(RATE, -300_000.0);
        let mut rs: Resampler = Resampler::new(RATE, out_rate);
        let (mut mixed, mut out) = (Vec::new(), Vec::new());
        let old = time(&sig, |b| {
            black_box(old_peak(b));
            old_remove_dc(b, &mut dc);
            sp.push(b);
            black_box(sp.take());
            mixer.process(b, &mut mixed);
            rs.process(&mixed, &mut out);
            black_box(&out);
        });
        report(&format!("old: whole path to {out_rate}"), old);
        let mut dc = Complex32::default();
        let mut sp = Spectrum::new(8192, RATE, 25.0);
        let mut ch = Channelizer::new(RATE, out_rate, -300_000.0);
        let new = time(&sig, |b| {
            black_box(condition(b, Some(&mut dc)));
            sp.push(b);
            black_box(sp.take());
            ch.process(b, &mut out);
            black_box(&out);
        });
        report(&format!("new: whole path to {out_rate}"), new);
        println!("  ratio old / new: {:.2}", old / new);
    }
}
