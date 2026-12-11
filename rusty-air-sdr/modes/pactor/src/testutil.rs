// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Test harness: a generator into a receiver in blocks, and abuse input.

use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};
use rusty_air_sdr_mode_hfutil::common::Rng;

pub struct Run {
    pub text: String,
    pub decodes: Vec<Decode>,
}

#[allow(dead_code)]
pub fn run(g: &mut dyn Generator, rx: &mut dyn Receiver, samples: usize, block: usize) -> Run {
    let mut r = Run {
        text: String::new(),
        decodes: Vec::new(),
    };
    let mut buf = vec![Complex32::default(); block.max(1)];
    let mut done = 0;
    let mut out = RxOutput::default();
    while done < samples {
        let n = block.max(1).min(samples - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        for t in &out.text {
            if t.channel == "rx" {
                r.text.push_str(&t.text);
            }
        }
        r.decodes.append(&mut out.decodes);
        done += n;
    }
    r
}

/// Generator samples in one vector.
pub fn samples(g: &mut dyn Generator, n: usize) -> Vec<Complex32> {
    let mut v = vec![Complex32::default(); n];
    g.generate(&mut v);
    v
}

/// Feeds `x` in blocks of `block`; returns the decodes.
pub fn feed(rx: &mut dyn Receiver, x: &[Complex32], block: usize) -> Run {
    let mut r = Run {
        text: String::new(),
        decodes: Vec::new(),
    };
    let mut out = RxOutput::default();
    for c in x.chunks(block.max(1)) {
        out.clear();
        rx.process(c, &mut out);
        for t in &out.text {
            if t.channel == "rx" {
                r.text.push_str(&t.text);
            }
        }
        r.decodes.append(&mut out.decodes);
    }
    r
}

/// Summaries of decodes.
pub fn lines(d: &[Decode]) -> Vec<String> {
    d.iter().map(|d| d.summary.clone()).collect()
}

/// Noise, NaN, empty and huge input do not panic.
pub fn abuse(rx: &mut dyn Receiver, rate: f64) {
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut rng = Rng::new(9);
    let noise: Vec<Complex32> = (0..(rate * 3.0) as usize)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    rx.process(&noise, &mut out);
    rx.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 5000],
        &mut out,
    );
    rx.process(&vec![Complex32::new(1e30, -1e30); 5000], &mut out);
    rx.process(&vec![Complex32::new(1.0, 0.0); 30_000], &mut out);
    for _ in 0..200 {
        rx.process(&noise[..1], &mut out);
    }
    let _ = rx.status();
    rx.reset();
    rx.process(&noise[..1000], &mut out);
    let _ = rx.status();
}
