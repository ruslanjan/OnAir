// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test harness: a generator, white noise at a stated SNR, the receiver, in blocks of a given size.

use crate::util::{Rng, noise_power};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

/// Runs `seconds` of the generator through the receiver with noise of power `noise` per sample (0: none); returns the decodes.
pub fn run(
    g: &mut dyn Generator,
    rx: &mut dyn Receiver,
    rate: f64,
    seconds: f64,
    noise: f64,
    block: usize,
    seed: u64,
) -> Vec<Decode> {
    let mut rng = Rng::new(seed);
    let total = (seconds * rate) as usize;
    let mut buf = vec![Complex32::default(); block.max(1)];
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        rng.add_noise(&mut buf[..n], noise);
        out.clear();
        rx.process(&buf[..n], &mut out);
        decodes.append(&mut out.decodes);
        done += n;
    }
    decodes
}

/// Noise power per sample for `snr_db` in `band_hz` with signal power `sig`.
pub fn noise(sig: f64, snr_db: f64, rate: f64, band_hz: f64) -> f64 {
    noise_power(sig, snr_db, rate, band_hz)
}

/// Feeds empty, NaN, huge, random and constant input: no panic.
pub fn junk(rx: &mut dyn Receiver) {
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut v = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
    v[10] = Complex32::new(1e30, -1e30);
    rx.process(&v, &mut out);
    let mut rng = Rng::new(5);
    let r: Vec<Complex32> = (0..200_000)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    rx.process(&r, &mut out);
    let bits: Vec<Complex32> = (0..200_000)
        .map(|_| {
            if rng.next_u64() & 1 == 0 {
                Complex32::new(1.0, 0.0)
            } else {
                Complex32::new(0.0, 1.0)
            }
        })
        .collect();
    rx.process(&bits, &mut out);
    rx.process(&vec![Complex32::new(1.0, 0.0); 50_000], &mut out);
    let _ = rx.status();
    let _ = rx.params();
    let _ = rx.set_param("no-such-key", "x");
    rx.reset();
}

pub fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
}
