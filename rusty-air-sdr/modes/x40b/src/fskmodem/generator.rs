// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: modem bursts.

use super::*;

/// A burst: lead silence, idle mark, bytes (start, 8 data LSB first, stop bits), idle mark, tail. `dial`: tuning error Hz;
/// `lower`: the lower sideband; `ppm`: clock error; `gap`: extra idle bits; `baud_scale`: baud multiplier.
pub fn modem_burst(
    mark: f64,
    space: f64,
    baud: f64,
    bytes: &[u8],
    fs: f64,
    lead: f64,
    tail: f64,
    idle: f64,
    dial: f64,
    lower: bool,
    ppm: f64,
    stops: usize,
    gap: usize,
) -> Vec<C32> {
    let mut bits = Vec::new();
    for &b in bytes {
        bits.push(0u8);
        for k in 0..8 {
            bits.push((b >> k) & 1);
        }
        bits.extend(std::iter::repeat_n(1, stops + gap));
    }
    let t = fs / baud * (1.0 + ppm * 1e-6);
    let (lead, idle, tail) = (
        (lead * fs) as usize,
        (idle * fs) as usize,
        (tail * fs) as usize,
    );
    let body = (bits.len() as f64 * t) as usize + 2;
    let mut x = vec![C32::default(); lead + idle + body + idle + tail];
    let mut ph = 0f64;
    let sg = if lower { -1.0 } else { 1.0 };
    for i in lead..lead + idle + body + idle {
        let pos = i as f64 - (lead + idle) as f64;
        let bit = if pos >= 0.0 {
            bits.get((pos / t) as usize).copied().unwrap_or(1)
        } else {
            1
        };
        let f = sg * (if bit == 1 { mark } else { space } + dial);
        ph = (ph + 2.0 * PI * f / fs) % (2.0 * PI);
        x[i] = C32::new((0.5 * ph.cos()) as f32, (0.5 * ph.sin()) as f32);
    }
    x
}

/// Noise sigma per quadrature for a tone of amplitude 0.5 at `snr` dB over the noise in 3 kHz.
pub fn sigma_for(snr: f64, fs: f64) -> f64 {
    (10f64.powf(-snr / 10.0) * fs / 3000.0 * 0.25 / 2.0).sqrt()
}

pub fn generator() -> Box<dyn Generator> {
    let s = STANDARDS[1];
    let x = modem_burst(
        s.1,
        s.2,
        s.3,
        b"CHU RustyAirSDR test 0123456789",
        RATE,
        0.8,
        0.8,
        0.3,
        0.0,
        false,
        0.0,
        2,
        0,
    );
    Box::new(LoopGen::new(ID, x, sigma_for(25.0, RATE), 1))
}
