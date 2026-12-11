// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// * Scanner: averaged spectra (about 60 Hz bins); the 2 s carrier that opens every message is a line over the noise.
// * Slot (up to 6): one message, mixed to 0 Hz and CIC-decimated to 9.6 kHz. The carrier frequency from the carrier (lag
//   products on a 16-sample average), a root raised cosine matched filter, the preamble and marker found by correlation in six
//   pieces (phase, frequency, level, timing), then offset QPSK with a carrier loop and a Gardner timing loop, soft Viterbi, the
//   Reed-Solomon frames and the CRC. A message is output only with every frame decoded and the CRC good.

use super::*;

pub(super) fn interp(y: &[Complex32], x: f64) -> Complex32 {
    let i = x.floor() as i64;
    let f = (x - i as f64) as f32;
    if i < 1 || i + 2 >= y.len() as i64 {
        return Complex32::default();
    }
    let i = i as usize;
    let (p0, p1, p2, p3) = (y[i - 1], y[i], y[i + 1], y[i + 2]);
    p1 + (p2 - p0 + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3 + ((p1 - p2) * 3.0 + p3 - p0) * f) * f)
        * (0.5 * f)
}

pub(super) fn pack_bits(bits: &[u8], nbytes: usize) -> Vec<u8> {
    (0..nbytes.min(bits.len() / 8))
        .map(|i| {
            bits[i * 8..i * 8 + 8]
                .iter()
                .fold(0u8, |v, &b| v << 1 | (b & 1))
        })
        .collect()
}
