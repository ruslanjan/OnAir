// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::Rng;

/// Adds white noise so that the SNR in `bw_hz` is `snr_db` for a real signal of mean power `sig_power`
/// (the C++ `addNoiseSnr`).
pub fn add_noise_snr(x: &mut [f32], fs: f64, snr_db: f64, bw_hz: f64, seed: u32, sig_power: f64) {
    let mut r = Rng::new(seed);
    let sg = (sig_power / 10f64.powf(snr_db / 10.0) * (fs / 2.0) / bw_hz).sqrt();
    for v in x.iter_mut() {
        *v = (f64::from(*v) + sg * r.gauss()) as f32;
    }
}

pub fn noise_only(n: usize, sigma: f64, seed: u32) -> Vec<f32> {
    let mut r = Rng::new(seed);
    (0..n).map(|_| (sigma * r.gauss()) as f32).collect()
}
