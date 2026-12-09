// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn europe() -> Vec<f64> {
    vec![
        136.725e6, 136.775e6, 136.825e6, 136.875e6, 136.900e6, 136.975e6,
    ]
}

pub(super) fn wrap_pi(a: f64) -> f64 {
    (a + PI).rem_euclid(2.0 * PI) - PI
}

impl Chan {
    pub(super) fn new(freq: f64, off: f64, in_band: bool) -> Chan {
        let taps = lowpass_taps_with(
            (24e3 / RATE) as f32,
            (40e3 / RATE) as f32,
            Window::Kaiser { atten_db: 60.0 },
        );
        Chan {
            freq,
            in_band,
            chz: Channelizer::new(RATE, FS1, off, Some(taps)),
            buf: Vec::new(),
            hist: [Complex32::default(); 2 * FIR_LEN],
            hpos: 0,
            dec: 0,
            n_out: 0,
            line: Vec::new(),
            line_base: 0,
            ch_pwr: 0.0,
            floor: 0.0,
            floor_n: 0,
            d8: [Complex32::default(); OSR],
            d8pos: 0,
            z1: Complex32::default(),
            z2: Complex32::default(),
            zr: [Complex32::default(); SYNC_SAMPLES],
            zr_pos: 0,
            z_sum: Complex32::default(),
            z_recalc: 0,
            pending: VecDeque::new(),
            cool: 0,
            lock_left: 0,
            best_err: 99,
            best_n: 0,
            lock_pwr: 0.0,
            bursts: 0,
            good: 0,
            bad: 0,
            level_db: -120.0,
            last_heard: -1e9,
        }
    }
}

impl Default for Vdl4Rx {
    fn default() -> Self {
        Self::new()
    }
}
