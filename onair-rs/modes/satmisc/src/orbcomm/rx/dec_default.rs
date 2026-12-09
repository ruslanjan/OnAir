// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A spectrum of the input (Hann, about 60 Hz bins, averaged, smoothed over 5 kHz) finds the downlinks: peaks 4 dB over
// the median floor, narrower than 15 kHz (the APT weather satellites nearby are wider), inside 137.15 - 137.85 MHz when
// the tuned frequency is known. Each downlink gets a decoder: mixed to 0 Hz, filtered and decimated in two steps to
// about 50 kHz, the carrier from the square of the signal (SDPSK is a BPSK at +-1200 Hz: the square holds two lines
// 4800 Hz apart), then a fine mixer steered by a frequency locked loop on the differential phase, AGC, the RRC matched
// filter, a symbol clock with interpolation, differential detection, the sync word search in both polarities, 12-byte
// packets with their Fletcher checksum, 600-byte frames. A decoder without frames for some seconds lets its downlink go.

use super::*;

pub(super) fn ieee_rem(x: f64, y: f64) -> f64 {
    x - (x / y).round() * y
}

/// Windowed sinc (Blackman), cutoff as a fraction of the rate, unit gain at 0 Hz.
pub(super) fn lowpass(n: usize, cut: f64) -> Vec<f32> {
    let m = (n - 1) / 2;
    let mut h: Vec<f64> = (0..n)
        .map(|i| {
            let k = i as f64 - m as f64;
            let sinc = if k == 0.0 {
                2.0 * cut
            } else {
                (2.0 * PI * cut * k).sin() / (PI * k)
            };
            let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (n - 1) as f64).cos()
                + 0.08 * (4.0 * PI * i as f64 / (n - 1) as f64).cos();
            sinc * w
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= s);
    h.into_iter().map(|v| v as f32).collect()
}

impl Fir {
    pub(super) fn new(h: &[f32], d: usize) -> Fir {
        let n = h.len().max(1);
        Fir {
            h: h.to_vec(),
            buf: vec![Complex32::new(0.0, 0.0); 2 * n],
            pos: 0,
            d: d.max(1),
            ph: 0,
        }
    }
    pub(super) fn push(&mut self, x: Complex32) -> Option<Complex32> {
        let n = self.h.len();
        if n == 0 {
            return Some(x);
        }
        self.buf[self.pos] = x;
        self.buf[self.pos + n] = x;
        self.pos = if self.pos + 1 == n { 0 } else { self.pos + 1 };
        self.ph += 1;
        if self.ph < self.d {
            return None;
        }
        self.ph = 0;
        let b = &self.buf[self.pos..self.pos + n];
        let (mut re, mut im) = (0f32, 0f32);
        for (v, &h) in b.iter().zip(&self.h) {
            re += v.re * h;
            im += v.im * h;
        }
        Some(Complex32::new(re, im))
    }
}

impl Default for Dec {
    fn default() -> Self {
        Dec {
            state: DecState::Free,
            fc: 0.0,
            rot_a: Complex64::new(1.0, 0.0),
            step_a: Complex64::new(1.0, 0.0),
            rot_n: 0,
            fa: None,
            fb: Fir::default(),
            rrc: Fir::default(),
            fd: 0.0,
            ph_b: 0.0,
            acq: Vec::new(),
            attempts: 0,
            tried: Vec::new(),
            pw: 1e-6,
            sym_pw: 1.0,
            hist: [Complex32::new(0.0, 0.0); HIST],
            n_s: 0,
            t_next: 0.0,
            sps_adj: 0.0,
            sps_avg: 0.0,
            y_prev: Complex32::new(0.0, 0.0),
            have_prev: false,
            th_avg: 0.0,
            var: 1.0,
            win: VecDeque::new(),
            locked: false,
            pol: 0,
            pkt_idx: 0,
            bit_count: 0,
            missed: 0,
            bits: [0; 96],
            sat: -1,
            start_track: 0.0,
            last_good: 0.0,
            frames: 0,
            pkt_ok: 0,
            pkt_bad: 0,
            sync_lost: 0,
            level_db: -120.0,
        }
    }
}

impl Default for OrbcommRx {
    fn default() -> Self {
        Self::new(1e6)
    }
}
