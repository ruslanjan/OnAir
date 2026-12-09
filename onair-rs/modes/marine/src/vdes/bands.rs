// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// VDES (ITU-R M.2092): ASM messages on channels 2027 / 2028 (161.950 / 162.000 MHz, GMSK 9.6 kbit/s with the AIS
// framing, CRC checked) decoded, AIS-like ones with their position; VDE-TER bursts on the 100 kHz channels of
// 157.2 and 161.8 MHz detected with bandwidth (25 / 50 / 100 kHz from the 25 kHz sub-channels they occupy), level,
// carrier offset and modulation class (pi/4-QPSK, 8PSK or 16QAM from the symbol statistics); VDE-TER content is
// not decoded. Port of core/src/vdes (vdes_rx.cpp, vdes_gen.cpp); the ASM physical layer is the AIS one (gmsk.rs).
//
// Input: 480 kHz complex centred on the tuned frequency (161.9 MHz by default: the ASM channels at +50 and +100
// kHz, the 161.8 MHz VDE-TER channel at -100 kHz). Channels outside the span are skipped.

use super::*;

/// A VDE-TER burst.
#[derive(Debug, Clone, PartialEq)]
pub struct VdeBurst {
    pub band: usize,
    pub time: f64,
    pub bw_khz: u32,
    pub centre_mhz: f64,
    pub cfo_hz: f64,
    pub rssi_db: f64,
    pub snr_db: f64,
    pub dur_ms: f64,
    /// Index into [`MOD_NAMES`].
    pub modulation: usize,
    pub cv: f64,
    pub psi: f64,
    pub n_sym: usize,
}

pub(super) struct Band {
    pub(super) on: bool,
    pub(super) mix: Mixer,
    pub(super) dec: FirDecimator<Complex32>,
    pub(super) buf: Vec<Complex32>,
    pub(super) ring: Vec<Complex32>,
    pub(super) total: u64,
    pub(super) pend: VecDeque<Complex32>,
    pub(super) frame: u64,
    pub(super) warm: [f64; 4],
    pub(super) warm_n: usize,
    pub(super) nf: [f64; 4],
    pub(super) nf_known: bool,
    pub(super) level: f64,
    pub(super) sub_on: [bool; 4],
    pub(super) burst: bool,
    pub(super) b0: u64,
    pub(super) quiet: i32,
    pub(super) frames: i32,
    pub(super) n_acc: i32,
    pub(super) sum_p: [f64; 4],
    pub(super) sum_n: [f64; 4],
    pub(super) act: [i32; 4],
    pub(super) bacc: Vec<f64>,
}

impl Band {
    pub(super) fn new() -> Band {
        Band {
            on: false,
            mix: Mixer::new(RATE, 0.0),
            dec: FirDecimator::new(2, 0.8),
            buf: Vec::new(),
            ring: vec![Complex32::default(); VRING],
            total: 0,
            pend: VecDeque::new(),
            frame: 0,
            warm: [0.0; 4],
            warm_n: 0,
            nf: [0.0; 4],
            nf_known: false,
            level: 0.0,
            sub_on: [false; 4],
            burst: false,
            b0: 0,
            quiet: 0,
            frames: 0,
            n_acc: 0,
            sum_p: [0.0; 4],
            sum_n: [0.0; 4],
            act: [0; 4],
            bacc: vec![0.0; NF],
        }
    }
}

pub(super) fn sub_of_bin(k: usize) -> Option<usize> {
    let f = if k < NF / 2 {
        k as f64
    } else {
        k as f64 - NF as f64
    } * DF;
    if !(-50_000.0..50_000.0).contains(&f) {
        return None;
    }
    Some(((f + 50_000.0) / 25_000.0).floor() as usize)
}

pub(super) fn rrc(t: f64, b: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - b + 4.0 * b / PI;
    }
    if (t.abs() - 1.0 / (4.0 * b)).abs() < 1e-6 {
        return b / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * b)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * b)).cos());
    }
    ((PI * t * (1.0 - b)).sin() + 4.0 * b * t * (PI * t * (1.0 + b)).cos())
        / (PI * t * (1.0 - 16.0 * b * b * t * t))
}

pub(super) fn rrc_taps(sps: f64, beta: f64) -> Vec<f32> {
    let half = (6.0 * sps).round() as i64;
    let h: Vec<f64> = (-half..=half).map(|i| rrc(i as f64 / sps, beta)).collect();
    let e = h.iter().map(|v| v * v).sum::<f64>().sqrt();
    h.iter().map(|v| (v / e) as f32).collect()
}

/// The modulation class of a burst from its symbols: `cv` the spread of the magnitudes (16QAM), `psi` the mean of
/// cos(4 x the phase step) (-1 for pi/4-QPSK, about 0 for 8PSK).
pub fn classify_symbols(s: &[Complex32]) -> (usize, f64, f64) {
    if s.len() < 24 {
        return (0, 0.0, 0.0);
    }
    let mean = s.iter().map(|v| f64::from(v.norm())).sum::<f64>() / s.len() as f64;
    if !(mean > 0.0) {
        return (0, 0.0, 0.0);
    }
    let var = s
        .iter()
        .map(|v| (f64::from(v.norm()) / mean - 1.0).powi(2))
        .sum::<f64>();
    let cv = (var / s.len() as f64).sqrt();
    let mut psi = 0.0;
    for k in 1..s.len() {
        let d = s[k] * s[k - 1].conj();
        psi += (4.0 * f64::from(d.im).atan2(f64::from(d.re))).cos();
    }
    psi /= (s.len() - 1) as f64;
    let m = if cv > 0.18 {
        3
    } else if psi < -0.55 {
        1
    } else if psi.abs() < 0.45 {
        2
    } else {
        0
    };
    (m, cv, psi)
}
