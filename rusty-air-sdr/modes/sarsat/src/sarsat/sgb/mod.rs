// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! COSPAS-SARSAT second-generation beacons (SGB, C/S T.018 Issue 1 Rev 4): message layer, spreading codes, the burst
//! demodulator and the burst detector. Port of `core/src/sarsat/sgb_proto.cpp`, `sgb_rx.cpp` and `sgb_gen.cpp`.
//!
//! 250 bit message = 202 information bits + 48 bit BCH(250,202) (up to 6 errors), bits numbered from 1. Odd bits go through the I
//! channel, even bits through the Q channel; each channel bit is 256 chips of a PRN sequence (inverted for a 1), 38 400 chips/s,
//! O-QPSK (Q half a chip later). The preamble is 25 channel bits of 0 on both channels. The rotating field (bits 155-202) is only
//! identified (bits 155-158).

use super::proto::{Beacon, country_of_mid};
use crate::util::{FftBox, bits_hex};
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;
use std::sync::LazyLock;

mod correct;
mod demod_burst;

pub use correct::*;
pub use demod_burst::*;

pub const INFO_BITS: usize = 202;
pub const MSG_BITS: usize = 250;
pub const CHIPS: usize = 38_400;
pub const CHIP_RATE: f64 = 38_400.0;
/// The rate the detector and the demodulator work at: 4 samples a chip.
pub const FS: f64 = 153_600.0;
/// 406.050 MHz relative to the 406.028 MHz dial.
pub const OFFSET_HZ: f64 = 22_000.0;

const SPS: usize = 4;
const PRE_SAMPLES: usize = 6400 * SPS;
const BURST_SAMPLES: usize = CHIPS * SPS;
const SYMS: usize = 150;
const CHIPS_PER_SYM: usize = 256;

type Cd = num_complex::Complex<f64>;

struct Gf {
    ex: [u16; 512],
    lg: [u16; 256],
}
static GF: LazyLock<Gf> = LazyLock::new(|| {
    let mut g = Gf {
        ex: [0; 512],
        lg: [0; 256],
    };
    let mut x = 1u16;
    for i in 0..255 {
        g.ex[i] = x;
        g.lg[x as usize] = i as u16;
        x <<= 1;
        if x & 0x100 != 0 {
            x ^= 0x11D;
        }
    }
    for i in 255..512 {
        g.ex[i] = g.ex[i - 255];
    }
    g
});

/// A test beacon.
#[derive(Clone, Debug)]
pub struct SgbSpec {
    pub tac: i32,
    pub serial: i32,
    pub mid: i32,
    pub homing: bool,
    pub rls: bool,
    pub test: bool,
    pub has_pos: bool,
    pub lat: f64,
    pub lon: f64,
    pub vessel_type: i32,
    pub vessel_id: u64,
    /// 0 ELT, 1 EPIRB, 2 PLB, 3 ELT(DT).
    pub beacon_type: i32,
    pub cancel: bool,
    pub rot_id: i32,
    pub rot_data: u64,
}

struct Prn {
    i: Vec<f64>,
    q: Vec<f64>,
    pre: Vec<Cd>,
}

static PRNS: LazyLock<[Prn; 2]> = LazyLock::new(|| {
    let mk = |st: bool| {
        let i: Vec<f64> = prn(false, st)
            .iter()
            .map(|&c| 1.0 - 2.0 * c as f64)
            .collect();
        let q: Vec<f64> = prn(true, st)
            .iter()
            .map(|&c| 1.0 - 2.0 * c as f64)
            .collect();
        // the preamble waveform at 4 samples per chip: I chips, Q chips half a chip (2 samples) later
        let pre = (0..PRE_SAMPLES)
            .map(|n| Cd::new(i[n / SPS], if n >= 2 { q[(n - 2) / SPS] } else { 0.0 }))
            .collect();
        Prn { i, q, pre }
    };
    [mk(false), mk(true)]
});

/// A decoded burst.
#[derive(Clone, Debug)]
pub struct SgbHit {
    pub b: Beacon,
    pub cfo_hz: f64,
    /// Of the despread channel bits (symbol energy over noise).
    pub snr_db: f32,
}

const RING: usize = 262_144;
const STEP: u64 = 76_800;

/// The burst finder: a differential matched filter on the known preamble (insensitive to the carrier offset), done with FFTs over
/// a ring of 1.7 s, every 0.5 s.
pub struct SgbDetector {
    ring: Vec<Complex32>,
    total: u64,
    last_check: u64,
    fft: Option<FftBox>,
    templ: Vec<Vec<Complex32>>,
    hits: Vec<SgbHit>,
    done: Vec<f64>,
    pub candidates: u64,
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod sweep {
    use super::*;
    /// `cargo test --release -p rusty-air-sdr-mode-sarsat -- --ignored sgb_sweep --nocapture`
    #[test]
    #[ignore]
    fn sgb_sweep() {
        for snr in [0.0f64, 2.0, 4.0, 6.0] {
            let mut ok = 0;
            let mut det = 0;
            for seed in 1..=4u64 {
                let s = &test_beacons()[1];
                let mut x = vec![Complex32::default(); 2000];
                x.extend(burst_samples(&encode(s), FS, 0.0, false, 0.0));
                x.extend(vec![Complex32::default(); 300_000]);
                let sig_rel = (FS / (2.0 * 2400.0 * 10f64.powf(snr / 10.0))).sqrt();
                let mut r = crate::util::Rng::new(seed);
                r.add_noise(&mut x, sig_rel as f32);
                if demod_burst(&x, 2000, 0.0).is_some() {
                    ok += 1;
                }
                let mut d = SgbDetector::new();
                for &v in &x {
                    d.push(v);
                }
                det += d.take().len();
            }
            println!("{snr} dB: demod {ok}/4 detector {det}/4");
        }
    }
}
