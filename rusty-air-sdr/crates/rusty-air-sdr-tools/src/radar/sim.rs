// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The two-channel sources of the passive radar: the simulator with known
//! targets, and recordings (one two-channel cf32 file, or two files).
//! Channel 0 is the reference, channel 1 the surveillance.

use super::{C, Cd};
use crate::util::Rng;
use std::f64::consts::PI;
use std::fs::File;
use std::io::{BufReader, Read};
use std::path::Path;

/// A source of two sample-synchronous channels.
pub trait TwoChannel: Send {
    /// `n` samples of each channel; `None` at the end.
    fn read(&mut self, n: usize) -> Option<(Vec<Cd>, Vec<Cd>)>;
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimTarget {
    /// Bistatic range difference at t = 0, m.
    pub range_m: f64,
    /// d(range)/dt: negative = approaching (positive Doppler).
    pub rate_mps: f64,
    /// Power relative to the direct path, dB.
    pub level_db: f64,
}

impl Default for SimTarget {
    fn default() -> Self {
        SimTarget {
            range_m: 40e3,
            rate_mps: -60.0,
            level_db: -75.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimClutter {
    pub delay_samples: usize,
    pub level_db: f64,
    pub phase: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PassiveSimConfig {
    pub sample_rate: f64,
    pub carrier_hz: f64,
    pub targets: Vec<SimTarget>,
    pub clutter: Vec<SimClutter>,
    /// Surveillance noise power relative to the direct path, dB.
    pub noise_db: f64,
    /// Reference channel quality, dB.
    pub ref_snr_db: f64,
    /// false: a flat noise-like (OFDM / DVB-T-like) waveform.
    pub fm: bool,
    pub seed: u64,
}

impl Default for PassiveSimConfig {
    fn default() -> Self {
        let cl = |delay_samples, level_db, phase| SimClutter {
            delay_samples,
            level_db,
            phase,
        };
        PassiveSimConfig {
            sample_rate: 250e3,
            carrier_hz: 100e6,
            targets: Vec::new(),
            clutter: vec![
                cl(0, 0.0, 0.3),
                cl(3, -22.0, 1.1),
                cl(7, -30.0, 2.0),
                cl(10, -38.0, -0.8),
            ],
            noise_db: -65.0,
            ref_snr_db: 55.0,
            fm: true,
            seed: 1,
        }
    }
}

/// The simulator. Truth range of target i at time t: range_m + rate_mps * t.
pub struct PassiveSimSource {
    pub cfg: PassiveSimConfig,
    rng: Rng,
    t: u64,
    m_a: f64,
    ph: f64,
    hist: Vec<Cd>,
}

const HIST: usize = 512;

impl PassiveSimSource {
    pub fn new(cfg: PassiveSimConfig) -> Self {
        let rng = Rng::new(cfg.seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0xC2B2_AE3D_27D4_EB4F);
        PassiveSimSource {
            cfg,
            rng,
            t: 0,
            m_a: 0.0,
            ph: 0.0,
            hist: vec![Cd::default(); HIST],
        }
    }

    /// Seconds of signal made so far.
    pub fn time(&self) -> f64 {
        self.t as f64 / self.cfg.sample_rate
    }
}

impl TwoChannel for PassiveSimSource {
    fn read(&mut self, n: usize) -> Option<(Vec<Cd>, Vec<Cd>)> {
        let fs = self.cfg.sample_rate;
        let mut tx = Vec::with_capacity(HIST + n);
        tx.extend_from_slice(&self.hist);
        let a = (-2.0 * PI * 15e3 / fs).exp();
        let g = 1.0 / ((1.0 - a) / (1.0 + a)).sqrt();
        for _ in 0..n {
            if self.cfg.fm {
                self.m_a = a * self.m_a + (1.0 - a) * self.rng.gauss();
                self.ph = (self.ph + 2.0 * PI * 40e3 * (self.m_a * g) / fs) % (2.0 * PI);
                tx.push(Cd::from_polar(1.0, self.ph));
            } else {
                tx.push(Cd::new(self.rng.gauss(), self.rng.gauss()) * 0.5f64.sqrt());
            }
        }
        let nr = (10f64.powf(-self.cfg.ref_snr_db / 10.0) / 2.0).sqrt();
        let ns = (10f64.powf(self.cfg.noise_db / 10.0) / 2.0).sqrt();
        let (mut r, mut s) = (Vec::with_capacity(n), Vec::with_capacity(n));
        for i in 0..n {
            let ts = (self.t + i as u64) as f64 / fs;
            r.push(tx[HIST + i] + Cd::new(self.rng.gauss(), self.rng.gauss()) * nr);
            let mut v = Cd::new(self.rng.gauss(), self.rng.gauss()) * ns;
            for c in self.cfg.clutter.iter().filter(|c| c.delay_samples <= HIST) {
                v += Cd::from_polar(10f64.powf(c.level_db / 20.0), c.phase)
                    * tx[HIST + i - c.delay_samples];
            }
            for t in &self.cfg.targets {
                let tau = (t.range_m + t.rate_mps * ts) / C;
                let d = (tau * fs).round();
                if d < 0.0 || d as usize > HIST {
                    continue;
                }
                let cyc = (self.cfg.carrier_hz * tau) % 1.0;
                v += Cd::from_polar(10f64.powf(t.level_db / 20.0), -2.0 * PI * cyc)
                    * tx[HIST + i - d as usize];
            }
            s.push(v);
        }
        self.hist.copy_from_slice(&tx[tx.len() - HIST..]);
        self.t += n as u64;
        Some((r, s))
    }
}

fn read_cf32(f: &mut impl Read, n: usize) -> Vec<Cd> {
    let mut b = vec![0u8; n * 8];
    let mut got = 0;
    while got < b.len() {
        match f.read(&mut b[got..]) {
            Ok(0) | Err(_) => break,
            Ok(k) => got += k,
        }
    }
    b[..got - got % 8]
        .chunks_exact(8)
        .map(|c| {
            let re = f32::from_le_bytes([c[0], c[1], c[2], c[3]]);
            let im = f32::from_le_bytes([c[4], c[5], c[6], c[7]]);
            let ok = |x: f32| if x.is_finite() { f64::from(x) } else { 0.0 };
            Cd::new(ok(re), ok(im))
        })
        .collect()
}

/// One cf32 file of two interleaved channels (I0 Q0 I1 Q1 ...).
pub struct TwoChannelFile(BufReader<File>);

impl TwoChannelFile {
    pub fn open(p: &Path) -> std::io::Result<Self> {
        Ok(TwoChannelFile(BufReader::new(File::open(p)?)))
    }
}

impl TwoChannel for TwoChannelFile {
    fn read(&mut self, n: usize) -> Option<(Vec<Cd>, Vec<Cd>)> {
        let x = read_cf32(&mut self.0, n * 2);
        let (r, s): (Vec<Cd>, Vec<Cd>) = x.chunks_exact(2).map(|p| (p[0], p[1])).unzip();
        (!r.is_empty()).then_some((r, s))
    }
}

/// Two single-channel cf32 files (reference, surveillance) read in step.
pub struct TwoFiles(BufReader<File>, BufReader<File>);

impl TwoFiles {
    pub fn open(reference: &Path, surveillance: &Path) -> std::io::Result<Self> {
        Ok(TwoFiles(
            BufReader::new(File::open(reference)?),
            BufReader::new(File::open(surveillance)?),
        ))
    }
}

impl TwoChannel for TwoFiles {
    fn read(&mut self, n: usize) -> Option<(Vec<Cd>, Vec<Cd>)> {
        let (mut r, mut s) = (read_cf32(&mut self.0, n), read_cf32(&mut self.1, n));
        let k = r.len().min(s.len());
        r.truncate(k);
        s.truncate(k);
        (k > 0).then_some((r, s))
    }
}
