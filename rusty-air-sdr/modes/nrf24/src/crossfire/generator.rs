// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// TBS Crossfire identification (868 / 915 MHz long-range RC link). Port of core/src/rclink/rc_crossfire.cpp, the
// Crossfire part of rc_rx.cpp and the test signal of tests/rclink/xf_test_gen.h. Identification and measurement only:
// the over-the-air frame format is not published, so no bit of a Crossfire packet is decoded (see docs/crossfire.md).
//
// Public facts used: the 150 Hz mode is 2-FSK (shift 42.48 kHz, 85.1 kBd) with one hop every 6.666 ms on a 260 kHz
// grid (50 uplink + 50 downlink channels, or 100 shared in the race modes), the downlink answering within 2.6 ms of
// the uplink; bands 860.165 - 885.905 and 902.165 - 927.905 MHz; a CE plan of 112 kHz from 863.093 MHz (g3gg0, "FPV
// analysis of TBS Crossfire"; TBS Crossfire manual). The 50 Hz and 4 Hz modes use LoRa and are not identified.
//
// The bursts come from the burst finder of rusty-air-sdr-mode-halow (`rclink::fsk`); each plausible FSK burst (width, length,
// shift) goes to the tracker, which names Crossfire only when three facts agree over about 0.8 s: the bursts sit on
// a 6.67 ms timing lattice, on a 260 kHz (or 112 kHz) frequency lattice over at least four channels, and each has the
// right width, length and shift.

use super::*;

/// A channel plan of the test signal.
#[derive(Clone, Copy, Debug)]
pub struct Plan {
    /// First channel, Hz.
    pub f0: f64,
    pub grid: f64,
    /// Uplink channels (the downlink is `chans` higher, unless shared).
    pub chans: u32,
    pub shared: bool,
}

/// The Crossfire test signal (150 Hz FSK mode), built only from the public facts above: random filler bytes after an
/// assumed 0xAA preamble, an assumed Gaussian filter. NOT a recording and NOT the real frame: a pass proves the
/// identifier works on that description, not on real Crossfire hardware.
#[derive(Clone, Debug)]
pub struct XfConfig {
    pub plan: Plan,
    /// The frequency the samples are centred on.
    pub centre: f64,
    pub fs: f64,
    pub period_sec: f64,
    pub cfo: f64,
    pub up_ms: f64,
    pub down_ms: f64,
    /// False: one fixed channel.
    pub hop: bool,
    /// Burst times drawn at random instead of the 6.67 ms lattice (a random hopper).
    pub random_times: bool,
    /// != 0: frequencies drawn at random over the plan instead of the grid (a hopper off the grid).
    pub off_grid: bool,
    pub amp: f32,
    pub rate_bd: f64,
    pub dev_hz: f64,
    /// Burst power over the noise in 170 kHz (the width of a burst); >= 99: no noise.
    pub snr_db: f64,
    pub clock_ppm: f64,
    pub seed: u64,
}

impl XfConfig {
    /// The 915 MHz paired plan (50 up + 50 down from 902.165 MHz) heard at `centre`.
    pub fn new(centre: f64, fs: f64) -> Self {
        XfConfig {
            plan: Plan {
                f0: 902.165e6,
                grid: GRID_HZ,
                chans: 50,
                shared: false,
            },
            centre,
            fs,
            period_sec: PERIOD_SEC,
            cfo: 0.0,
            up_ms: 2.7,
            down_ms: 1.8,
            hop: true,
            random_times: false,
            off_grid: false,
            amp: 0.4,
            rate_bd: BAUD,
            dev_hz: DEV_HZ,
            snr_db: 30.0,
            clock_ppm: 0.0,
            seed: 5,
        }
    }
}

pub struct XfGen {
    pub(super) c: XfConfig,
    pub(super) rng: Rng,
    pub(super) noise: Rng,
    pub(super) sigma2: f64,
    /// Samples from absolute sample `base` on, still being added to.
    pub(super) acc: VecDeque<Complex32>,
    pub(super) base: u64,
    pub(super) k: u64,
}

impl XfGen {
    pub fn new(c: XfConfig) -> Self {
        let sigma2 = if c.snr_db < 99.0 {
            // noise power in 170 kHz = 2 sigma^2 * 170e3 / fs
            (c.amp as f64).powi(2) / 10f64.powf(c.snr_db / 10.0) * c.fs / (2.0 * 170e3)
        } else {
            0.0
        };
        XfGen {
            rng: Rng::new(c.seed),
            noise: Rng::new(c.seed ^ 0x55AA),
            sigma2,
            acc: VecDeque::new(),
            base: 0,
            k: 0,
            c,
        }
    }

    /// The sample at time `t` of the transmitter's clock.
    pub(super) fn at(&self, t: f64) -> usize {
        (t * self.c.fs / (1.0 + self.c.clock_ppm * 1e-6)) as usize
    }

    /// Adds the bursts of hop period `k` (period start 0.01 + k * period).
    pub(super) fn render_period(&mut self) {
        let c = self.c.clone();
        let k = self.k;
        self.k += 1;
        let up = if c.hop {
            self.rng.next_u32() % c.plan.chans
        } else {
            3
        };
        let down = if c.plan.shared { up } else { up + c.plan.chans };
        let t0 = if c.random_times {
            0.01 + (k as f64 + self.rng.uniform()) * c.period_sec * 1.37
        } else {
            0.01 + k as f64 * c.period_sec
        };
        let t1 = t0 + c.up_ms * 1e-3 + 1.0e-3;
        for dir in 0..2 {
            let ch = if dir == 1 { down } else { up };
            let f = if c.off_grid {
                c.plan.f0 + self.rng.uniform() * c.plan.grid * c.plan.chans as f64
            } else {
                c.plan.f0 + ch as f64 * c.plan.grid
            } + c.cfo;
            let off = f - c.centre;
            let bytes =
                ((if dir == 1 { c.down_ms } else { c.up_ms }) * 1e-3 * c.rate_bd / 8.0) as usize;
            let mut air: Vec<u8> = (0..bytes.max(3))
                .map(|_| self.rng.next_u32() as u8)
                .collect();
            air[..3].fill(0xAA);
            if off.abs() > 0.4 * c.fs {
                continue;
            }
            let start = self.at(if dir == 1 { t1 } else { t0 }) as u64;
            if start < self.base {
                continue;
            }
            let bits = bits_of_bytes(&air, true);
            let len = (bits.len() as f64 * c.fs / c.rate_bd) as usize + 64;
            let rel = (start - self.base) as usize;
            if self.acc.len() < rel + len {
                self.acc.resize(rel + len, Complex32::default());
            }
            let buf = self.acc.make_contiguous();
            add_gfsk(
                &mut buf[rel..rel + len],
                0,
                &bits,
                c.rate_bd * (1.0 + c.clock_ppm * 1e-6),
                c.dev_hz,
                c.fs,
                off,
                c.amp,
            );
        }
    }

    /// Absolute sample before which nothing more is added.
    pub(super) fn final_until(&self) -> u64 {
        let next_t =
            0.01 + self.k as f64 * self.c.period_sec * if self.c.random_times { 1.37 } else { 1.0 };
        self.at(next_t) as u64
    }
}

impl Generator for XfGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            while self.final_until() <= self.base {
                self.render_period();
            }
            let ready = (self.final_until() - self.base) as usize;
            let n = ready.min(out.len() - i);
            for o in &mut out[i..i + n] {
                *o = self.acc.pop_front().unwrap_or_default();
            }
            self.base += n as u64;
            i += n;
        }
        if self.sigma2 > 0.0 {
            self.noise.add_noise(out, 2.0 * self.sigma2);
        }
    }
}
