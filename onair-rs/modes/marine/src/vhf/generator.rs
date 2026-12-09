// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Marine VHF voice, channels 1 to 88 at 156 to 162 MHz: every channel of the captured span at once. A carrier
// finder looks for carriers on the 25 kHz raster of the marine channels (every channel frequency is a multiple of
// 25 kHz); each carrier gets a channelizer (mixed to 0 Hz, 48 kHz) and its own narrow-FM receiver with the quieting
// squelch (voice.rs). Each transmission is reported with its channel (number, name, use), length and level; one
// channel plays: the one picked, or with scan the first open one of the list (held until quiet for the hang time),
// or the strongest open one; the priority watch on channel 16 takes over. Port of core/src/marinevhf
// (marinevhf_rx.cpp, marinevhf_scan.cpp, marinevhf_channels.cpp).
//
// Input: 1.2 MHz complex centred on the tuned frequency (156.8 MHz by default: channels 1 to 28 and 60 to 88 of the
// ship side between 156.2 and 157.4 MHz).

use super::*;

// ---- test signal

/// A transmission of the test signal: channel frequency (MHz), start and length (s), relative level.
#[derive(Debug, Clone, Copy)]
pub struct Tx {
    pub mhz: f64,
    pub start: f64,
    pub len: f64,
    pub level: f64,
}

/// The demo traffic: channel 13 (bridge to bridge), 16 (distress and calling), 6 (intership) and 72, overlapping.
pub fn demo_traffic() -> Vec<Tx> {
    vec![
        Tx {
            mhz: 156.650,
            start: 0.5,
            len: 2.0,
            level: 1.0,
        },
        Tx {
            mhz: 156.300,
            start: 1.0,
            len: 1.5,
            level: 0.5,
        },
        Tx {
            mhz: 156.800,
            start: 3.0,
            len: 1.5,
            level: 1.0,
        },
        Tx {
            mhz: 156.625,
            start: 3.5,
            len: 1.0,
            level: 0.7,
        },
    ]
}

/// FM voice transmissions (3 kHz deviation) in noise at 1.2 MHz around `centre`; `snr_db` is the carrier to noise
/// in 12.5 kHz of a level 1 transmission. Made sample by sample, `period` seconds repeating.
pub struct MarineVhfGen {
    pub(super) txs: Vec<Tx>,
    pub(super) centre: f64,
    pub(super) period: f64,
    pub(super) sigma: f32,
    pub(super) cfo: f64,
    pub(super) rng: Rng,
    pub(super) n: u64,
    pub(super) ph: Vec<f64>,
    pub(super) voice: Vec<VoiceLike>,
}

impl Default for MarineVhfGen {
    fn default() -> Self {
        Self::new()
    }
}

impl MarineVhfGen {
    /// The test signal: the demo traffic every 6 s, 15 dB carrier to noise in 12.5 kHz.
    pub fn new() -> MarineVhfGen {
        MarineVhfGen::with(demo_traffic(), DEFAULT_DIAL, 6.0, 15.0, 0.0, 1)
    }

    pub fn with(
        txs: Vec<Tx>,
        centre: f64,
        period: f64,
        snr_db: f64,
        cfo: f64,
        seed: u64,
    ) -> MarineVhfGen {
        let n = txs.len();
        MarineVhfGen {
            txs,
            centre,
            period: period.max(0.1),
            sigma: crate::util::sigma_for(0.04, snr_db, 12_500.0, RATE),
            cfo,
            rng: Rng::new(seed),
            n: 0,
            ph: vec![0.0; n],
            voice: vec![VoiceLike::default(); n],
        }
    }
}

impl Generator for MarineVhfGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let t = (self.n as f64 / RATE) % self.period;
            let mut v = Complex32::default();
            for (k, tx) in self.txs.iter().enumerate() {
                let f = (tx.mhz * 1e6 - self.centre) + self.cfo;
                let on = t >= tx.start && t < tx.start + tx.len;
                let a = if on { self.voice[k].next(RATE) } else { 0.0 };
                self.ph[k] = (self.ph[k] + 2.0 * PI * (f + 3000.0 * a) / RATE) % (2.0 * PI);
                if on {
                    let amp = 0.2 * tx.level;
                    v += Complex32::new(
                        (amp * self.ph[k].cos()) as f32,
                        (amp * self.ph[k].sin()) as f32,
                    );
                }
            }
            *o = v + Complex32::new(
                self.rng.gauss() as f32 * self.sigma,
                self.rng.gauss() as f32 * self.sigma,
            );
            self.n += 1;
        }
    }
}
