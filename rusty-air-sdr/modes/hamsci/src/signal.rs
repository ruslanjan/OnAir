// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The test signals of the ham science modes. Port of core/src/hamsci/hamsci_gen.cpp: the audio kinds loop a
//! stretch of their decoder's own test audio (as a real signal at the dial: the receiver keeps the upper sideband)
//! with white noise at a stated SNR in 2500 Hz; the science kinds use the signals of their modules.

use crate::evt::EvtKind;
use crate::evt_gen::{self, BurstSignal, GenOpt};
use crate::pulsar::{PulsarConfig, PulsarSignal};
use crate::rio::RioSignal;
use crate::rx::{AUDIO_RATE, Kind};
use crate::sid::SidSignal;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};

/// Options of a generator.
#[derive(Clone, Debug)]
pub struct GenOptions {
    /// SNR in 2500 Hz (audio kinds), dB.
    pub snr_db: f64,
    /// Tuning error, Hz.
    pub offset_hz: f64,
    /// Variant (ISCAT 0 / 1, Throb 0 .. 5).
    pub variant: usize,
    pub seed: u32,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            snr_db: 20.0,
            offset_hz: 0.0,
            variant: 0,
            seed: 1,
        }
    }
}

enum Src {
    /// Real audio at 12 kHz, looped, plus noise of this sigma per complex sample.
    Audio {
        audio: Vec<f32>,
        pos: usize,
        sigma: f64,
    },
    Looped {
        x: Vec<Complex32>,
        pos: usize,
    },
    Sid(SidSignal),
    Rio(RioSignal),
    Pulsar(Box<PulsarSignal>),
    Burst(Box<BurstSignal>),
}

pub struct HamsciGen {
    id: ModeId,
    src: Src,
    rng: Rng,
}

/// The audio of an audio kind (real, 12 kHz, `off` Hz of tuning error).
pub fn audio_for(kind: Kind, off: f64, variant: usize) -> Vec<f32> {
    let fs = AUDIO_RATE;
    let mut a = match kind {
        Kind::Qrss => crate::qrss::generate("CQ", 3.0, fs, 1000.0 + off, false, 0.0, 0.3, 5.0),
        Kind::Dfcw => crate::qrss::generate("CQ", 6.0, fs, 1000.0 + off, true, 1.5, 0.3, 5.0),
        Kind::Fsk441 => {
            let mut a = vec![0f32; (24.0 * fs) as usize];
            for s in [2.0, 8.5, 14.0, 19.5] {
                let mut b =
                    crate::fsk441::generate("W9XYZ K1JT 26", fs, 1 + (s as usize) % 3, off, 0.3);
                b.truncate((0.5 * fs) as usize);
                let at = (s * fs) as usize;
                for (i, v) in b.iter().enumerate() {
                    a[at + i] += v;
                }
            }
            a
        }
        Kind::Iscat => {
            crate::iscat::generate("CQ DX K1JT FN20", variant.min(1), fs, 30.0, off, 0.3, 0.0)
        }
        Kind::Pi4 => crate::pi4::generate("PI4ABC", fs, 1200.0 + off, 0.3, 0.0, 30.0),
        Kind::Throb => {
            crate::throb::generate("CQ CQ DE W1AW K", variant.min(5), fs, 1500.0 + off, 0.3, 4)
        }
        Kind::Jt6m => {
            let mut a = vec![0f32; (24.0 * fs) as usize];
            for (s, l) in [(3.0, 0.8), (10.4, 1.6), (17.7, 0.6)] {
                let b = crate::jt6m::generate("K1JT W9XYZ 26", fs, l, off, 0.3, 0.0, 0.0);
                let at = (s * fs) as usize;
                for (i, v) in b.iter().enumerate() {
                    a[at + i] += v;
                }
            }
            a
        }
        _ => Vec::new(),
    };
    if a.is_empty() {
        a = vec![0.0; fs as usize];
    }
    a
}

impl HamsciGen {
    pub fn new(id: ModeId, kind: Kind, rate: f64, o: &GenOptions) -> Self {
        let src = match kind {
            Kind::Sid => {
                let mut g = SidSignal::new(rate, o.seed);
                if o.variant == 1 {
                    g.flare_at = Some(17.0 * 60.0);
                }
                Src::Sid(g)
            }
            Kind::Riometer => Src::Rio(RioSignal::new(rate, o.seed)),
            Kind::Pulsar => {
                let c = PulsarConfig {
                    rate_hz: rate,
                    period_s: 0.714520,
                    dm: 26.76,
                    ..PulsarConfig::default()
                };
                Src::Pulsar(Box::new(PulsarSignal::new(c, 0.1, o.seed + 98)))
            }
            Kind::Evt(k) => {
                let l = (8e6 / rate).clamp(4.0, 60.0);
                let base = GenOpt {
                    seconds: l,
                    offset_hz: o.offset_hz,
                    seed: o.seed,
                    ..GenOpt::default()
                };
                match k {
                    EvtKind::Jove => {
                        // the receiver learns its background over 2 s of quiet rows first
                        let g = GenOpt {
                            offset_hz: 0.0,
                            seconds: 10.0,
                            ..base
                        };
                        Src::Burst(Box::new(BurstSignal::new(
                            rate,
                            g,
                            vec![4.0, 7.0],
                            1.0,
                            0.0,
                            0.8 * rate,
                        )))
                    }
                    EvtKind::Callisto => {
                        // the receiver learns its background over 5 s of quiet rows first
                        let g = GenOpt {
                            offset_hz: -0.25 * rate,
                            seconds: 12.0,
                            ..base
                        };
                        Src::Burst(Box::new(BurstSignal::new(
                            rate,
                            g,
                            vec![6.0, 9.5],
                            1.5,
                            0.2 * rate / 1.5,
                            0.2 * rate,
                        )))
                    }
                    EvtKind::Schumann => Src::Looped {
                        x: evt_gen::schumann(rate, &base, 7.83),
                        pos: 0,
                    },
                    EvtKind::Whistler => {
                        let x = evt_gen::whistler(
                            rate,
                            &base,
                            &[0.07 * l, 0.5 * l],
                            &[0.03 * l, 0.2 * l, 0.35 * l, 0.65 * l, 0.85 * l],
                            60.0,
                            1800.0,
                        );
                        Src::Looped { x, pos: 0 }
                    }
                    EvtKind::Eme => {
                        let g = GenOpt {
                            seconds: l.max(16.0),
                            ..base
                        };
                        Src::Looped {
                            x: evt_gen::eme(rate, &g, &[2.0, 9.0], 1.5, 2.55, 120.0, 4.0, 10.0),
                            pos: 0,
                        }
                    }
                    EvtKind::Aurora => {
                        let g = GenOpt {
                            seconds: l.max(30.0),
                            level: 30.0,
                            ..base
                        };
                        Src::Looped {
                            x: evt_gen::beacon(rate, &g, &[5.0, 40.0], 18.0, 120.0, 3.0),
                            pos: 0,
                        }
                    }
                }
            }
            k => {
                let audio = audio_for(k, o.offset_hz, o.variant);
                // the key-down power of the real audio; the upper sideband holds half of it
                let (on, cnt) = audio
                    .iter()
                    .filter(|v| v.abs() > 1e-4)
                    .fold((0.0f64, 0usize), |(s, c), &v| {
                        (s + f64::from(v) * f64::from(v), c + 1)
                    });
                let sig = if cnt > 0 { on / cnt as f64 / 2.0 } else { 0.05 };
                let sigma = (sig / 10f64.powf(o.snr_db / 10.0) * rate / 2500.0).sqrt();
                let audio = if (rate - AUDIO_RATE).abs() > 1.0 {
                    resample(&audio, AUDIO_RATE, rate)
                } else {
                    audio
                };
                Src::Audio {
                    audio,
                    pos: 0,
                    sigma,
                }
            }
        };
        HamsciGen {
            id,
            src,
            rng: Rng::new(o.seed.wrapping_add(1234)),
        }
    }
}

/// Linear interpolation (the generator of a mode always runs at its own rate; this is only for a custom rate).
fn resample(x: &[f32], from: f64, to: f64) -> Vec<f32> {
    let n = (x.len() as f64 * to / from) as usize;
    (0..n)
        .map(|i| {
            let p = i as f64 * from / to;
            let i0 = p as usize;
            let fr = (p - i0 as f64) as f32;
            let a = x[i0.min(x.len() - 1)];
            let b = x[(i0 + 1).min(x.len() - 1)];
            a + fr * (b - a)
        })
        .collect()
}

impl Generator for HamsciGen {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        match &mut self.src {
            Src::Audio { audio, pos, sigma } => {
                let s = *sigma / 2f64.sqrt();
                if audio.is_empty() {
                    out.fill(Complex32::default());
                    return;
                }
                for o in out.iter_mut() {
                    let a = f64::from(audio[*pos]);
                    *pos = (*pos + 1) % audio.len();
                    *o = Complex32::new(
                        (a + s * self.rng.gauss()) as f32,
                        (s * self.rng.gauss()) as f32,
                    );
                }
            }
            Src::Looped { x, pos } => {
                if x.is_empty() {
                    out.fill(Complex32::default());
                    return;
                }
                for o in out.iter_mut() {
                    *o = x[*pos];
                    *pos = (*pos + 1) % x.len();
                }
            }
            Src::Sid(g) => g.fill(out, 22_000.0),
            Src::Rio(g) => g.fill(out),
            Src::Pulsar(g) => g.fill(out, 0.2),
            Src::Burst(g) => g.fill(out),
        }
    }
}
