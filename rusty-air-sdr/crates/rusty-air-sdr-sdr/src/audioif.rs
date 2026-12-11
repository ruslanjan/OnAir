// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Audio to IQ (port of `core/src/source/audio_if.cpp`): a sound card's
//! stereo I/Q pair as it is, or a real signal (the IF or AF output of a
//! receiver) made analytic with a Hilbert filter, shifted so the IF centre
//! lands on 0 Hz, and mirrored for LSB. Shared by the sound-card source and
//! the OpenWebRX client (which receives demodulated audio).

use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;

/// What the two channels carry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AudioIqMode {
    /// Left = I, right = Q.
    StereoIq,
    /// One real channel.
    Real,
    /// A real channel with the upper sideband (as Real).
    Usb,
    /// A real channel with the lower sideband: the result is mirrored.
    Lsb,
}

impl AudioIqMode {
    pub fn parse(s: &str) -> Option<AudioIqMode> {
        Some(match s.to_ascii_lowercase().as_str() {
            "iq" | "stereo" | "0" => AudioIqMode::StereoIq,
            "real" | "mono" | "1" => AudioIqMode::Real,
            "usb" | "2" => AudioIqMode::Usb,
            "lsb" | "3" => AudioIqMode::Lsb,
            _ => return None,
        })
    }
}

/// Settings of the conversion.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AudioIfConfig {
    pub mode: AudioIqMode,
    /// For a real signal: 0 left, 1 right, 2 both averaged.
    pub chan: u8,
    /// The IF centre in the audio (Hz) that goes to 0 Hz.
    pub if_hz: f64,
    /// Mirror the spectrum.
    pub invert: bool,
    pub gain_db: f32,
    /// Remove the card's DC offset (20 Hz high-pass).
    pub dc: bool,
    pub rate: f64,
}

impl Default for AudioIfConfig {
    fn default() -> Self {
        AudioIfConfig {
            mode: AudioIqMode::StereoIq,
            chan: 0,
            if_hz: 0.0,
            invert: false,
            gain_db: 0.0,
            dc: true,
            rate: 48_000.0,
        }
    }
}

/// Half the length of the Hilbert filter (odd taps around the centre).
const HIL_HALF: usize = 32;

/// A Hilbert transformer: the analytic signal of a real one, delayed by
/// [`HIL_HALF`] samples.
#[derive(Debug, Clone)]
pub struct Hilbert {
    taps: Vec<f32>,
    hist: VecDeque<f32>,
}

impl Default for Hilbert {
    fn default() -> Self {
        let n = 2 * HIL_HALF + 1;
        let taps = (0..n)
            .map(|k| {
                let m = k as i64 - HIL_HALF as i64;
                if m % 2 == 0 {
                    0.0
                } else {
                    let w = 0.42
                        - 0.5 * (2.0 * std::f64::consts::PI * k as f64 / (n - 1) as f64).cos()
                        + 0.08 * (4.0 * std::f64::consts::PI * k as f64 / (n - 1) as f64).cos();
                    (2.0 / (std::f64::consts::PI * m as f64) * w) as f32
                }
            })
            .collect();
        Hilbert {
            taps,
            hist: VecDeque::from(vec![0.0; n]),
        }
    }
}

impl Hilbert {
    pub fn step(&mut self, x: f32) -> Complex32 {
        self.hist.pop_front();
        self.hist.push_back(x);
        // the newest sample is at the back: tap k multiplies x[n - (n_taps-1-k)]
        let q: f32 = self
            .hist
            .iter()
            .zip(self.taps.iter().rev())
            .map(|(a, b)| a * b)
            .sum();
        Complex32::new(self.hist[HIL_HALF], q)
    }
}

/// The running state of the conversion.
#[derive(Debug, Clone, Default)]
pub struct AudioIf {
    hil: Hilbert,
    dc_l: f32,
    dc_r: f32,
    phase: f64,
    /// Peak level of the last block (full scale 1).
    pub peak: f32,
    pub clipping: bool,
}

impl AudioIf {
    /// Converts `n` stereo frames (`stereo` = L, R, L, R ...) into `out`.
    pub fn process(&mut self, stereo: &[f32], cfg: &AudioIfConfig, out: &mut Vec<Complex32>) {
        let g = 10f32.powf(cfg.gain_db.clamp(-60.0, 60.0) / 20.0);
        let rate = if cfg.rate > 0.0 { cfg.rate } else { 48_000.0 };
        let a = 1.0 - (-2.0 * std::f32::consts::PI * 20.0 / rate as f32).exp();
        let real = cfg.mode != AudioIqMode::StereoIq;
        let conj = if real {
            (cfg.mode == AudioIqMode::Lsb) != cfg.invert
        } else {
            cfg.invert
        };
        let w = -2.0 * std::f64::consts::PI * cfg.if_hz / rate;
        let mut pk = 0f32;
        self.clipping = false;
        for f in stereo.chunks_exact(2) {
            let fin = |v: f32| if v.is_finite() { v } else { 0.0 };
            let (mut l, mut r) = (fin(f[0]) * g, fin(f[1]) * g);
            pk = pk.max(l.abs()).max(r.abs());
            if l.abs() >= 0.995 || r.abs() >= 0.995 {
                self.clipping = true;
            }
            if cfg.dc {
                self.dc_l += a * (l - self.dc_l);
                self.dc_r += a * (r - self.dc_r);
                l -= self.dc_l;
                r -= self.dc_r;
            }
            let mut z = if real {
                let x = match cfg.chan {
                    0 => l,
                    1 => r,
                    _ => 0.5 * (l + r),
                };
                self.hil.step(x)
            } else {
                Complex32::new(l, r)
            };
            if cfg.if_hz != 0.0 {
                z *= Complex32::new(self.phase.cos() as f32, self.phase.sin() as f32);
                self.phase = (self.phase + w) % (2.0 * std::f64::consts::PI);
            }
            out.push(if conj { z.conj() } else { z });
        }
        self.peak = pk.max(self.peak * 0.9);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn freq(z: &[Complex32]) -> f64 {
        let mut acc = Complex32::default();
        for w in z.windows(2) {
            acc += w[1] * w[0].conj();
        }
        f64::from(acc.im.atan2(acc.re)) / (2.0 * std::f64::consts::PI)
    }

    #[test]
    fn real_audio_becomes_one_sided() {
        let rate = 12_000.0;
        let x: Vec<f32> = (0..4000)
            .flat_map(|n| {
                let v = (2.0 * std::f64::consts::PI * 1500.0 * n as f64 / rate).cos() as f32 * 0.5;
                [v, 0.0]
            })
            .collect();
        for (mode, if_hz, want) in [
            (AudioIqMode::Usb, 0.0, 1500.0),
            (AudioIqMode::Lsb, 0.0, -1500.0),
            (AudioIqMode::Real, 1000.0, 500.0),
        ] {
            let cfg = AudioIfConfig {
                mode,
                if_hz,
                rate,
                ..AudioIfConfig::default()
            };
            let mut a = AudioIf::default();
            let mut out = Vec::new();
            a.process(&x, &cfg, &mut out);
            assert_eq!(out.len(), 4000);
            let f = freq(&out[500..]) * rate;
            assert!((f - want).abs() < 1.0, "{mode:?}: {f}");
            // one-sided: the level is steady (an image would beat with it)
            let m: Vec<f32> = out[500..].iter().map(|z| z.norm()).collect();
            let (lo, hi) = m
                .iter()
                .fold((f32::MAX, 0f32), |(a, b), &v| (a.min(v), b.max(v)));
            assert!(hi - lo < 0.03, "{mode:?}: {lo} {hi}");
            assert!((a.peak - 0.5).abs() < 0.01);
        }
        // stereo IQ passes through (without DC removal)
        let cfg = AudioIfConfig {
            dc: false,
            invert: true,
            ..AudioIfConfig::default()
        };
        let mut out = Vec::new();
        AudioIf::default().process(&[0.25, 0.5, f32::NAN, 1.0], &cfg, &mut out);
        assert_eq!(
            out,
            vec![Complex32::new(0.25, -0.5), Complex32::new(0.0, -1.0)]
        );
        assert_eq!(AudioIqMode::parse("LSB"), Some(AudioIqMode::Lsb));
        assert_eq!(AudioIqMode::parse("x"), None);
    }
}
