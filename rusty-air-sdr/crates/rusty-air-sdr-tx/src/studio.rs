// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TX studio without a window (port of `core/src/tx/tx_studio.cpp`): test signals (a tone, two tones, many
//! tones, a sweep, noise, pulses, a carrier), the signal of a mode made in memory, the impairments of a check,
//! and the IQ file. Nothing here opens a radio or transmits.

use crate::payload::Payload;
use crate::sink::{FileFormat, IqFileSink};
use rusty_air_sdr_core::{Complex32, Sink};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use std::path::Path;

/// The kinds of test signal.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TestKind {
    Tone,
    TwoTone,
    MultiTone,
    Sweep,
    Noise,
    Pulses,
    Carrier,
}

impl TestKind {
    pub const ALL: [TestKind; 7] = [
        TestKind::Tone,
        TestKind::TwoTone,
        TestKind::MultiTone,
        TestKind::Sweep,
        TestKind::Noise,
        TestKind::Pulses,
        TestKind::Carrier,
    ];
    pub fn name(self) -> &'static str {
        match self {
            TestKind::Tone => "Tone",
            TestKind::TwoTone => "Two tones",
            TestKind::MultiTone => "Multi-tone",
            TestKind::Sweep => "Sweep",
            TestKind::Noise => "Noise",
            TestKind::Pulses => "Pulses",
            TestKind::Carrier => "Carrier",
        }
    }
}

/// A test signal. The frequencies are from the centre, Hz; `level` is the peak, 0 ..= 1.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TestSignal {
    pub kind: TestKind,
    pub tone_hz: f64,
    pub tone2_hz: f64,
    pub tones: usize,
    pub spacing_hz: f64,
    pub sweep_from_hz: f64,
    pub sweep_to_hz: f64,
    pub sweep_s: f64,
    /// 0: the whole sample-rate band.
    pub noise_bw_hz: f64,
    pub pulse_ms: f64,
    pub period_ms: f64,
    pub level: f64,
}

impl Default for TestSignal {
    fn default() -> Self {
        TestSignal {
            kind: TestKind::Tone,
            tone_hz: 1000.0,
            tone2_hz: 1900.0,
            tones: 8,
            spacing_hz: 500.0,
            sweep_from_hz: -10_000.0,
            sweep_to_hz: 10_000.0,
            sweep_s: 1.0,
            noise_bw_hz: 10_000.0,
            pulse_ms: 10.0,
            period_ms: 100.0,
            level: 0.7,
        }
    }
}

impl TestSignal {
    /// The band the signal fills (low, high), Hz from the centre, at `rate`.
    pub fn band(&self, rate: f64) -> (f64, f64) {
        let h = rate / 2.0;
        match self.kind {
            TestKind::Tone => (self.tone_hz - 50.0, self.tone_hz + 50.0),
            TestKind::TwoTone => (
                self.tone_hz.min(self.tone2_hz) - 50.0,
                self.tone_hz.max(self.tone2_hz) + 50.0,
            ),
            TestKind::MultiTone => {
                let w = self.spacing_hz * (self.tones.max(1) - 1) as f64 / 2.0 + 50.0;
                (-w, w)
            }
            TestKind::Sweep => (
                self.sweep_from_hz.min(self.sweep_to_hz),
                self.sweep_from_hz.max(self.sweep_to_hz),
            ),
            TestKind::Noise if self.noise_bw_hz > 0.0 => {
                (-self.noise_bw_hz / 2.0, self.noise_bw_hz / 2.0)
            }
            TestKind::Noise => (-h, h),
            TestKind::Pulses => (
                -2000.0 / self.pulse_ms.max(0.01),
                2000.0 / self.pulse_ms.max(0.01),
            ),
            TestKind::Carrier => (-50.0, 50.0),
        }
    }
}

/// The payload of a [`TestSignal`] at a rate. Endless.
pub struct TestPayload {
    s: TestSignal,
    rate: f64,
    n: u64,
    sweep_ph: f64,
    rng: crate::measure::Rng,
    taps: Vec<f32>,
    hist: Vec<Complex32>,
    hpos: usize,
}

impl TestPayload {
    pub fn new(s: TestSignal, rate: f64) -> TestPayload {
        let taps = if s.kind == TestKind::Noise && s.noise_bw_hz > 0.0 && s.noise_bw_hz < rate {
            lowpass(s.noise_bw_hz / 2.0 / rate, 127)
        } else {
            Vec::new()
        };
        let hist = vec![Complex32::default(); taps.len().max(1)];
        TestPayload {
            s,
            rate,
            n: 0,
            sweep_ph: 0.0,
            rng: crate::measure::Rng::new(7),
            taps,
            hist,
            hpos: 0,
        }
    }

    fn next(&mut self) -> Complex32 {
        let t = self.n as f64 / self.rate;
        let lv = self.s.level.clamp(0.0, 1.0);
        let tone = |f: f64, a: f64, p: f64| {
            let ph = 2.0 * PI * f * t + p;
            Complex32::new((a * ph.cos()) as f32, (a * ph.sin()) as f32)
        };
        match self.s.kind {
            TestKind::Tone => tone(self.s.tone_hz, lv, 0.0),
            TestKind::TwoTone => {
                tone(self.s.tone_hz, lv / 2.0, 0.0) + tone(self.s.tone2_hz, lv / 2.0, 0.0)
            }
            TestKind::MultiTone => {
                let k = self.s.tones.clamp(1, 256);
                let mid = (k - 1) as f64 / 2.0;
                // Newman phases keep the peaks low
                (0..k)
                    .map(|i| {
                        tone(
                            (i as f64 - mid) * self.s.spacing_hz,
                            lv / k as f64,
                            PI * (i * i) as f64 / k as f64,
                        )
                    })
                    .sum()
            }
            TestKind::Sweep => {
                let span = self.s.sweep_s.max(0.001);
                let u = (t % span) / span;
                let f = self.s.sweep_from_hz + (self.s.sweep_to_hz - self.s.sweep_from_hz) * u;
                self.sweep_ph = (self.sweep_ph + 2.0 * PI * f / self.rate) % (2.0 * PI);
                Complex32::new(
                    (lv * self.sweep_ph.cos()) as f32,
                    (lv * self.sweep_ph.sin()) as f32,
                )
            }
            TestKind::Noise => {
                // gaussian noise with the peaks about at the level (sigma = level / 4)
                let sg = lv / 4.0;
                let w = Complex32::new(
                    (sg * self.rng.gauss()) as f32,
                    (sg * self.rng.gauss()) as f32,
                );
                if self.taps.is_empty() {
                    return w;
                }
                let n = self.hist.len();
                self.hist[self.hpos] = w;
                let y: Complex32 = self
                    .taps
                    .iter()
                    .enumerate()
                    .map(|(k, &h)| self.hist[(self.hpos + n - k) % n] * h)
                    .sum();
                self.hpos = (self.hpos + 1) % n;
                // the filter keeps a part of the power: bring the level back
                y * (1.0 / (self.s.noise_bw_hz / self.rate).sqrt().max(0.01)) as f32
            }
            TestKind::Pulses => {
                let per = (self.s.period_ms.max(0.01)) * 1e-3;
                let on = (t % per) < self.s.pulse_ms.max(0.0) * 1e-3;
                Complex32::new(if on { lv as f32 } else { 0.0 }, 0.0)
            }
            TestKind::Carrier => Complex32::new(lv as f32, 0.0),
        }
    }
}

/// A windowed-sinc low-pass of `n` taps, cut-off a fraction of the rate.
fn lowpass(fc: f64, n: usize) -> Vec<f32> {
    let m = (n - 1) as f64 / 2.0;
    let mut h: Vec<f64> = (0..n)
        .map(|i| {
            let x = i as f64 - m;
            let s = if x == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * x).sin() / (PI * x)
            };
            s * (0.42 - 0.5 * (2.0 * PI * i as f64 / (n - 1) as f64).cos()
                + 0.08 * (4.0 * PI * i as f64 / (n - 1) as f64).cos())
        })
        .collect();
    let sum: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= sum);
    h.into_iter().map(|v| v as f32).collect()
}

impl Payload for TestPayload {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn fill(&mut self, out: &mut [Complex32]) -> usize {
        for o in out.iter_mut() {
            *o = self.next();
            self.n += 1;
        }
        out.len()
    }
    fn describe(&self) -> String {
        self.s.kind.name().to_lowercase()
    }
}

/// Write samples into an IQ file at once (not paced). Returns the data file's size in bytes.
pub fn write_iq(
    path: &Path,
    format: FileFormat,
    rate: f64,
    center_hz: f64,
    label: &str,
    x: &[Complex32],
) -> Result<u64, String> {
    let mut s = IqFileSink::create(path, format, rate, center_hz, label, false)
        .map_err(|e| e.to_string())?;
    for c in x.chunks(65_536) {
        let mut done = 0;
        while done < c.len() {
            let n = s.write(&c[done..]).map_err(|e| e.to_string())?;
            if n == 0 {
                return Err("the file took no samples".into());
            }
            done += n;
        }
    }
    s.finish().map_err(|e| e.to_string())?;
    Ok(std::fs::metadata(path).map(|m| m.len()).unwrap_or(0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::measure::{centroid_hz, obw_hz, welch_psd};
    use crate::preview::render;

    fn make(s: TestSignal, secs: f64) -> Vec<Complex32> {
        render(&mut TestPayload::new(s, 48_000.0), secs)
    }

    #[test]
    fn each_test_signal_sits_in_its_band() {
        for k in TestKind::ALL {
            let s = TestSignal {
                kind: k,
                ..TestSignal::default()
            };
            let x = make(s.clone(), 1.0);
            let pk = x.iter().map(|c| c.norm()).fold(0f32, f32::max);
            assert!(pk > 0.1 && pk < 1.05, "{k:?}: peak {pk}");
            let p = welch_psd(&x, 48_000.0, 1024, 64);
            let (lo, hi) = s.band(48_000.0);
            let c = centroid_hz(&p);
            assert!(
                c >= lo - 200.0 && c <= hi + 200.0,
                "{k:?}: centre {c} not in {lo}..{hi}"
            );
            if matches!(
                k,
                TestKind::Tone
                    | TestKind::TwoTone
                    | TestKind::MultiTone
                    | TestKind::Noise
                    | TestKind::Sweep
            ) {
                let w = obw_hz(&p, 0.99);
                assert!(w <= (hi - lo) + 500.0, "{k:?}: width {w} > {}", hi - lo);
            }
        }
    }

    #[test]
    fn write_and_read_back() {
        let x = make(TestSignal::default(), 0.1);
        let d = std::env::temp_dir().join(format!("tx-studio-{}", std::process::id()));
        let p = d.join("tone.sigmf-data");
        let n = write_iq(&p, FileFormat::SigmfCf32, 48_000.0, 145e6, "tone", &x).unwrap();
        assert_eq!(n, 8 * x.len() as u64);
        assert!(d.join("tone.sigmf-meta").exists());
        assert!(write_iq(Path::new(""), FileFormat::SigmfCf32, 48_000.0, 0.0, "x", &x).is_err());
        let _ = std::fs::remove_dir_all(d);
    }
}
