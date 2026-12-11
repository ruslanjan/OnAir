// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The built-in "Test signal" source: a mode's generator, with optional white noise.

use rusty_air_sdr_core::{Complex32, Generator, Hz, ModeInfo, Result, Source};

/// Plays a generator at its own rate (`ModeInfo::sample_rate`); the engine paces it.
pub struct TestSignalSource {
    generator: Box<dyn Generator>,
    name: &'static str,
    rate: f64,
    center: Hz,
    noise: f32,
    rng: u64,
}

impl TestSignalSource {
    /// `info` is the generator's mode: its rate, frequency and name.
    pub fn new(generator: Box<dyn Generator>, info: &ModeInfo) -> Self {
        TestSignalSource {
            generator,
            name: info.name,
            rate: info.sample_rate,
            center: info.default_frequency,
            noise: 0.0,
            rng: 0x9E37_79B9_7F4A_7C15,
        }
    }

    /// Adds complex white Gaussian noise of this RMS amplitude (per complex
    /// sample; 0 = none). Negative or non-finite values mean none.
    pub fn with_noise(mut self, rms: f32) -> Self {
        self.set_noise(rms);
        self
    }

    pub fn set_noise(&mut self, rms: f32) {
        self.noise = if rms.is_finite() && rms > 0.0 {
            rms
        } else {
            0.0
        };
    }

    pub fn noise(&self) -> f32 {
        self.noise
    }

    /// xorshift64*: a uniform value in (0, 1].
    fn uniform(&mut self) -> f32 {
        self.rng ^= self.rng >> 12;
        self.rng ^= self.rng << 25;
        self.rng ^= self.rng >> 27;
        let v = self.rng.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40; // 24 bits
        (v as f32 + 1.0) / 16_777_216.0
    }

    fn gaussian_pair(&mut self) -> (f32, f32) {
        // Box-Muller
        let u1 = self.uniform();
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let (s, c) = (std::f32::consts::TAU * u2).sin_cos();
        (r * c, r * s)
    }
}

impl Source for TestSignalSource {
    fn sample_rate(&self) -> f64 {
        self.rate
    }

    fn center_frequency(&self) -> Hz {
        self.center
    }

    /// The test signal follows the tuning: it is always at the centre.
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        if f.is_finite() && f >= 0.0 {
            self.center = f;
        }
        Ok(self.center)
    }

    fn set_gain(&mut self, _db: Option<f32>) -> Result<()> {
        Ok(())
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        self.generator.generate(out);
        if self.noise > 0.0 {
            // per-component sigma = rms / sqrt(2)
            let sigma = self.noise * std::f32::consts::FRAC_1_SQRT_2;
            for s in out.iter_mut() {
                let (a, b) = self.gaussian_pair();
                *s += Complex32::new(a * sigma, b * sigma);
            }
        }
        Ok(out.len())
    }

    fn is_realtime(&self) -> bool {
        false
    }

    fn describe(&self) -> String {
        let mut s = format!("Test signal: {}", self.name);
        if self.noise > 0.0 {
            s += &format!(" (noise {:.3} rms)", self.noise);
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_core::ModeId;

    const NFM: ModeInfo = ModeInfo {
        id: ModeId("nfm"),
        name: "NFM",
        group: "Two-way Radio",
        blurb: "",
        default_frequency: 145.5e6,
        sample_rate: 48_000.0,
        source_rate: 2.4e6,
        bandwidth: 12_500.0,
        band_center: 0.0,
        audio: true,
        keys: "",
    };

    struct Tone(f32);
    impl Generator for Tone {
        fn mode(&self) -> ModeId {
            NFM.id
        }
        fn generate(&mut self, out: &mut [Complex32]) {
            for s in out {
                *s = Complex32::new(self.0, 0.0);
            }
        }
    }

    #[test]
    fn plays_generator_with_noise() {
        let mut s = TestSignalSource::new(Box::new(Tone(0.5)), &NFM);
        assert_eq!(s.sample_rate(), 48_000.0);
        assert_eq!(s.describe(), "Test signal: NFM");
        assert_eq!(s.center_frequency(), NFM.default_frequency);
        let mut b = vec![Complex32::default(); 1000];
        assert_eq!(s.read(&mut b).unwrap(), 1000);
        assert!(b.iter().all(|c| *c == Complex32::new(0.5, 0.0)));

        let mut s = TestSignalSource::new(Box::new(Tone(0.0)), &NFM).with_noise(0.1);
        let mut b = vec![Complex32::default(); 100_000];
        s.read(&mut b).unwrap();
        let p: f32 = b.iter().map(|c| c.norm_sqr()).sum::<f32>() / b.len() as f32;
        assert!((p.sqrt() - 0.1).abs() < 0.005, "rms {}", p.sqrt());
        let mean: Complex32 = b.iter().sum::<Complex32>() / b.len() as f32;
        assert!(mean.norm() < 0.005);
        assert!(b.iter().all(|c| c.re.is_finite() && c.im.is_finite()));
        assert!(!s.is_realtime());
        assert_eq!(
            s.set_center_frequency(f64::NAN).unwrap(),
            NFM.default_frequency
        );
    }
}
