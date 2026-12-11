// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A simulated radio: signals at fixed frequencies in white noise. It
//! retunes like a radio (the signals stay where they are, the window
//! moves), so a scan of a range can run with no hardware. A signal is a
//! carrier, or a group of carriers over a width.

use rusty_air_sdr_core::{Complex32, Error, Hz, Result, Source};

/// One simulated signal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimSignal {
    pub freq_hz: f64,
    /// Level of the signal in dBFS.
    pub level_db: f32,
    /// 0: one carrier; else 5 carriers spread over this width.
    pub width_hz: f64,
}

/// The signals of a scan demo in 390-600 MHz.
pub const DEMO_SIGNALS: &str = "405.201:-42/425.425:-44:60/427.725:-30:60/432.0:-48:20/446.3613:-36:60/460.725:-46:60/531.5:-40";

/// Read "MHz:dBFS[:kHz]" items split by '/' or spaces.
pub fn parse_signals(text: &str) -> Result<Vec<SimSignal>> {
    let mut v = Vec::new();
    for item in text.split(['/', ' ']).filter(|s| !s.trim().is_empty()) {
        let mut it = item.trim().split([':', '@']);
        let num = |s: Option<&str>| s.and_then(|s| s.trim().parse::<f64>().ok());
        let (Some(f), Some(l)) = (num(it.next()), num(it.next())) else {
            return Err(Error::Format(format!(
                "signal \"{item}\": use MHz:dBFS[:kHz]"
            )));
        };
        let w = num(it.next()).unwrap_or(0.0);
        if !f.is_finite() || f <= 0.0 || !l.is_finite() || !w.is_finite() || w < 0.0 {
            return Err(Error::Format(format!("signal \"{item}\" is out of range")));
        }
        v.push(SimSignal {
            freq_hz: f * 1e6,
            level_db: l as f32,
            width_hz: w * 1e3,
        });
    }
    Ok(v)
}

/// See the module text.
pub struct BandSimSource {
    rate: f64,
    center: Hz,
    noise: f32,
    carriers: Vec<(f64, f32)>,
    n: u64,
    rng: u64,
}

impl BandSimSource {
    /// `noise_db`: the noise level of one sample in dBFS.
    pub fn new(rate: f64, center: Hz, signals: &[SimSignal], noise_db: f32) -> BandSimSource {
        let mut carriers = Vec::new();
        for s in signals {
            let amp = 10f32.powf(s.level_db / 20.0);
            if s.width_hz > 0.0 {
                for k in 0..5 {
                    let f = s.freq_hz - s.width_hz * 0.4 + s.width_hz * 0.2 * f64::from(k);
                    carriers.push((f, amp / 5f32.sqrt()));
                }
            } else {
                carriers.push((s.freq_hz, amp));
            }
        }
        BandSimSource {
            rate: if rate > 0.0 { rate } else { 2.4e6 },
            center,
            noise: 10f32.powf(noise_db / 20.0) / std::f32::consts::SQRT_2,
            carriers,
            n: 0,
            rng: 0x2545_F491_4F6C_DD1D,
        }
    }

    fn uniform(&mut self) -> f32 {
        self.rng ^= self.rng >> 12;
        self.rng ^= self.rng << 25;
        self.rng ^= self.rng >> 27;
        ((self.rng.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40) as f32 + 1.0) / 16_777_216.0
    }

    fn gaussian(&mut self) -> (f32, f32) {
        let r = (-2.0 * self.uniform().ln()).sqrt();
        let (s, c) = (std::f32::consts::TAU * self.uniform()).sin_cos();
        (r * c, r * s)
    }
}

impl Source for BandSimSource {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn center_frequency(&self) -> Hz {
        self.center
    }
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        if f.is_finite() && f > 0.0 {
            self.center = f;
        }
        Ok(self.center)
    }
    fn set_gain(&mut self, _db: Option<f32>) -> Result<()> {
        Ok(())
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        let half = self.rate / 2.0;
        let near: Vec<(f64, f32)> = self
            .carriers
            .iter()
            .map(|&(f, a)| (f - self.center, a))
            .filter(|(d, _)| d.abs() < half)
            .collect();
        for o in out.iter_mut() {
            let (a, b) = self.gaussian();
            let mut x = Complex32::new(a * self.noise, b * self.noise);
            let t = self.n as f64 / self.rate;
            for &(d, amp) in &near {
                let ph = (std::f64::consts::TAU * d * t).rem_euclid(std::f64::consts::TAU);
                x += Complex32::from_polar(amp, ph as f32);
            }
            self.n = self.n.wrapping_add(1);
            *o = x;
        }
        Ok(out.len())
    }
    fn is_realtime(&self) -> bool {
        false
    }
    fn describe(&self) -> String {
        format!("Simulated band ({} signals)", self.carriers.len())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signals_parse_and_follow_the_tuning() {
        let s = parse_signals(DEMO_SIGNALS).unwrap();
        assert_eq!(s.len(), 7);
        assert_eq!(s[1].width_hz, 60e3);
        assert!(parse_signals("abc").is_err());
        let mut src = BandSimSource::new(1e6, 100e6, &parse_signals("100.25:-20").unwrap(), -90.0);
        let mut b = vec![Complex32::default(); 4000];
        src.read(&mut b).unwrap();
        let p: f32 = b.iter().map(|x| x.norm_sqr()).sum::<f32>() / 4000.0;
        assert!((10.0 * p.log10() + 20.0).abs() < 0.5);
        src.set_center_frequency(200e6).unwrap();
        src.read(&mut b).unwrap();
        let p: f32 = b.iter().map(|x| x.norm_sqr()).sum::<f32>() / 4000.0;
        assert!(10.0 * p.log10() < -80.0);
    }
}
