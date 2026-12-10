// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Helpers shared by the modes of this crate: a deterministic PRNG and white noise for the test signals, the receiver's own
//! position (a mode setting) with distance and bearing, a clock-rate error for the tests, and small text helpers.

use rusty_air_sdr_core::{Complex32, Error, Result};

/// xorshift64* PRNG (deterministic test signals).
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    pub fn next_u32(&mut self) -> u32 {
        (self.next_u64() >> 32) as u32
    }
    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Standard normal (Box-Muller).
    pub fn gauss(&mut self) -> f64 {
        let u1 = self.uniform().max(1e-300);
        let u2 = self.uniform();
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }
    /// Adds complex white noise of total power `power` (per complex sample) to `x`.
    pub fn add_noise(&mut self, x: &mut [Complex32], power: f64) {
        if power <= 0.0 || !power.is_finite() {
            return;
        }
        let s = (power / 2.0).sqrt();
        for v in x {
            v.re += (s * self.gauss()) as f32;
            v.im += (s * self.gauss()) as f32;
        }
    }
}

/// `x` played with a sample clock `ppm` fast (linear interpolation): what a transmitter with that clock error gives.
pub fn clock_error(x: &[Complex32], ppm: f64) -> Vec<Complex32> {
    if ppm == 0.0 || x.len() < 2 {
        return x.to_vec();
    }
    let r = 1.0 + ppm * 1e-6;
    let n = ((x.len() as f64 - 2.0) / r).max(0.0) as usize;
    (0..n)
        .map(|i| {
            let t = i as f64 * r;
            let k = t as usize;
            let f = (t - k as f64) as f32;
            x[k] * (1.0 - f) + x[k + 1] * f
        })
        .collect()
}

/// Multiplies `x` by e^(j 2 pi f n / rate), n counted from `n0`.
pub fn mix(x: &mut [Complex32], f: f64, rate: f64, n0: u64) {
    let w = std::f64::consts::TAU * f / rate;
    for (i, v) in x.iter_mut().enumerate() {
        let ph = (w * (n0 + i as u64) as f64) % std::f64::consts::TAU;
        *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
}

/// Great-circle distance (km) and initial bearing (degrees, 0 - 360) from point 1 to point 2.
pub fn great_circle(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> (f64, f64) {
    let r = std::f64::consts::PI / 180.0;
    let (p1, p2) = (lat1 * r, lat2 * r);
    let (dp, dl) = (p2 - p1, (lon2 - lon1) * r);
    let h = (dp / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    let d = 2.0 * 6371.0 * h.sqrt().min(1.0).asin();
    let y = dl.sin() * p2.cos();
    let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
    let b = (y.atan2(x) / r + 360.0) % 360.0;
    (d, b)
}

/// The receiver's own position, a mode setting ("54.70, 25.30"; empty: unknown).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RefPos(pub Option<(f64, f64)>);

impl RefPos {
    pub const KEY: &'static str = "position";
    pub const LABEL: &'static str = "Receiver position (lat, lon)";

    pub fn text(&self) -> String {
        match self.0 {
            Some((a, b)) => format!("{a:.5}, {b:.5}"),
            None => String::new(),
        }
    }
    /// Parses "lat, lon" (comma, semicolon or space separated); empty clears it.
    pub fn parse(s: &str) -> Result<RefPos> {
        let s = s.trim();
        if s.is_empty() {
            return Ok(RefPos(None));
        }
        let v: Vec<f64> = s
            .split(|c: char| c == ',' || c == ';' || c.is_whitespace())
            .filter(|t| !t.is_empty())
            .map(|t| t.parse::<f64>())
            .collect::<std::result::Result<_, _>>()
            .map_err(|_| Error::Format(format!("not a position: \"{s}\"")))?;
        match v[..] {
            [la, lo]
                if la.is_finite() && lo.is_finite() && la.abs() <= 90.0 && lo.abs() <= 180.0 =>
            {
                Ok(RefPos(Some((la, lo))))
            }
            _ => Err(Error::Format(format!(
                "a position is two numbers, latitude -90..90 and longitude -180..180: \"{s}\""
            ))),
        }
    }
    pub fn param(&self) -> rusty_air_sdr_core::Param {
        rusty_air_sdr_core::Param::text(Self::KEY, Self::LABEL, &self.text())
    }
    /// Distance (km) and bearing (degrees) of a point, when the position is known.
    pub fn range(&self, lat: f64, lon: f64) -> Option<(f64, f64)> {
        self.0.map(|(a, b)| great_circle(a, b, lat, lon))
    }
}

/// "54.68720N" / "25.27970E".
pub fn fmt_lat(v: f64) -> String {
    format!("{:.5}{}", v.abs(), if v < 0.0 { 'S' } else { 'N' })
}
pub fn fmt_lon(v: f64) -> String {
    format!("{:.5}{}", v.abs(), if v < 0.0 { 'W' } else { 'E' })
}

/// "0a1b2c".
pub fn hex_compact(p: &[u8]) -> String {
    p.iter().map(|b| format!("{b:02x}")).collect()
}

/// Mean power of a block, dB (-200 for silence).
pub fn power_db(p: f64) -> f32 {
    (10.0 * (p.max(0.0) + 1e-20).log10()) as f32
}

/// A finite sample (non-finite input becomes 0).
#[inline]
pub fn clean(v: Complex32) -> Complex32 {
    if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e15 && v.im.abs() < 1e15 {
        v
    } else {
        Complex32::new(0.0, 0.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ref_pos_parse() {
        assert_eq!(RefPos::parse("").unwrap(), RefPos(None));
        assert_eq!(
            RefPos::parse(" 54.7, 25.3 ").unwrap(),
            RefPos(Some((54.7, 25.3)))
        );
        assert!(RefPos::parse("91 0").is_err());
        assert!(RefPos::parse("x").is_err());
        assert!(RefPos::parse("1 2 3").is_err());
        assert!(RefPos::parse("NaN 2").is_err());
    }

    #[test]
    fn great_circle_known() {
        let (d, b) = great_circle(54.0, 25.0, 55.0, 25.0);
        assert!((d - 111.19).abs() < 0.1 && b.abs() < 1e-6);
    }
}

/// Test helpers: run a receiver over samples cut in blocks of `block`.
#[cfg(test)]
pub mod testing {
    use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput, TableOut};

    pub fn run(
        rx: &mut dyn Receiver,
        x: &[Complex32],
        block: usize,
    ) -> (Vec<Decode>, Vec<TableOut>) {
        let mut out = RxOutput::default();
        let (mut d, mut t) = (Vec::new(), Vec::new());
        for c in x.chunks(block.max(1)) {
            out.clear();
            rx.process(c, &mut out);
            d.append(&mut out.decodes);
            t.append(&mut out.tables);
        }
        (d, t)
    }

    pub fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
        d.fields
            .iter()
            .find(|f| f.0 == k)
            .map(|f| f.1.as_str())
            .unwrap_or("")
    }

    pub fn summaries(d: &[Decode]) -> Vec<String> {
        d.iter().map(|x| x.summary.clone()).collect()
    }

    /// Random, NaN, huge and empty input must not panic.
    pub fn abuse(rx: &mut dyn Receiver, n: usize) {
        let mut r = super::Rng::new(3);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let x: Vec<Complex32> = (0..n)
            .map(|i| match i % 97 {
                0 => Complex32::new(f32::NAN, 0.0),
                1 => Complex32::new(f32::INFINITY, f32::NEG_INFINITY),
                2 => Complex32::new(1e30, -1e30),
                _ => Complex32::new(r.gauss() as f32, r.gauss() as f32),
            })
            .collect();
        for c in x.chunks(4093) {
            rx.process(c, &mut out);
        }
        let _ = rx.status();
        rx.reset();
        rx.process(&x[..x.len().min(1000)], &mut out);
    }
}
