// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Shared pieces of the modes of this crate: deterministic random numbers, a cached FFT, Morse, Maidenhead and
//! great-circle helpers, and a small test harness.

use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// Deterministic random numbers (xorshift64, as the C++ test signals), with a Box-Muller normal.
#[derive(Debug, Clone)]
pub struct Rng {
    s: u64,
    spare: Option<f64>,
}

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng {
            s: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15).wrapping_add(1) | 1,
            spare: None,
        }
    }
    pub fn next_u64(&mut self) -> u64 {
        self.s ^= self.s << 13;
        self.s ^= self.s >> 7;
        self.s ^= self.s << 17;
        self.s
    }
    /// Uniform in (0, 1).
    pub fn uni(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) * (1.0 / 9_007_199_254_740_992.0)
    }
    /// Standard normal.
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u = self.uni();
        let v = self.uni();
        let r = (-2.0 * u.ln()).sqrt();
        let a = std::f64::consts::TAU * v;
        self.spare = Some(r * a.sin());
        r * a.cos()
    }
    /// Below `n` (n > 0).
    pub fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n.max(1)
    }
}

/// A complex FFT of a fixed size (forward or inverse, not normalised).
#[derive(Clone)]
pub struct FftPlan {
    fft: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
}

impl FftPlan {
    pub fn new(n: usize) -> FftPlan {
        let fft = FftPlanner::new().plan_fft_forward(n.max(1));
        let scratch = vec![Complex32::default(); fft.get_inplace_scratch_len()];
        FftPlan { fft, scratch }
    }
    pub fn len(&self) -> usize {
        self.fft.len()
    }
    pub fn is_empty(&self) -> bool {
        self.fft.len() == 0
    }
    /// In place; `buf` must be `len()` long (else nothing happens).
    pub fn run(&mut self, buf: &mut [Complex32]) {
        if buf.len() == self.fft.len() {
            self.fft.process_with_scratch(buf, &mut self.scratch);
        }
    }
}

impl std::fmt::Debug for FftPlan {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "FftPlan({})", self.fft.len())
    }
}

/// A double precision complex FFT (forward or inverse; the inverse is divided by n).
#[derive(Clone)]
pub struct FftD {
    fwd: Arc<dyn Fft<f64>>,
    inv: Arc<dyn Fft<f64>>,
}

pub type Cd = num_complex::Complex<f64>;

impl FftD {
    pub fn new(n: usize) -> FftD {
        let mut p = FftPlanner::new();
        FftD {
            fwd: p.plan_fft_forward(n.max(1)),
            inv: p.plan_fft_inverse(n.max(1)),
        }
    }
    pub fn forward(&self, buf: &mut [Cd]) {
        if buf.len() == self.fwd.len() {
            self.fwd.process(buf);
        }
    }
    pub fn inverse(&self, buf: &mut [Cd]) {
        if buf.len() == self.inv.len() {
            self.inv.process(buf);
            let k = 1.0 / buf.len().max(1) as f64;
            for v in buf.iter_mut() {
                *v *= k;
            }
        }
    }
}

/// A non-finite or absurd sample becomes 0.
#[inline]
pub fn clean(x: Complex32) -> Complex32 {
    if x.re.is_finite() && x.im.is_finite() && x.re.abs() < 1e15 && x.im.abs() < 1e15 {
        x
    } else {
        Complex32::default()
    }
}

/// The Morse of A-Z and 0-9 ("" for anything else).
pub fn morse(c: char) -> &'static str {
    const L: [&str; 26] = [
        ".-", "-...", "-.-.", "-..", ".", "..-.", "--.", "....", "..", ".---", "-.-", ".-..", "--",
        "-.", "---", ".--.", "--.-", ".-.", "...", "-", "..-", "...-", ".--", "-..-", "-.--",
        "--..",
    ];
    const D: [&str; 10] = [
        "-----", ".----", "..---", "...--", "....-", ".....", "-....", "--...", "---..", "----.",
    ];
    let c = c.to_ascii_uppercase();
    if c.is_ascii_uppercase() {
        L[(c as u8 - b'A') as usize]
    } else if c.is_ascii_digit() {
        D[(c as u8 - b'0') as usize]
    } else {
        ""
    }
}

/// On / off keying of a text: dot 1 unit, dash 3, 1 unit between elements, 3 between characters.
pub fn morse_pattern(text: &str, unit: f64, p: &mut Vec<(bool, f64)>) {
    for c in text.chars() {
        let m = morse(c).as_bytes();
        for (i, e) in m.iter().enumerate() {
            p.push((true, if *e == b'.' { 1.0 } else { 3.0 } * unit));
            p.push((false, if i + 1 < m.len() { 1.0 } else { 3.0 } * unit));
        }
    }
}

/// Centre of a Maidenhead square (2, 4, 6 or 8 characters), (lat, lon) in degrees.
pub fn from_maidenhead(s: &str) -> Option<(f64, f64)> {
    let l: Vec<u8> = s
        .chars()
        .filter(|c| !c.is_whitespace())
        .map(|c| c.to_ascii_uppercase() as u8)
        .collect();
    if ![2, 4, 6, 8].contains(&l.len()) {
        return None;
    }
    let (mut lon, mut lat, mut w, mut h) = (-180.0, -90.0, 20.0, 10.0);
    for (lvl, pair) in l.chunks(2).enumerate() {
        let (a, b) = (pair[0], pair[1]);
        let ok = match lvl {
            0 => (b'A'..=b'R').contains(&a) && (b'A'..=b'R').contains(&b),
            2 => (b'A'..=b'X').contains(&a) && (b'A'..=b'X').contains(&b),
            _ => a.is_ascii_digit() && b.is_ascii_digit(),
        };
        if !ok {
            return None;
        }
        let (x, y) = if lvl % 2 == 1 {
            ((a - b'0') as f64, (b - b'0') as f64)
        } else {
            ((a - b'A') as f64, (b - b'A') as f64)
        };
        if lvl > 0 {
            let d = if lvl == 2 { 24.0 } else { 10.0 };
            w /= d;
            h /= d;
        }
        lon += x * w;
        lat += y * h;
    }
    Some((lat + h / 2.0, lon + w / 2.0))
}

/// Great-circle distance (km) and initial bearing (degrees from north) from point 1 to point 2.
pub fn great_circle(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> (f64, f64) {
    let (p1, p2) = (lat1.to_radians(), lat2.to_radians());
    let dl = (lon2 - lon1).to_radians();
    let a = ((p2 - p1) / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    let d = 2.0 * 6371.0 * a.sqrt().min(1.0).asin();
    let y = dl.sin() * p2.cos();
    let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
    let b = (y.atan2(x).to_degrees() + 360.0) % 360.0;
    (d, b)
}

/// UTC seconds of the computer clock.
pub fn now_utc() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// "HH:MM:SS" of UTC seconds.
pub fn hms(t: f64) -> String {
    if !t.is_finite() || t < 0.0 {
        return "-".into();
    }
    let s = t.rem_euclid(86_400.0) as u64;
    format!("{:02}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60)
}

/// Text of a number with `d` decimals, "-" when not finite.
pub fn fmt_f(v: f64, d: usize) -> String {
    if v.is_finite() {
        format!("{v:.d$}")
    } else {
        "-".into()
    }
}

/// Feeds `x` to `rx` in blocks of `block`, collecting the decodes' summaries (tests).
pub fn feed_blocks(
    rx: &mut dyn Receiver,
    x: &[Complex32],
    block: usize,
    out: &mut Vec<String>,
) -> RxOutput {
    let mut last = RxOutput::default();
    let mut o = RxOutput::default();
    for c in x.chunks(block.max(1)) {
        o.clear();
        rx.process(c, &mut o);
        out.extend(o.decodes.iter().map(|d| d.summary.clone()));
        if !o.tables.is_empty() {
            last.tables = std::mem::take(&mut o.tables);
        }
        last.text.append(&mut o.text);
    }
    last
}

/// Random, NaN, empty and huge input: no panic (tests).
pub fn abuse(rx: &mut dyn Receiver) {
    let mut out = RxOutput::default();
    let mut rng = Rng::new(99);
    let junk: Vec<Complex32> = (0..20_000)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    rx.process(&junk, &mut out);
    rx.process(&[], &mut out);
    rx.process(&[Complex32::new(f32::NAN, f32::INFINITY); 3000], &mut out);
    rx.process(&[Complex32::new(1e30, -1e30); 3000], &mut out);
    rx.process(&vec![Complex32::new(1.0, 0.0); 50_000], &mut out);
    let _ = rx.status();
    for p in rx.params() {
        let _ = rx.set_param(&p.key, "garbage");
        let _ = rx.set_param(&p.key, &p.value);
    }
    rx.reset();
    rx.process(&junk, &mut out);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maidenhead_and_distance() {
        let (la, lo) = from_maidenhead("JO").unwrap();
        assert_eq!((la, lo), (55.0, 10.0));
        let (la, lo) = from_maidenhead("FN30as").unwrap();
        assert!(
            (la - 40.77).abs() < 0.05 && (lo + 73.96).abs() < 0.05,
            "{la} {lo}"
        );
        assert!(from_maidenhead("ZZ").is_none() && from_maidenhead("A").is_none());
        let (d, b) = great_circle(0.0, 0.0, 0.0, 90.0);
        assert!((d - 10_007.5).abs() < 5.0 && (b - 90.0).abs() < 1e-6);
    }

    #[test]
    fn morse_table() {
        assert_eq!(morse('d'), "-..");
        assert_eq!(morse('5'), ".....");
        assert_eq!(morse('/'), "");
        let mut p = Vec::new();
        morse_pattern("E", 1.0, &mut p);
        assert_eq!(p, vec![(true, 1.0), (false, 3.0)]);
    }
}
