// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Helpers shared by the modes of this crate: FFTs, a deterministic noise source for the generators and tests,
//! UTC date text, and the pictures (spectrograms, bar charts, line plots as RGBA).

use num_complex::Complex;
use rusty_air_sdr_core::{Complex32, ImageOut};
use rustfft::FftPlanner;
use std::cell::RefCell;
use std::time::{SystemTime, UNIX_EPOCH};

pub type Cd = Complex<f64>;
pub const PI: f64 = std::f64::consts::PI;

thread_local! {
    static PLANNER64: RefCell<FftPlanner<f64>> = RefCell::new(FftPlanner::new());
    static PLANNER32: RefCell<FftPlanner<f32>> = RefCell::new(FftPlanner::new());
}

/// Forward FFT in place, f64.
pub fn fft64(buf: &mut [Cd]) {
    if buf.len() < 2 {
        return;
    }
    let plan = PLANNER64.with(|p| p.borrow_mut().plan_fft_forward(buf.len()));
    plan.process(buf);
}

/// Inverse FFT in place, f64, not normalised.
pub fn ifft64(buf: &mut [Cd]) {
    if buf.len() < 2 {
        return;
    }
    let plan = PLANNER64.with(|p| p.borrow_mut().plan_fft_inverse(buf.len()));
    plan.process(buf);
}

/// A forward FFT plan of a fixed size on f32 with its scratch (no allocation per call).
pub struct Fft32 {
    plan: std::sync::Arc<dyn rustfft::Fft<f32>>,
    scratch: Vec<Complex32>,
}

impl Fft32 {
    pub fn new(n: usize) -> Fft32 {
        let plan = PLANNER32.with(|p| p.borrow_mut().plan_fft_forward(n.max(1)));
        let scratch = vec![Complex32::default(); plan.get_inplace_scratch_len()];
        Fft32 { plan, scratch }
    }
    pub fn len(&self) -> usize {
        self.plan.len()
    }
    pub fn is_empty(&self) -> bool {
        self.plan.len() == 0
    }
    pub fn forward(&mut self, buf: &mut [Complex32]) {
        if buf.len() == self.plan.len() && buf.len() > 1 {
            self.plan.process_with_scratch(buf, &mut self.scratch);
        }
    }
}

impl std::fmt::Debug for Fft32 {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Fft32({})", self.plan.len())
    }
}

pub fn db10(x: f64) -> f64 {
    10.0 * x.max(1e-30).log10()
}

/// Median (upper middle) of a copy; `empty` for an empty slice.
pub fn median(v: &[f64], empty: f64) -> f64 {
    if v.is_empty() {
        return empty;
    }
    let mut t = v.to_vec();
    let m = t.len() / 2;
    t.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
    t[m]
}

pub fn median_f32(v: &[f32]) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let mut t = v.to_vec();
    let m = t.len() / 2;
    t.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
    t[m]
}

/// A sample with NaN, infinity or an absurd value replaced by 0 (receivers call it on their input).
pub fn clean(x: Complex32) -> Complex32 {
    if x.re.is_finite() && x.im.is_finite() && x.re.abs() < 1e15 && x.im.abs() < 1e15 {
        x
    } else {
        Complex32::new(0.0, 0.0)
    }
}

/// A finite value or the fallback.
pub fn fin(x: f64, fallback: f64) -> f64 {
    if x.is_finite() { x } else { fallback }
}

/// xorshift64 with Box-Muller: the deterministic noise source of the generators and the tests.
#[derive(Clone, Debug)]
pub struct Rng {
    s: u64,
    spare: Option<f64>,
}

impl Rng {
    pub fn new(seed: u64) -> Rng {
        let mut r = Rng {
            s: 0x9E37_79B9_7F4A_7C15u64 ^ seed.wrapping_mul(0xD1B5_4A32_D192_ED03),
            spare: None,
        };
        if r.s == 0 {
            r.s = 1;
        }
        for _ in 0..4 {
            r.next_u64();
        }
        r
    }
    pub fn next_u64(&mut self) -> u64 {
        self.s ^= self.s << 13;
        self.s ^= self.s >> 7;
        self.s ^= self.s << 17;
        self.s
    }
    /// Uniform in (0, 1).
    pub fn uni(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / 9_007_199_254_740_992.0
    }
    /// Standard normal.
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u = self.uni();
        let v = self.uni();
        let r = (-2.0 * u.ln()).sqrt();
        self.spare = Some(r * (2.0 * PI * v).sin());
        r * (2.0 * PI * v).cos()
    }
    /// Exponential with this rate (mean 1 / rate).
    pub fn exp(&mut self, rate: f64) -> f64 {
        -self.uni().ln() / rate.max(1e-12)
    }
    /// Complex Gaussian noise with this rms (both parts together).
    pub fn cgauss(&mut self, rms: f64) -> Complex32 {
        let s = rms / 2f64.sqrt();
        Complex32::new((s * self.gauss()) as f32, (s * self.gauss()) as f32)
    }
}

// ---------------------------------------------------------------------------------------------- time
/// UTC seconds now.
pub fn now_utc() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0)
}

/// (year, month, day) of a UTC second (proleptic Gregorian; days from civil, H. Hinnant).
pub fn civil(utc: i64) -> (i64, u32, u32) {
    let z = utc.div_euclid(86400) + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// "YYYY-MM-DD HH:MM:SS" of a UTC second.
pub fn utc_text(utc: i64) -> String {
    let (y, m, d) = civil(utc);
    let s = utc.rem_euclid(86400);
    format!(
        "{y:04}-{m:02}-{d:02} {:02}:{:02}:{:02}",
        s / 3600,
        s / 60 % 60,
        s % 60
    )
}

/// "HH:MM:SS.ffffff" of a time in nanoseconds since 1970.
pub fn utc_ns_text(ns: i64) -> String {
    let s = ns.div_euclid(1_000_000_000);
    let f = ns.rem_euclid(1_000_000_000) / 1000;
    format!("{}.{f:06}", utc_text(s))
}

// ---------------------------------------------------------------------------------------------- pictures
/// A dark blue -> cyan -> yellow -> white colour map, v in 0 ..= 1.
pub fn colour(v: f64) -> [u8; 3] {
    let v = if v.is_finite() {
        v.clamp(0.0, 1.0)
    } else {
        0.0
    };
    const STOPS: [(f64, [f64; 3]); 5] = [
        (0.0, [8.0, 10.0, 30.0]),
        (0.3, [20.0, 60.0, 160.0]),
        (0.55, [30.0, 190.0, 200.0]),
        (0.8, [250.0, 220.0, 60.0]),
        (1.0, [255.0, 255.0, 255.0]),
    ];
    for w in STOPS.windows(2) {
        let (a, ca) = w[0];
        let (b, cb) = w[1];
        if v <= b {
            let u = (v - a) / (b - a);
            return [
                (ca[0] + u * (cb[0] - ca[0])) as u8,
                (ca[1] + u * (cb[1] - ca[1])) as u8,
                (ca[2] + u * (cb[2] - ca[2])) as u8,
            ];
        }
    }
    [255, 255, 255]
}

/// A picture of a grid of values (`w` x `h`, row by row, row 0 at the top) mapped lo ..= hi onto the colour map;
/// NaN cells are drawn dark grey.
pub fn grid_image(
    key: &str,
    title: &str,
    vals: &[f32],
    w: usize,
    h: usize,
    lo: f32,
    hi: f32,
) -> Option<ImageOut> {
    if w == 0 || h == 0 || vals.len() != w * h {
        return None;
    }
    let span = (hi - lo).max(1e-6);
    let mut rgba = Vec::with_capacity(w * h * 4);
    for &v in vals {
        let c = if v.is_finite() {
            colour(f64::from((v - lo) / span))
        } else {
            [40, 40, 44]
        };
        rgba.extend_from_slice(&[c[0], c[1], c[2], 255]);
    }
    Some(ImageOut {
        key: key.into(),
        title: title.into(),
        width: w as u32,
        height: h as u32,
        rgba,
        partial: true,
    })
}

const PLOT_COLOURS: [[u8; 3]; 4] = [
    [90, 200, 250],
    [250, 190, 60],
    [140, 230, 120],
    [240, 110, 140],
];

/// A bar chart of non-negative counts (one bar per value, oldest left), `w` x `h` pixels.
pub fn bar_chart(key: &str, title: &str, vals: &[f64], w: usize, h: usize) -> Option<ImageOut> {
    let (w, h) = (w.clamp(16, 2048), h.clamp(16, 2048));
    if vals.is_empty() {
        return None;
    }
    let top = vals
        .iter()
        .copied()
        .filter(|v| v.is_finite())
        .fold(0.0f64, f64::max)
        .max(1.0);
    let mut rgba = vec![0u8; w * h * 4];
    for p in rgba.chunks_mut(4) {
        p.copy_from_slice(&[14, 16, 24, 255]);
    }
    let n = vals.len();
    for x in 0..w {
        let i = (x * n / w).min(n - 1);
        let v = if vals[i].is_finite() { vals[i] } else { 0.0 };
        // a one-pixel gap between bars when they are wide enough
        if w / n >= 3 && (x + 1) * n / w != i && (x * n).is_multiple_of(w) {
            continue;
        }
        let bh = ((v / top).clamp(0.0, 1.0) * (h - 1) as f64).round() as usize;
        for y in (h - bh)..h {
            let k = (y * w + x) * 4;
            rgba[k..k + 3].copy_from_slice(&PLOT_COLOURS[0]);
        }
    }
    Some(ImageOut {
        key: key.into(),
        title: format!("{title} (top {top:.0})"),
        width: w as u32,
        height: h as u32,
        rgba,
        partial: true,
    })
}

/// A line plot of one or more series on a common y scale (x = index stretched to the width). Non-finite values
/// are gaps. A thin grey line marks y = 0 when it is in range.
pub fn line_plot(
    key: &str,
    title: &str,
    series: &[&[f32]],
    w: usize,
    h: usize,
) -> Option<ImageOut> {
    let (w, h) = (w.clamp(16, 2048), h.clamp(16, 2048));
    let mut lo = f32::INFINITY;
    let mut hi = f32::NEG_INFINITY;
    let mut longest = 0;
    for s in series {
        longest = longest.max(s.len());
        for &v in s.iter() {
            if v.is_finite() {
                lo = lo.min(v);
                hi = hi.max(v);
            }
        }
    }
    if longest == 0 || !lo.is_finite() {
        return None;
    }
    if hi - lo < 1e-9 {
        hi = lo + 1.0;
        lo -= 1.0;
    }
    let pad = 0.05 * (hi - lo);
    let (lo, hi) = (lo - pad, hi + pad);
    let mut rgba = vec![0u8; w * h * 4];
    for p in rgba.chunks_mut(4) {
        p.copy_from_slice(&[14, 16, 24, 255]);
    }
    let ypix = |v: f32| -> usize {
        let u = ((v - lo) / (hi - lo)).clamp(0.0, 1.0);
        ((1.0 - u) * (h - 1) as f32).round() as usize
    };
    let put = |rgba: &mut [u8], x: usize, y: usize, c: [u8; 3]| {
        let i = (y.min(h - 1) * w + x.min(w - 1)) * 4;
        rgba[i..i + 3].copy_from_slice(&c);
    };
    if lo < 0.0 && hi > 0.0 {
        let y0 = ypix(0.0);
        for x in 0..w {
            put(&mut rgba, x, y0, [70, 74, 84]);
        }
    }
    for (si, s) in series.iter().enumerate() {
        let c = PLOT_COLOURS[si % PLOT_COLOURS.len()];
        let n = s.len();
        if n == 0 {
            continue;
        }
        let mut prev: Option<usize> = None;
        for x in 0..w {
            let i = if longest <= 1 {
                0
            } else {
                x * (longest - 1) / (w - 1).max(1)
            };
            if i >= n || !s[i].is_finite() {
                prev = None;
                continue;
            }
            let y = ypix(s[i]);
            let (a, b) = match prev {
                Some(p) => (p.min(y), p.max(y)),
                None => (y, y),
            };
            for yy in a..=b {
                put(&mut rgba, x, yy, c);
            }
            prev = Some(y);
        }
    }
    Some(ImageOut {
        key: key.into(),
        title: format!("{title} ({lo:.3} .. {hi:.3})"),
        width: w as u32,
        height: h as u32,
        rgba,
        partial: true,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn civil_dates() {
        assert_eq!(civil(0), (1970, 1, 1));
        assert_eq!(civil(951_782_400), (2000, 2, 29));
        assert_eq!(civil(-1), (1969, 12, 31));
        assert_eq!(utc_text(86399), "1970-01-01 23:59:59");
    }

    #[test]
    fn pictures_are_valid() {
        assert!(
            bar_chart("a", "a", &[0.0, 3.0, f64::NAN], 100, 40)
                .unwrap()
                .is_valid()
        );
        assert!(bar_chart("a", "a", &[], 100, 40).is_none());
        let s = [1.0f32, f32::NAN, 2.0];
        assert!(line_plot("b", "b", &[&s], 64, 32).unwrap().is_valid());
        assert!(
            grid_image("c", "c", &[0.0, f32::NAN], 2, 1, 0.0, 1.0)
                .unwrap()
                .is_valid()
        );
        assert!(grid_image("c", "c", &[0.0], 2, 1, 0.0, 1.0).is_none());
    }

    #[test]
    fn rng_is_deterministic() {
        let mut a = Rng::new(5);
        let mut b = Rng::new(5);
        for _ in 0..10 {
            assert_eq!(a.gauss().to_bits(), b.gauss().to_bits());
        }
        let m: f64 = (0..20000).map(|_| a.gauss().powi(2)).sum::<f64>() / 20000.0;
        assert!((m - 1.0).abs() < 0.05, "{m}");
    }
}
