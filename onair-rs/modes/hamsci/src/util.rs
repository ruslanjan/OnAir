// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Helpers shared by the ham science modes: an FFT on f64, the noise source of the C++ tests and generators, the
//! Fano decoder of the K = 32 rate 1/2 code (PI4), Morse tables (QRSS / DFCW) and the pictures (spectrograms and line
//! plots as RGBA). Port of core/src/hamsci/hamsci_int.h plus new picture code.

use num_complex::Complex;
use onair_core::ImageOut;
use rustfft::FftPlanner;
use std::cell::RefCell;

pub type Cd = Complex<f64>;
pub const PI: f64 = std::f64::consts::PI;

thread_local! {
    static PLANNER: RefCell<FftPlanner<f64>> = RefCell::new(FftPlanner::new());
}

/// Forward FFT in place (any length; the C++ used powers of two).
pub fn fft(buf: &mut [Cd]) {
    if buf.len() < 2 {
        return;
    }
    let plan = PLANNER.with(|p| p.borrow_mut().plan_fft_forward(buf.len()));
    plan.process(buf);
}

/// Inverse FFT in place, not normalised.
pub fn ifft(buf: &mut [Cd]) {
    if buf.len() < 2 {
        return;
    }
    let plan = PLANNER.with(|p| p.borrow_mut().plan_fft_inverse(buf.len()));
    plan.process(buf);
}

pub fn next_pow2(n: usize) -> usize {
    n.max(1).next_power_of_two()
}

/// Hann window of n points, centred samples ((i + 0.5) / n).
pub fn hann(n: usize) -> Vec<f64> {
    (0..n)
        .map(|i| 0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos())
        .collect()
}

pub fn db10(x: f64) -> f64 {
    10.0 * x.max(1e-30).log10()
}

/// Median (upper middle) of a copy; 0 for an empty slice.
pub fn median(v: &[f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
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

/// Replaces non-finite and absurd samples by 0 (receivers call it on their input).
pub fn clean(x: f32) -> f32 {
    if x.is_finite() && x.abs() < 1e15 {
        x
    } else {
        0.0
    }
}

/// xorshift + Box-Muller (the C++ `detail::Rng`, same sequence).
#[derive(Clone, Debug)]
pub struct Rng {
    s: u64,
}

impl Rng {
    pub fn new(seed: u32) -> Rng {
        let mut r = Rng {
            s: 0x9E37_79B9_7F4A_7C15u64 ^ (u64::from(seed).wrapping_mul(0xD1B5_4A32_D192_ED03)),
        };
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
    pub fn gauss(&mut self) -> f64 {
        let u = self.uni();
        let v = self.uni();
        (-2.0 * u.ln()).sqrt() * (2.0 * PI * v).cos()
    }
}

// ---------------------------------------------------------------------------------------------- K = 32 code
const POLY1: u32 = 0xF2D0_5351;
const POLY2: u32 = 0xE461_3C47;

pub fn parity(x: u32) -> usize {
    (x.count_ones() & 1) as usize
}

/// The two coded bits of the register state.
pub fn conv_bits(reg: u32) -> (u8, u8) {
    (parity(reg & POLY1) as u8, parity(reg & POLY2) as u8)
}

#[derive(Clone, Copy, Default)]
struct Node {
    enc: u32,
    gamma: i32,
    tm: [i32; 2],
    i: usize,
}

/// Fano sequential decoder (after P. Karn's fano.c as used in WSJT; the same as modes/wsjt/src/conv.rs and
/// hamsci_int.h): `n_bits` input bits of which the first `n_data` are free and the rest a zero tail; `llr` holds
/// 2 * n_bits values, positive = the coded bit is 1. Returns the data bits (one per byte) or None when the cycle
/// budget runs out.
pub fn fano(llr: &[f32], n_bits: usize, n_data: usize, max_cycles: u64) -> Option<Vec<u8>> {
    if llr.len() < 2 * n_bits || n_data > n_bits || n_bits == 0 {
        return None;
    }
    let met = |l: f32, bit: usize| -> i32 {
        let x = if bit != 0 { l } else { -l };
        let x = if x.is_finite() {
            x.clamp(-20.0, 20.0)
        } else {
            0.0
        };
        let p = 1.0 / (1.0 + (-x).exp());
        (8.0 * ((2.0 * f64::from(p.max(1e-6))).log2() - 0.5)).round() as i32
    };
    let m: Vec<[i32; 2]> = llr[..2 * n_bits]
        .iter()
        .map(|&l| [met(l, 0), met(l, 1)])
        .collect();
    let branch = |k: usize, state: u32| {
        m[2 * k][parity(state & POLY1)] + m[2 * k + 1][parity(state & POLY2)]
    };
    let mut nodes = vec![Node::default(); n_bits + 1];
    let fill = |nodes: &mut [Node], k: usize| {
        let s0 = nodes[k].enc;
        let m0 = branch(k, s0);
        if k >= n_data {
            nodes[k].tm = [m0, 0];
            return;
        }
        let m1 = branch(k, s0 | 1);
        if m0 >= m1 {
            nodes[k].tm = [m0, m1];
        } else {
            nodes[k].tm = [m1, m0];
            nodes[k].enc |= 1;
        }
    };
    const DELTA: i32 = 16;
    let mut t = 0i32;
    fill(&mut nodes, 0);
    let mut np = 0usize;
    let mut done = false;
    for _ in 0..max_cycles {
        let n = nodes[np];
        let ng = n.gamma + n.tm[n.i];
        if ng >= t {
            if n.gamma < t + DELTA {
                while ng >= t + DELTA {
                    t += DELTA;
                }
            }
            nodes[np + 1].gamma = ng;
            nodes[np + 1].enc = n.enc << 1;
            np += 1;
            if np == n_bits {
                done = true;
                break;
            }
            fill(&mut nodes, np);
            nodes[np].i = 0;
            continue;
        }
        loop {
            if np == 0 || nodes[np - 1].gamma < t {
                t -= DELTA;
                if nodes[np].i != 0 {
                    nodes[np].i = 0;
                    nodes[np].enc ^= 1;
                }
                break;
            }
            np -= 1;
            if np < n_data && nodes[np].i != 1 {
                nodes[np].i += 1;
                nodes[np].enc ^= 1;
                break;
            }
        }
    }
    if !done {
        return None;
    }
    Some((0..n_data).map(|k| (nodes[k].enc & 1) as u8).collect())
}

// ---------------------------------------------------------------------------------------------- Morse
/// International Morse: (text, code). Prosigns as two letters in angle brackets.
pub const MORSE: &[(&str, &str)] = &[
    ("A", ".-"),
    ("B", "-..."),
    ("C", "-.-."),
    ("D", "-.."),
    ("E", "."),
    ("F", "..-."),
    ("G", "--."),
    ("H", "...."),
    ("I", ".."),
    ("J", ".---"),
    ("K", "-.-"),
    ("L", ".-.."),
    ("M", "--"),
    ("N", "-."),
    ("O", "---"),
    ("P", ".--."),
    ("Q", "--.-"),
    ("R", ".-."),
    ("S", "..."),
    ("T", "-"),
    ("U", "..-"),
    ("V", "...-"),
    ("W", ".--"),
    ("X", "-..-"),
    ("Y", "-.--"),
    ("Z", "--.."),
    ("0", "-----"),
    ("1", ".----"),
    ("2", "..---"),
    ("3", "...--"),
    ("4", "....-"),
    ("5", "....."),
    ("6", "-...."),
    ("7", "--..."),
    ("8", "---.."),
    ("9", "----."),
    (".", ".-.-.-"),
    (",", "--..--"),
    ("?", "..--.."),
    ("/", "-..-."),
    ("=", "-...-"),
    ("+", ".-.-."),
    ("-", "-....-"),
    ("'", ".----."),
    ("(", "-.--."),
    (")", "-.--.-"),
    (":", "---..."),
    ("@", ".--.-."),
    ("<SK>", "...-.-"),
    ("<AR>", ".-.-."),
];

pub fn morse_decode(code: &str) -> Option<&'static str> {
    MORSE.iter().find(|(_, c)| *c == code).map(|(t, _)| *t)
}

pub fn morse_encode(sym: &str) -> Option<&'static str> {
    MORSE.iter().find(|(t, _)| *t == sym).map(|(_, c)| *c)
}

/// Text -> tokens: letters (upper case), prosigns `<..>`, and " " for each word gap (runs collapsed).
pub fn morse_tokens(text: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    let up = text.to_uppercase();
    let mut it = up.chars().peekable();
    while let Some(c) = it.next() {
        if c.is_whitespace() {
            if !out.is_empty() && out.last().map(|s| s != " ").unwrap_or(false) {
                out.push(" ".into());
            }
            continue;
        }
        if c == '<' {
            let mut s = String::from("<");
            for d in it.by_ref() {
                s.push(d);
                if d == '>' {
                    break;
                }
            }
            if morse_encode(&s).is_some() {
                out.push(s);
            }
            continue;
        }
        let s = c.to_string();
        if morse_encode(&s).is_some() {
            out.push(s);
        }
    }
    while out.last().map(|s| s == " ").unwrap_or(false) {
        out.pop();
    }
    out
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

/// A spectrogram picture: `rows` (oldest first), each a row of values; time runs downwards, newest at the bottom.
/// Values are mapped lo ..= hi onto the colour map. Every row is stretched to the width of the longest one.
pub fn spectrogram(
    key: &str,
    title: &str,
    rows: &[Vec<f32>],
    lo: f32,
    hi: f32,
) -> Option<ImageOut> {
    let w = rows.iter().map(|r| r.len()).max()?;
    if w == 0 || rows.is_empty() {
        return None;
    }
    let h = rows.len();
    let span = (hi - lo).max(1e-6);
    let mut rgba = Vec::with_capacity(w * h * 4);
    for r in rows {
        for x in 0..w {
            let v = if r.is_empty() {
                lo
            } else {
                r[(x * r.len() / w).min(r.len() - 1)]
            };
            let c = colour(f64::from((v - lo) / span));
            rgba.extend_from_slice(&[c[0], c[1], c[2], 255]);
        }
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

/// A line plot of one or more series on a common y scale (x = sample index, stretched to the width). Non-finite
/// values are gaps. A thin grey line marks y = 0 when it is in range.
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
    if hi - lo < 1e-6 {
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
        title: format!("{title} ({lo:.2} .. {hi:.2})"),
        width: w as u32,
        height: h as u32,
        rgba,
        partial: true,
    })
}

/// Test helpers shared by the module tests.
#[cfg(test)]
pub mod testutil {
    use super::Rng;

    /// Adds white noise so that the SNR in `bw_hz` is `snr_db` for a real signal of mean power `sig_power`
    /// (the C++ `addNoiseSnr`).
    pub fn add_noise_snr(
        x: &mut [f32],
        fs: f64,
        snr_db: f64,
        bw_hz: f64,
        seed: u32,
        sig_power: f64,
    ) {
        let mut r = Rng::new(seed);
        let sg = (sig_power / 10f64.powf(snr_db / 10.0) * (fs / 2.0) / bw_hz).sqrt();
        for v in x.iter_mut() {
            *v = (f64::from(*v) + sg * r.gauss()) as f32;
        }
    }

    pub fn noise_only(n: usize, sigma: f64, seed: u32) -> Vec<f32> {
        let mut r = Rng::new(seed);
        (0..n).map(|_| (sigma * r.gauss()) as f32).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fano_round_trip() {
        let data: Vec<u8> = (0..42).map(|i| ((i * 7 + 3) % 5 == 0) as u8).collect();
        let mut reg = 0u32;
        let mut llr = Vec::new();
        for i in 0..73 {
            let b = if i < 42 { data[i] } else { 0 };
            reg = (reg << 1) | u32::from(b);
            let (p, q) = conv_bits(reg);
            llr.push(if p == 1 { 3.0 } else { -3.0 });
            llr.push(if q == 1 { 3.0 } else { -3.0 });
        }
        assert_eq!(fano(&llr, 73, 42, 100_000).unwrap(), data);
        assert!(fano(&llr[..10], 73, 42, 100).is_none());
    }

    #[test]
    fn morse_and_pictures() {
        assert_eq!(
            morse_tokens("cq  de <SK>"),
            vec!["C", "Q", " ", "D", "E", " ", "<SK>"]
        );
        assert_eq!(morse_decode("-.-."), Some("C"));
        let img = spectrogram("k", "t", &[vec![0.0, 1.0], vec![2.0]], 0.0, 2.0).unwrap();
        assert!(img.is_valid());
        let p = line_plot("p", "t", &[&[1.0, f32::NAN, 3.0]], 50, 20).unwrap();
        assert!(p.is_valid());
        assert!(line_plot("p", "t", &[&[]], 50, 20).is_none());
    }
}
