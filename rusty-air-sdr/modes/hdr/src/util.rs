// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by the modes of this crate: a deterministic noise source for the generators and tests, a windowed-sinc
//! low-pass design, and audio block appending.

use rusty_air_sdr_core::{AudioBlock, Complex32, RxOutput};

/// Deterministic Gaussian noise (xorshift64 + Box-Muller).
#[derive(Debug, Clone)]
pub struct Noise(u64);

impl Noise {
    pub fn new(seed: u64) -> Self {
        Noise(seed.max(1))
    }
    pub fn uni(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> f32 {
        let (a, b) = (self.uni(), self.uni());
        ((-2.0 * a.ln()).sqrt() * (std::f64::consts::TAU * b).cos()) as f32
    }
    /// Adds complex white noise with standard deviation `sigma` per component.
    pub fn add(&mut self, x: &mut [Complex32], sigma: f32) {
        if sigma <= 0.0 || !sigma.is_finite() {
            return;
        }
        for v in x {
            *v += Complex32::new(self.gauss() * sigma, self.gauss() * sigma);
        }
    }
    pub fn byte(&mut self) -> u8 {
        (self.uni() * 256.0) as u8
    }
}

fn bessel_i0(x: f64) -> f64 {
    let mut s = 1.0;
    let mut t = 1.0;
    for k in 1..50 {
        t *= (x / (2.0 * k as f64)).powi(2);
        s += t;
        if t < 1e-12 * s {
            break;
        }
    }
    s
}

/// Kaiser-windowed sinc low-pass: `n` taps, cut-off `fc` in cycles per sample, unity DC gain.
pub fn kaiser_lowpass(n: usize, fc: f64, beta: f64) -> Vec<f32> {
    let n = n.max(1);
    let m = (n - 1) as f64 / 2.0;
    let mut h: Vec<f64> = (0..n)
        .map(|i| {
            let t = i as f64 - m;
            let s = if t == 0.0 {
                2.0 * fc
            } else {
                (2.0 * std::f64::consts::PI * fc * t).sin() / (std::f64::consts::PI * t)
            };
            let r = if m > 0.0 { t / m } else { 0.0 };
            s * bessel_i0(beta * (1.0 - r * r).max(0.0).sqrt()) / bessel_i0(beta)
        })
        .collect();
    let sum: f64 = h.iter().sum();
    if sum.abs() > 1e-12 {
        for v in &mut h {
            *v /= sum;
        }
    }
    h.into_iter().map(|v| v as f32).collect()
}

/// Appends audio to the output block (creating it, or replacing one of another shape).
pub fn push_audio(out: &mut RxOutput, rate: u32, channels: u16, samples: &[f32]) {
    if samples.is_empty() {
        return;
    }
    match out.audio.as_mut() {
        Some(b) if b.rate == rate && b.channels == channels => b.samples.extend_from_slice(samples),
        _ => {
            out.audio = Some(AudioBlock {
                rate,
                channels,
                samples: samples.to_vec(),
            })
        }
    }
}

/// A finite sample, or zero.
#[inline]
pub fn clean(v: Complex32) -> Complex32 {
    if v.re.is_finite() && v.im.is_finite() {
        Complex32::new(v.re.clamp(-1e3, 1e3), v.im.clamp(-1e3, 1e3))
    } else {
        Complex32::new(0.0, 0.0)
    }
}

/// Decode a picture (PNG or JPEG) to (width, height, RGBA). Pictures larger than 4096 x 4096 are refused.
pub fn decode_image(b: &[u8]) -> Option<(u32, u32, Vec<u8>)> {
    if b.starts_with(&[0x89, b'P', b'N', b'G']) {
        let mut dec = png::Decoder::new(std::io::Cursor::new(b));
        dec.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
        let mut r = dec.read_info().ok()?;
        let (w, h) = (r.info().width, r.info().height);
        if w == 0 || h == 0 || w > 4096 || h > 4096 {
            return None;
        }
        let mut buf = vec![0u8; r.output_buffer_size()?];
        let fi = r.next_frame(&mut buf).ok()?;
        let px = &buf[..fi.buffer_size()];
        let mut rgba = Vec::with_capacity((w * h * 4) as usize);
        match fi.color_type {
            png::ColorType::Rgb => px
                .chunks_exact(3)
                .for_each(|c| rgba.extend_from_slice(&[c[0], c[1], c[2], 255])),
            png::ColorType::Rgba => rgba.extend_from_slice(px),
            png::ColorType::Grayscale => px
                .iter()
                .for_each(|&g| rgba.extend_from_slice(&[g, g, g, 255])),
            png::ColorType::GrayscaleAlpha => px
                .chunks_exact(2)
                .for_each(|c| rgba.extend_from_slice(&[c[0], c[0], c[0], c[1]])),
            png::ColorType::Indexed => return None,
        }
        return (rgba.len() == (w * h * 4) as usize).then_some((w, h, rgba));
    }
    if b.starts_with(&[0xFF, 0xD8]) {
        let mut d = jpeg_decoder::Decoder::new(std::io::Cursor::new(b));
        d.read_info().ok()?;
        let info = d.info()?;
        let (w, h) = (info.width as u32, info.height as u32);
        if w == 0 || h == 0 || w > 4096 || h > 4096 {
            return None;
        }
        let px = d.decode().ok()?;
        let mut rgba = Vec::with_capacity((w * h * 4) as usize);
        match info.pixel_format {
            jpeg_decoder::PixelFormat::RGB24 => px
                .chunks_exact(3)
                .for_each(|c| rgba.extend_from_slice(&[c[0], c[1], c[2], 255])),
            jpeg_decoder::PixelFormat::L8 => px
                .iter()
                .for_each(|&g| rgba.extend_from_slice(&[g, g, g, 255])),
            _ => return None,
        }
        return (rgba.len() == (w * h * 4) as usize).then_some((w, h, rgba));
    }
    None
}
