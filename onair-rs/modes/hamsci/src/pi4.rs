// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PI4 (PA0NHC): 8 characters of "0-9 A-Z space /" packed as a base 38 number into 42 bits, 31 zero tail bits, the
//! WSPR rate 1/2 K = 32 convolutional code (146 bits), the 8 bit bit-reversal interleaver and 146 symbols of 2048
//! samples at 11025 Hz (185.76 ms). Tone = sync bit + 2 x coded bit, tones 5.383 Hz apart. Layout read from MSHV
//! (LZ2HV, GPL-3.0). Port of core/src/hamsci/hamsci_pi4.cpp: sync correlation over frequency and time, Fano decoding,
//! and (PI4 has no checksum) a re-encoding check that at least 70 % of the received symbols agree.

use crate::util::{Cd, PI, conv_bits, fano, fft, next_pow2};

const SYNC: [u8; 146] = [
    0, 0, 1, 0, 0, 1, 1, 1, 1, 0, 1, 0, 1, 0, 1, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 0, 0, 1, 1, 1,
    1, 0, 0, 1, 1, 1, 1, 1, 0, 0, 1, 1, 0, 1, 1, 1, 1, 0, 1, 0, 1, 1, 0, 1, 1, 0, 1, 0, 0, 0, 0, 0,
    1, 1, 1, 1, 1, 0, 1, 0, 1, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 0, 1, 0, 0, 1, 0, 0, 1, 0, 1, 0, 0, 0,
    0, 1, 0, 0, 1, 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 1, 1, 0, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 0,
    1, 0, 1, 0, 1, 0, 0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 1, 1,
];
const SET: &[u8; 38] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ /";
const DF: f64 = 11025.0 / 2048.0;
pub const SYMBOL_SEC: f64 = 2048.0 / 11025.0;

fn j0() -> &'static [usize] {
    use std::sync::OnceLock;
    static T: OnceLock<Vec<usize>> = OnceLock::new();
    T.get_or_init(|| {
        (0..256usize)
            .map(|i| (i as u8).reverse_bits() as usize)
            .filter(|&n| n <= 145)
            .collect()
    })
}

/// The 42 data bits, value bit 41 first.
fn bits_of(v: u64) -> [u8; 42] {
    let mut b = [0u8; 42];
    for (i, x) in b.iter_mut().enumerate() {
        *x = ((v >> (41 - i)) & 1) as u8;
    }
    b
}

fn tones_for(v: u64) -> [u8; 146] {
    let bits = bits_of(v);
    let mut coded = [0u8; 146];
    let mut reg = 0u32;
    for i in 0..73 {
        let bit = if i < 42 { bits[i] } else { 0 };
        reg = (reg << 1) | u32::from(bit);
        let (p, q) = conv_bits(reg);
        coded[2 * i] = p;
        coded[2 * i + 1] = q;
    }
    let mut tx = [0u8; 146];
    for (i, &j) in j0().iter().enumerate() {
        tx[j] = coded[i];
    }
    let mut t = [0u8; 146];
    for j in 0..146 {
        t[j] = SYNC[j] + 2 * tx[j];
    }
    t
}

/// Upper-cases and pads to 8 with spaces; None when a character is not in the set or the text is too long.
pub fn pack(msg: &str) -> Option<u64> {
    let mut m: Vec<char> = msg.chars().map(|c| c.to_ascii_uppercase()).collect();
    if m.len() > 8 {
        return None;
    }
    m.resize(8, ' ');
    let mut v = 0u64;
    for c in m {
        let k = SET.iter().position(|&s| s as char == c)?;
        v = v * 38 + k as u64;
    }
    Some(v)
}

pub fn unpack(mut v: u64) -> String {
    let mut s = [b' '; 8];
    for i in (0..8).rev() {
        s[i] = SET[(v % 38) as usize];
        v /= 38;
    }
    String::from_utf8_lossy(&s).into_owned()
}

pub fn generate(
    msg: &str,
    fs: f64,
    f0_hz: f64,
    amp: f64,
    start_sec: f64,
    total_sec: f64,
) -> Vec<f32> {
    let Some(v) = pack(msg) else {
        return Vec::new();
    };
    let tone = tones_for(v);
    let n = (total_sec * fs).max(0.0) as usize;
    let mut y = vec![0f32; n];
    let nsps = SYMBOL_SEC * fs;
    let first = (start_sec * fs).max(0.0) as usize;
    let mut ph = 0.0;
    for j in 0..146 {
        let a = first + (j as f64 * nsps).round() as usize;
        let e = n.min(first + ((j + 1) as f64 * nsps).round() as usize);
        let w = 2.0 * PI * (f0_hz + f64::from(tone[j]) * DF) / fs;
        for v in y.iter_mut().take(e).skip(a) {
            ph += w;
            *v = (amp * ph.sin()) as f32;
        }
    }
    y
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Pi4Result {
    pub text: String,
    /// Frequency of tone 0, Hz.
    pub freq_hz: f64,
    pub start_sec: f64,
    pub snr_db: f64,
    pub sync: f64,
}

pub fn decode(x: &[f32], fs: f64, f_lo: f64, f_hi: f64) -> Option<Pi4Result> {
    let n = x.len();
    let nsps = SYMBOL_SEC * fs;
    let hop = nsps / 4.0;
    let wlen = nsps.round() as usize;
    if wlen < 8 || (n as f64) < 146.0 * nsps + wlen as f64 {
        return None;
    }
    let nn = next_pow2(wlen) * 2;
    let bin_hz = fs / nn as f64;
    let nh = ((n - wlen) as f64 / hop) as usize + 1;
    let mut off8 = [0usize; 8];
    for (m, o) in off8.iter_mut().enumerate() {
        *o = (m as f64 * DF / bin_hz).round() as usize;
    }
    let b0lo = (off8[2] + 1).max((f_lo / bin_hz).floor() as usize);
    let b0hi = ((f_hi / bin_hz).ceil() as usize).min(nn / 2 - off8[7] - 2);
    if b0hi <= b0lo || nh < 4 * 146 + 2 {
        return None;
    }
    let col_start = b0lo - off8[2];
    let nb = b0hi - b0lo + 1 + off8[7] + 1;
    let mut e = vec![0f32; nh * nb];
    let mut a = vec![Cd::new(0.0, 0.0); nn];
    for h in 0..nh {
        let st = (h as f64 * hop).floor() as usize;
        for i in 0..nn {
            a[i] = if i < wlen && st + i < n {
                Cd::new(f64::from(x[st + i]), 0.0)
            } else {
                Cd::new(0.0, 0.0)
            };
        }
        fft(&mut a);
        for b in 0..nb {
            e[h * nb + b] = a[col_start + b].norm_sqr() as f32;
        }
    }
    let toff = [off8[2], off8[3], off8[4], off8[5]];
    let hmax = nh - 4 * 146 - 1;
    let (mut best, mut best_b, mut best_h) = (-1.0f64, 0usize, 0usize);
    for b in 0..=(b0hi - b0lo) {
        for h in 0..=hmax {
            let (mut aa, mut bb, mut tt) = (0f64, 0f64, 0f64);
            for j in 0..146 {
                let r = &e[(h + 4 * j) * nb + b..];
                let s = SYNC[j] as usize;
                aa += f64::from(r[toff[s]] + r[toff[s + 2]]);
                bb += f64::from(r[toff[1 - s]] + r[toff[3 - s]]);
                tt += f64::from(r[off8[0]] + r[off8[1]] + r[off8[6]] + r[off8[7]]);
            }
            let c = (aa - bb) / (aa + bb + tt + 1e-30);
            if c > best {
                best = c;
                best_b = b;
                best_h = h;
            }
        }
    }
    let mut med = Vec::new();
    for h in (0..nh).step_by(4) {
        for b in (0..nb).step_by(3) {
            med.push(f64::from(e[h * nb + b]));
        }
    }
    let noise_e = crate::util::median(&med) / 0.69;
    if best < 0.2 {
        return None;
    }
    let jt = j0();
    let mut text = None;
    'outer: for dh in [-1i64, 0, 1] {
        let hh = best_h as i64 + dh;
        if hh < 0 || hh as usize > hmax {
            continue;
        }
        let hh = hh as usize;
        let mut d = [0f32; 146];
        let mut ss = 0.0f64;
        for j in 0..146 {
            let r = &e[(hh + 4 * j) * nb + best_b..];
            let s = SYNC[j] as usize;
            let lo = f64::from(r[toff[s]]).sqrt();
            let hi = f64::from(r[toff[s + 2]]).sqrt();
            d[j] = (hi - lo) as f32;
            ss += f64::from(d[j]) * f64::from(d[j]);
        }
        let rms = (ss / 146.0).sqrt() + 1e-12;
        for scale in [3.0, 6.0, 1.5] {
            let coded: Vec<f32> = (0..146)
                .map(|i| (scale * f64::from(d[jt[i]]) / rms) as f32)
                .collect();
            let Some(bits) = fano(&coded, 73, 42, 400_000) else {
                continue;
            };
            let v = bits.iter().fold(0u64, |acc, &b| (acc << 1) | u64::from(b));
            let tone = tones_for(v);
            let matched = (0..146)
                .filter(|&j| (tone[j] - SYNC[j]) / 2 == u8::from(d[j] > 0.0))
                .count();
            if matched as f64 / 146.0 >= 0.70 && v < 38u64.pow(8) {
                text = Some(unpack(v));
                break 'outer;
            }
        }
    }
    let text = text?.trim_end().to_string();
    let mut sig = 0.0;
    for j in 0..146 {
        let r = &e[(best_h + 4 * j) * nb + best_b..];
        let s = SYNC[j] as usize;
        sig += f64::from(r[toff[s]].max(r[toff[s + 2]]));
    }
    sig /= 146.0;
    let snr = (sig - noise_e) / noise_e.max(1e-30) * (bin_hz / 2500.0);
    Some(Pi4Result {
        text,
        freq_hz: (b0lo + best_b) as f64 * bin_hz,
        start_sec: best_h as f64 * hop / fs,
        snr_db: 10.0 * snr.max(1e-6).log10(),
        sync: best,
    })
}

/// Streaming: decodes the last 36 s every 6 s once 30 s are there; a message is reported when it changes.
pub struct Pi4Decoder {
    fs: f64,
    buf: Vec<f32>,
    total: u64,
    last: String,
    out: Vec<Pi4Result>,
    /// The search band, Hz.
    pub f_lo: f64,
    pub f_hi: f64,
}

impl Pi4Decoder {
    pub fn new(fs: f64) -> Self {
        Pi4Decoder {
            fs,
            buf: Vec::new(),
            total: 0,
            last: String::new(),
            out: Vec::new(),
            f_lo: 400.0,
            f_hi: 2600.0,
        }
    }
    pub fn reset(&mut self) {
        self.buf.clear();
        self.total = 0;
        self.last.clear();
        self.out.clear();
    }
    pub fn take(&mut self) -> Vec<Pi4Result> {
        std::mem::take(&mut self.out)
    }
    pub fn feed(&mut self, x: &[f32]) {
        let fs = self.fs;
        self.buf.extend_from_slice(x);
        let before = self.total;
        self.total += x.len() as u64;
        let max_n = (36.0 * fs) as usize;
        if self.buf.len() > max_n {
            let d = self.buf.len() - max_n;
            self.buf.drain(..d);
        }
        let step = ((6.0 * fs) as u64).max(1);
        if before / step == self.total / step || self.buf.len() < (30.0 * fs) as usize {
            return;
        }
        if let Some(mut r) = decode(&self.buf, fs, self.f_lo, self.f_hi) {
            r.start_sec += (self.total - self.buf.len() as u64) as f64 / fs;
            if r.text != self.last {
                self.last = r.text.clone();
                self.out.push(r);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::testutil::*;
    const FS: f64 = 12000.0;

    #[test]
    fn pack_and_round_trip() {
        assert_eq!(unpack(pack("PI4ABC/P").unwrap()), "PI4ABC/P");
        assert_eq!(unpack(pack("k1jt").unwrap()), "K1JT    ");
        assert!(pack("TOOLONGXX").is_none() && pack("A$").is_none());
        let x = generate("PI4ABC", FS, 1203.0, 0.5, 1.0, 30.0);
        let r = decode(&x, FS, 1000.0, 1400.0).expect("decode");
        assert_eq!(r.text, "PI4ABC");
        assert!(
            (r.freq_hz - 1203.0).abs() < 2.0 && (r.start_sec - 1.0).abs() < 0.1,
            "{r:?}"
        );
    }

    #[test]
    fn weak_and_noise() {
        // -20 dB in 2500 Hz (the C++ sweep decodes down to about -23 dB)
        let mut x = generate("PI4ABC", FS, 1200.0, 0.5, 1.0, 30.0);
        add_noise_snr(&mut x, FS, -20.0, 2500.0, 3, 0.125);
        let r = decode(&x, FS, 1000.0, 1400.0).expect("decode at -20 dB");
        assert_eq!(r.text, "PI4ABC");
        for seed in 0..3 {
            let n = noise_only((32.0 * FS) as usize, 0.1, seed + 20);
            assert!(decode(&n, FS, 1000.0, 1400.0).is_none());
        }
    }
}
