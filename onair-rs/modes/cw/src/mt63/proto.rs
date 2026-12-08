// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! MT63 (Pawel Jalocha SP9VRC) coding layer (port of core/src/mt63/mt63_proto.cpp): the pulse shape, the
//! Walsh-Hadamard character code, the interleaver and the differential bit rule.
//!
//! 64 carriers, differential BPSK (bit 1 = no phase change, 0 = reversal), 10 symbols/s at 1000 Hz (5 at 500, 20 at
//! 2000). One 7-bit character per symbol: a Walsh-Hadamard codeword over the carriers (0..63 = row, 64..127 = the row
//! inverted), spread over the next 32 (short) or 64 (long) symbols by a per-carrier delay. The pulse table and the
//! interleaver step pattern are those of fldigi (GPL-3.0-or-later, from SP9VRC's MT63), see THIRD_PARTY.md.

pub const CARRIERS: usize = 64;
pub const FFT: usize = 512;
pub const SYM_SEP: usize = 200;
pub const CARR_SEP: usize = 4;

pub fn internal_rate(bw: u32) -> f64 {
    2.0 * bw as f64
}
pub fn symbol_sec(bw: u32) -> f64 {
    SYM_SEP as f64 / internal_rate(bw)
}
pub fn carrier_spacing(bw: u32) -> f64 {
    bw as f64 / 64.0
}
pub fn intl_len(long: bool) -> usize {
    if long { 64 } else { 32 }
}

const HALF: [f64; 65] = [
    -0.00000, 0.00011, 0.00042, 0.00093, 0.00161, 0.00239, 0.00316, 0.00381, 0.00414, 0.00398,
    0.00315, 0.00153, -0.00094, -0.00427, -0.00836, -0.01306, -0.01817, -0.02347, -0.02872,
    -0.03371, -0.03822, -0.04202, -0.04485, -0.04642, -0.04638, -0.04430, -0.03974, -0.03227,
    -0.02152, -0.00725, 0.01062, 0.03193, 0.05629, 0.08310, 0.11159, 0.14087, 0.17004, 0.19826,
    0.22487, 0.24941, 0.27171, 0.29193, 0.31049, 0.32812, 0.34574, 0.36437, 0.38508, 0.40887,
    0.43653, 0.46858, 0.50521, 0.54622, 0.59103, 0.63870, 0.68805, 0.73768, 0.78616, 0.83206,
    0.87411, 0.91123, 0.94254, 0.96742, 0.98544, 0.99634, 0.99999,
];

fn tab(k: i32) -> f64 {
    let k = k.clamp(0, 128);
    HALF[if k <= 64 { k } else { 128 - k } as usize]
}

/// The pulse p(n), n in [0, 512] (Catmull-Rom interpolation of the published table), 0 outside.
pub fn pulse(n: f64) -> f64 {
    if !(0.0..=FFT as f64).contains(&n) {
        return 0.0;
    }
    let x = n / 4.0;
    let i = (x.floor() as i32).min(127);
    let f = x - i as f64;
    let (p0, p1, p2, p3) = (tab(i - 1), tab(i), tab(i + 1), tab(i + 2));
    0.5 * (2.0 * p1
        + (-p0 + p2) * f
        + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * f * f
        + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * f * f * f)
}

fn step_of(long: bool, i: usize) -> usize {
    if long { (i + 1) & 63 } else { 4 + (i & 3) }
}

/// The delay in symbols of carrier i's bit of a character.
pub fn intl_delay(long: bool, carrier: usize) -> usize {
    let l = intl_len(long);
    (0..carrier).fold(0, |p, j| (p + step_of(long, j)) % l)
}

/// The Walsh-Hadamard code of a 7-bit character: +1 / -1 per carrier.
pub fn walsh_encode(code: u8) -> [i8; CARRIERS] {
    let code = code & 127;
    let row = (code & 63) as u32;
    let sgn: i8 = if code >= 64 { -1 } else { 1 };
    let mut w = [0i8; CARRIERS];
    for (i, v) in w.iter_mut().enumerate() {
        *v = sgn
            * if (i as u32 & row).count_ones() & 1 == 1 {
                -1
            } else {
                1
            };
    }
    w
}

/// Soft vector (> 0: Walsh +1) to a code; conf = the peak over the rms of the other 63 correlations.
pub fn walsh_decode(s: &[f32; CARRIERS]) -> (u8, f32) {
    let mut a = *s;
    let mut h = 1;
    while h < CARRIERS {
        for i in (0..CARRIERS).step_by(2 * h) {
            for j in i..i + h {
                let (x, y) = (a[j], a[j + h]);
                a[j] = x + y;
                a[j + h] = x - y;
            }
        }
        h <<= 1;
    }
    let mut best = 0;
    for i in 1..CARRIERS {
        if a[i].abs() > a[best].abs() {
            best = i;
        }
    }
    let rest: f64 = (0..CARRIERS)
        .filter(|&i| i != best)
        .map(|i| (a[i] as f64).powi(2))
        .sum();
    let conf = (a[best].abs() as f64 / (rest / (CARRIERS - 1) as f64 + 1e-6).sqrt()) as f32;
    (
        if a[best] < 0.0 {
            best as u8 + 64
        } else {
            best as u8
        },
        conf,
    )
}

/// Transmit side: a character in, the 64 bits of this symbol out (1 = keep the phase).
pub struct Encoder {
    long: bool,
    ptr: usize,
    pipe: Vec<u8>,
}

impl Encoder {
    pub fn new(long: bool, seed: u32) -> Encoder {
        let mut rng = seed.max(1);
        let pipe = (0..intl_len(long) * CARRIERS)
            .map(|_| {
                rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
                (rng >> 31) as u8
            })
            .collect();
        Encoder { long, ptr: 0, pipe }
    }
    pub fn process(&mut self, code: u8) -> [u8; CARRIERS] {
        let l = intl_len(self.long);
        let w = walsh_encode(code);
        for i in 0..CARRIERS {
            self.pipe[self.ptr * CARRIERS + i] = (w[i] < 0) as u8;
        }
        let mut bits = [0u8; CARRIERS];
        for i in 0..CARRIERS {
            let row = (self.ptr + l - intl_delay(self.long, i)) % l;
            bits[i] = self.pipe[row * CARRIERS + i];
        }
        self.ptr = (self.ptr + 1) % l;
        bits
    }
}

/// Receive side: soft vectors in (> 0: the phase reversed, Walsh +1), characters out once the pipe is full.
#[derive(Clone)]
pub struct Deinterleaver {
    len: usize,
    ring: Vec<f32>,
    pos: usize,
    filled: usize,
    delay: [usize; CARRIERS],
}

impl Deinterleaver {
    pub fn new(long: bool) -> Deinterleaver {
        let mut delay = [0; CARRIERS];
        for (i, d) in delay.iter_mut().enumerate() {
            *d = intl_delay(long, i);
        }
        let len = intl_len(long);
        Deinterleaver {
            len,
            ring: vec![0.0; len * CARRIERS],
            pos: 0,
            filled: 0,
            delay,
        }
    }
    pub fn reset(&mut self) {
        self.ring.iter_mut().for_each(|v| *v = 0.0);
        self.pos = 0;
        self.filled = 0;
    }
    pub fn push(&mut self, u: &[f32; CARRIERS]) -> Option<(u8, f32)> {
        self.ring[self.pos * CARRIERS..(self.pos + 1) * CARRIERS].copy_from_slice(u);
        self.pos = (self.pos + 1) % self.len;
        if self.filled < self.len {
            self.filled += 1;
            if self.filled < self.len {
                return None;
            }
        }
        let mut s = [0f32; CARRIERS];
        for i in 0..CARRIERS {
            s[i] = self.ring[((self.pos + self.delay[i]) % self.len) * CARRIERS + i];
        }
        Some(walsh_decode(&s))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn walsh_and_interleave_round_trip() {
        for code in [0u8, 1, 65, 77, 127] {
            let w = walsh_encode(code);
            let s: [f32; CARRIERS] = std::array::from_fn(|i| w[i] as f32);
            assert_eq!(walsh_decode(&s).0, code);
        }
        for long in [false, true] {
            let mut e = Encoder::new(long, 7);
            let mut d = Deinterleaver::new(long);
            let text = b"MT63 interleave test 0123456789 abcdefghijklmnopqrstuvwxyz ABCDEFGHIJKLMNOPQRSTUVWXYZ";
            let mut got = Vec::new();
            // differential: bit 1 = no change; the receiver's u > 0 means a reversal (Walsh +1)
            for k in 0..text.len() + 70 {
                let c = text.get(k).copied().unwrap_or(0);
                let bits = e.process(c);
                let u: [f32; CARRIERS] =
                    std::array::from_fn(|i| if bits[i] == 1 { -1.0 } else { 1.0 });
                if let Some((code, _)) = d.push(&u) {
                    got.push(code);
                }
            }
            let s: Vec<u8> = got.into_iter().filter(|&c| c != 0).collect();
            assert_eq!(&s[..], &text[..], "long {long}");
        }
    }
}
