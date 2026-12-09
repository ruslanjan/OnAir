// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The protocol tables and message logic of the HF modes are ported from Rivet (Java):
//   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//   This program comes with ABSOLUTELY NO WARRANTY.

//! The Baudot tables and the test signal helpers.

use super::*;

/// ITA2 as Rivet prints it: letters, and the US figures case; 0, 27 (figures) and 31 (letters) print nothing.
pub fn baudot_letter(c: u32) -> &'static str {
    const K: [&str; 32] = [
        "", "E", "\n", "A", " ", "S", "I", "U", "\r", "D", "R", "J", "N", "F", "C", "K", "T", "Z",
        "L", "W", "H", "Y", "P", "Q", "O", "B", "G", "", "M", "X", "V", "",
    ];
    K[(c & 31) as usize]
}

pub fn baudot_figure(c: u32) -> &'static str {
    const K: [&str; 32] = [
        "", "3", "\n", "-", " ", "<BELL>", "8", "7", "\r", "$", "4", "'", ",", "!", ":", "(", "5",
        "+", ")", "2", "#", "6", "0", "1", "9", "?", "&", "", ".", "/", "=", "",
    ];
    K[(c & 31) as usize]
}

/// How a test signal reaches the receiver: dial error and drift, sideband, the sender's clock error, silence around it.
#[derive(Clone, Copy)]
pub struct Path {
    pub offset: f64,
    pub drift: f64,
    pub ppm: f64,
    pub lead: f64,
    pub tail: f64,
    pub lower: bool,
}

impl Default for Path {
    fn default() -> Self {
        Path {
            offset: 0.0,
            drift: 0.0,
            ppm: 0.0,
            lead: 1.0,
            tail: 1.5,
            lower: false,
        }
    }
}

impl Path {
    pub fn at(offset: f64) -> Self {
        Path {
            offset,
            ..Default::default()
        }
    }
}

/// Phase-continuous tones (audio Hz, seconds) of amplitude 1 in the upper (or lower) sideband.
pub fn tone_seq(seg: &[(f64, f64)], fs: f64, p: &Path) -> Vec<C32> {
    let k = 1.0 + p.ppm * 1e-6;
    let total = p.lead + p.tail + seg.iter().map(|s| s.1 * k).sum::<f64>();
    let mut x = vec![C32::default(); (total * fs) as usize];
    let mut ph = 0f64;
    let mut t = p.lead;
    let mut i = (p.lead * fs) as usize;
    let sg = if p.lower { -1.0 } else { 1.0 };
    for s in seg {
        t += s.1 * k;
        let end = x.len().min((t * fs).round() as usize);
        while i < end {
            let f = sg * (s.0 + p.offset + p.drift * i as f64 / fs);
            ph += 2.0 * PI * f / fs;
            if ph > PI {
                ph -= 2.0 * PI;
            } else if ph < -PI {
                ph += 2.0 * PI;
            }
            x[i] = C32::new(ph.cos() as f32, ph.sin() as f32);
            i += 1;
        }
    }
    x
}

/// Noise sigma per quadrature for a signal of power 1 at `snr` dB in 3 kHz.
pub fn sigma_3k(snr: f64, fs: f64) -> f64 {
    (10f64.powf(-snr / 10.0) * fs / 3000.0 / 2.0).sqrt()
}

/// Random five-figure groups (or letter groups).
pub fn random_groups(seed: u64, n: usize, letters: bool) -> Vec<String> {
    let mut r = Rng::new(seed);
    (0..n)
        .map(|_| {
            (0..5)
                .map(|_| {
                    let v = (r.next_u64() % if letters { 26 } else { 10 }) as u8;
                    (if letters { b'A' } else { b'0' } + v) as char
                })
                .collect()
        })
        .collect()
}

/// How many sent groups are found, in order, among the decoded text.
pub fn groups_found(sent: &[String], decoded: &str) -> usize {
    let tok: Vec<&str> = decoded
        .split([' ', '\n'])
        .filter(|s| !s.is_empty())
        .collect();
    let (mut found, mut j) = (0, 0);
    for g in sent {
        for k in j..tok.len().min(j + 4) {
            if tok[k] == g {
                found += 1;
                j = k + 1;
                break;
            }
        }
    }
    found
}
