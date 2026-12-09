// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from the OnAir C++ `core/src/echolink/gsm610.cpp`, which is written from the algorithm description of ETSI EN 300 961
// (GSM 06.10): the 16-bit fixed-point arithmetic of its section 5, preprocessing, LPC analysis, short-term analysis and synthesis
// filters, long-term predictor, RPE grid selection and APCM quantisation. See THIRD_PARTY.md.

use super::*;
use crate::echolink::gsm_vectors::*;
use std::f64::consts::PI;

fn fnv(s: &[i16]) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for &x in s {
        let v = x as u16;
        h = (h ^ (v & 0xFF) as u64).wrapping_mul(0x100000001b3);
        h = (h ^ (v >> 8) as u64).wrapping_mul(0x100000001b3);
    }
    h
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 16) as u32
    }
    fn gauss(&mut self) -> f64 {
        let u1 = (self.next() as f64 + 1.0) / 4294967297.0;
        let u2 = self.next() as f64 / 4294967296.0;
        (-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos()
    }
}

/// A voiced, speech-like test signal: harmonics of a gliding pitch shaped by two formants, a syllable envelope and some noise.
fn speech_like(n: usize, level: f64, dc: f64, noise: f64, seed: u64) -> Vec<i16> {
    let mut rng = Rng(seed);
    let mut ph = 0.0;
    (0..n)
        .map(|i| {
            let t = i as f64 / 8000.0;
            let f0 = 120.0 + 30.0 * (2.0 * PI * 0.9 * t).sin();
            ph += 2.0 * PI * f0 / 8000.0;
            let mut v = 0.0;
            let mut h = 1.0;
            while h * f0 < 3500.0 {
                let fh = h * f0;
                v += ((-((fh - 650.0) / 250.0).powi(2)).exp()
                    + 0.6 * (-((fh - 1700.0) / 350.0).powi(2)).exp()
                    + 0.04)
                    * (h * ph).sin();
                h += 1.0;
            }
            v *= 0.55 + 0.45 * (2.0 * PI * 2.1 * t).sin();
            (v * level + dc + rng.gauss() * noise)
                .round()
                .clamp(-32768.0, 32767.0) as i16
        })
        .collect()
}

fn snr_db(a: &[i16], b: &[i16], from: usize) -> f64 {
    let (mut s, mut e) = (0.0, 0.0);
    for i in from..a.len().min(b.len()) {
        s += (a[i] as f64).powi(2);
        e += (a[i] as f64 - b[i] as f64).powi(2);
    }
    if e > 0.0 {
        10.0 * (s / e).log10()
    } else {
        99.0
    }
}

fn run(e: &mut GsmEncoder, d: &mut GsmDecoder, x: &[i16]) -> Vec<i16> {
    let mut y = Vec::new();
    for f in x.chunks_exact(FRAME_SAMPLES) {
        let b = e.encode(f.try_into().unwrap());
        y.extend_from_slice(&d.decode(&b).expect("signature"));
    }
    y
}

#[test]
fn decoder_matches_ffmpeg_vectors() {
    let vs: [(&[u8], u64, &[i16; 8], usize); 2] = [
        (&VEC_SPEECH, VEC_SPEECH_HASH, &VEC_SPEECH_AT_3200, 3200),
        (&VEC_RANDOM, VEC_RANDOM_HASH, &VEC_RANDOM_FIRST, 0),
    ];
    for (n, (d, hash, probe, at)) in vs.iter().enumerate() {
        let mut dec = GsmDecoder::new();
        let mut pcm = Vec::new();
        for f in d.chunks_exact(FRAME_BYTES) {
            pcm.extend_from_slice(&dec.decode(f.try_into().unwrap()).expect("signature"));
        }
        assert_eq!(&pcm[*at..at + 8], &probe[..], "vector {n}");
        assert_eq!(fnv(&pcm), *hash, "vector {n} hash");
    }
}

#[test]
fn packing_round_trip() {
    let mut rng = Rng(5);
    let mut dec = GsmDecoder::new();
    for _ in 0..2000 {
        let mut p = GsmParams::default();
        for i in 0..8 {
            p.larc[i] = (rng.next() % (1 << LAR_BITS[i])) as i16;
        }
        for s in 0..4 {
            p.nc[s] = (rng.next() % 128) as i16;
            p.bc[s] = (rng.next() % 4) as i16;
            p.mc[s] = (rng.next() % 4) as i16;
            p.xmaxc[s] = (rng.next() % 64) as i16;
            for i in 0..13 {
                p.xmc[s][i] = (rng.next() % 8) as i16;
            }
        }
        let b = pack(&p);
        assert_eq!(b[0] >> 4, 0xD);
        // random parameters from the network must not panic
        let _ = dec.decode(&b);
        assert_eq!(unpack(&b), (p, true));
    }
    let mut bad = [0u8; FRAME_BYTES];
    bad[0] = 0x10;
    assert!(GsmDecoder::new().decode(&bad).is_none());
}

#[test]
fn quality() {
    let cases = [
        (300.0, 0.0, 0.0, 6.0),
        (1500.0, 0.0, 0.0, 7.0),
        (5000.0, 0.0, 0.0, 7.0),
        (12000.0, 0.0, 0.0, 7.0),
        (5000.0, 1500.0, 0.0, 6.5),
        (5000.0, -2500.0, 0.0, 6.0),
        (5000.0, 0.0, 300.0, 5.0),
        (5000.0, 0.0, 1200.0, 2.5),
    ];
    for (level, dc, noise, min_snr) in cases {
        let x = speech_like(8000 * 3, level, dc, noise, 11);
        let r = speech_like(8000 * 3, level, 0.0, noise, 11);
        let y = run(&mut GsmEncoder::new(), &mut GsmDecoder::new(), &x);
        let snr = snr_db(&r, &y, 4000);
        assert!(
            snr >= min_snr,
            "level {level} dc {dc} noise {noise}: SNR {snr:.1} dB < {min_snr}"
        );
    }
    // overload: a full-scale square wave must not wrap around
    let sq: Vec<i16> = (0..8000)
        .map(|i| if (i / 20) & 1 == 1 { 32767 } else { -32768 })
        .collect();
    let y = run(&mut GsmEncoder::new(), &mut GsmDecoder::new(), &sq);
    assert!(y.iter().map(|&s| (s as i32).abs()).max().unwrap() > 16000);
    // silence in, silence out
    let y = run(&mut GsmEncoder::new(), &mut GsmDecoder::new(), &[0; 1600]);
    assert!(y.iter().all(|&s| (s as i32).abs() <= 64));
}
