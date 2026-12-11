// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The PSK31 receiver on a recording: what it prints, and how much of that it still prints with white noise added.
//!
//!   ffmpeg -i rec.mp3 -ac 1 -ar 12000 -f f32le rec.f32
//!   cargo run --profile ci -p rusty-air-sdr-mode-cw --example psk_file -- rec.f32 [--mode BPSK31]
//!       [--noise -6:12:3] [--ref words.txt] [--save words.txt] [--trials 4]
//!
//! The file is mono audio at 12 kHz, 32-bit float (an upper sideband receiver's output). Without `--noise` the text
//! of each signal is printed. With it, noise of that many dB against the mean power of the recording is added
//! (the recording's own noise stays) and each line gives the share of the reference words that came out whole and
//! the other characters printed. The reference is `--ref` (a file of words, as `--save` writes it from a run without
//! added noise) or, without it, this receiver's own words from the recording as it is.

use rusty_air_sdr_core::{Complex32, Receiver};
use rusty_air_sdr_mode_cw::common::{Collected, Rng, add_noise, feed_blocks};
use rusty_air_sdr_mode_cw::psk::{MODULATIONS, PskReceiver};
use std::collections::HashMap;

fn decode(x: &[Complex32], mode: &str) -> Vec<(String, String)> {
    let mut rx = PskReceiver::new();
    rx.set_param("mode", mode).expect("mode");
    let mut c = Collected::default();
    feed_blocks(&mut rx, x, 4096, &mut c);
    // a second of silence lets the receiver finish its last characters
    feed_blocks(&mut rx, &vec![Complex32::default(); 12_000], 4096, &mut c);
    c.channel_text()
}

fn words(text: &[(String, String)]) -> HashMap<String, usize> {
    let mut m = HashMap::new();
    for (_, t) in text {
        for w in t.split_whitespace().filter(|w| w.len() >= 3) {
            *m.entry(w.to_string()).or_default() += 1;
        }
    }
    m
}

fn main() {
    let v: Vec<String> = std::env::args().skip(1).collect();
    let file = v.first().expect("a file of 12 kHz mono f32 samples");
    let (mut mode, mut noise, mut reference, mut save, mut trials) =
        ("BPSK31".to_string(), None, None, None, 4u64);
    for p in v[1..].chunks(2) {
        let [k, val] = p else {
            panic!("{} needs a value", p[0]);
        };
        match k.as_str() {
            "--mode" => {
                mode = MODULATIONS
                    .iter()
                    .find(|m| m.1.eq_ignore_ascii_case(val))
                    .unwrap_or_else(|| panic!("no mode {val}"))
                    .1
                    .to_string();
            }
            "--noise" => {
                let s: Vec<f64> = val.split(':').map(|x| x.parse().expect("noise")).collect();
                noise = Some(match s[..] {
                    [x] => (x, x, 1.0),
                    [x, y, z] => (x, y, z),
                    _ => panic!("--noise from:to:step"),
                });
            }
            "--ref" => reference = Some(val.clone()),
            "--save" => save = Some(val.clone()),
            "--trials" => trials = val.parse().expect("trials"),
            _ => panic!("unknown option {k}"),
        }
    }
    let bytes = std::fs::read(file).expect("read");
    let x: Vec<Complex32> = bytes
        .chunks_exact(4)
        .map(|b| Complex32::new(f32::from_le_bytes([b[0], b[1], b[2], b[3]]), 0.0))
        .collect();
    let power = x.iter().map(|c| c.norm_sqr() as f64).sum::<f64>() / x.len().max(1) as f64;
    let clean = decode(&x, &mode);
    if let Some(p) = &save {
        let all: Vec<String> = clean
            .iter()
            .flat_map(|(_, t)| t.split_whitespace().map(str::to_string))
            .collect();
        std::fs::write(p, all.join("\n")).expect("save");
    }
    let Some((from, to, step)) = noise else {
        for (ch, t) in &clean {
            println!("[{ch}] {}", t.replace('\n', "|"));
        }
        return;
    };
    let want = match &reference {
        Some(p) => words(&[(String::new(), std::fs::read_to_string(p).expect("ref"))]),
        None => words(&clean),
    };
    let total: usize = want.values().sum();
    println!("# {file} {mode}, {total} reference words, {trials} trials");
    println!("noise_db\twords\tother_chars");
    let mut n = from;
    while n <= to + 1e-9 {
        let (mut hit, mut other) = (0usize, 0usize);
        for t in 0..trials {
            // real audio: the noise goes on the real part only, sigma for that power
            let sigma = (power * 10f64.powf(n / 10.0)).sqrt() as f32;
            let mut re = vec![Complex32::default(); x.len()];
            add_noise(&mut re, sigma, &mut Rng::new(500 + t));
            let y: Vec<Complex32> = x
                .iter()
                .zip(&re)
                .map(|(a, b)| Complex32::new(a.re + b.re, 0.0))
                .collect();
            let got = decode(&y, &mode);
            let g = words(&got);
            let h: usize = g
                .iter()
                .map(|(w, k)| (*k).min(want.get(w).copied().unwrap_or(0)))
                .sum();
            let matched_chars: usize = g
                .iter()
                .map(|(w, k)| w.len() * (*k).min(want.get(w).copied().unwrap_or(0)))
                .sum();
            let all_chars: usize = got
                .iter()
                .map(|(_, t)| t.chars().filter(|c| !c.is_whitespace()).count())
                .sum();
            hit += h;
            other += all_chars.saturating_sub(matched_chars);
        }
        println!(
            "{n:.0}\t{:.3}\t{:.1}",
            hit as f64 / (total.max(1) as u64 * trials) as f64,
            other as f64 / trials as f64
        );
        n += step.max(0.5);
    }
}
