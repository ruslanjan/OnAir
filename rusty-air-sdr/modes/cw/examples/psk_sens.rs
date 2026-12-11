// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! How weak a PSK31 signal the receiver still prints: one signal of random five-letter words in white noise, the
//! share of the sent words that come out whole, and the wrong characters printed per minute, against the SNR.
//!
//!   cargo run --profile ci -p rusty-air-sdr-mode-cw --example psk_sens -- --snr 0:14:1
//!       [--mode BPSK31] [--words 60] [--trials 4] [--offset 1217.3] [--drift 0] [--ppm 0] [--noise-only 1]
//!
//! The SNR is the signal's mean power over the noise in the baud rate (31.25 Hz for PSK31); in 2500 Hz it is
//! 19 dB less. `--noise-only 1` feeds noise alone for the same time, with a decoder put on the frequency by hand,
//! and counts what is printed.

use rusty_air_sdr_core::Receiver;
use rusty_air_sdr_mode_cw::common::{Collected, RATE, Rng, feed_blocks, generate};
use rusty_air_sdr_mode_cw::psk::signal::{PskGen, PskSignal};
use rusty_air_sdr_mode_cw::psk::{MODULATIONS, Modulation, PskReceiver, baud};

struct Args {
    snr: (f64, f64, f64),
    mode: Modulation,
    words: usize,
    trials: u64,
    offset: f64,
    drift: f64,
    ppm: f64,
    noise_only: bool,
    show: bool,
}

fn args() -> Args {
    let mut a = Args {
        snr: (0.0, 14.0, 1.0),
        mode: Modulation::Bpsk31,
        words: 60,
        trials: 4,
        offset: 1217.3,
        drift: 0.0,
        ppm: 0.0,
        noise_only: false,
        show: false,
    };
    let v: Vec<String> = std::env::args().skip(1).collect();
    for p in v.chunks(2) {
        let [k, val] = p else {
            panic!("{} needs a value", p[0]);
        };
        let f = || val.parse::<f64>().unwrap_or_else(|_| panic!("{k}: number"));
        match k.as_str() {
            "--snr" => {
                let s: Vec<f64> = val.split(':').map(|x| x.parse().expect("snr")).collect();
                a.snr = match s[..] {
                    [x] => (x, x, 1.0),
                    [x, y] => (x, y, 1.0),
                    [x, y, z] => (x, y, z),
                    _ => panic!("--snr from:to:step"),
                };
            }
            "--mode" => {
                a.mode = MODULATIONS
                    .iter()
                    .find(|m| m.1.eq_ignore_ascii_case(val))
                    .unwrap_or_else(|| panic!("no mode {val}"))
                    .0;
            }
            "--words" => a.words = f() as usize,
            "--trials" => a.trials = f() as u64,
            "--offset" => a.offset = f(),
            "--drift" => a.drift = f(),
            "--ppm" => a.ppm = f(),
            "--noise-only" => a.noise_only = f() != 0.0,
            "--show" => a.show = f() != 0.0,
            _ => panic!("unknown option {k}"),
        }
    }
    a
}

fn words(n: usize, rng: &mut Rng) -> Vec<String> {
    const ABC: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789abcdefghijklmnopqrstuvwxyz";
    let mut v: Vec<String> = Vec::new();
    while v.len() < n {
        let w: String = (0..5)
            .map(|_| ABC[rng.below(ABC.len() as u64) as usize] as char)
            .collect();
        if !v.contains(&w) {
            v.push(w);
        }
    }
    v
}

struct Score {
    sent: usize,
    got: usize,
    wrong_chars: usize,
    minutes: f64,
}

fn trial(a: &Args, snr: f64, seed: u64) -> Score {
    let mut rng = Rng::new(seed.wrapping_mul(7919) + 17);
    let ws = words(a.words, &mut rng);
    let mut text = String::new();
    for (i, w) in ws.iter().enumerate() {
        text.push_str(w);
        text.push(if i % 8 == 7 { '\n' } else { ' ' });
    }
    text.push('\n');
    let sig = PskSignal {
        offset_hz: a.offset,
        mode: a.mode,
        text,
        snr_db: snr,
        start_sec: 3.0,
        idle_sec: 2.0,
        repeat: false,
        drift_hz_per_min: a.drift,
        clock_ppm: a.ppm,
        ..PskSignal::default()
    };
    // long enough for the longest varicode (12 bits a character) plus the idle parts
    let sec = 3.0 + 4.0 + (a.words * 6 + 2) as f64 * 12.0 / baud(a.mode) + 3.0;
    let sigs = if a.noise_only { Vec::new() } else { vec![sig] };
    let mut g = PskGen::new(RATE, sigs, 0.02, seed);
    let x = generate(&mut g, (sec * RATE) as usize);
    let mut rx = PskReceiver::new();
    rx.set_mode(a.mode);
    if a.noise_only {
        // no peak to find in noise: a decoder is put on the frequency by hand, as a user's click does
        rx.set_param("focus", &format!("{}", a.offset))
            .expect("focus");
    }
    let mut c = Collected::default();
    feed_blocks(&mut rx, &x, 4096, &mut c);
    let mut got = vec![false; ws.len()];
    let mut wrong = 0;
    for (ch, t) in c.channel_text() {
        if a.show {
            println!("  [{ch}] {}", t.replace('\n', "|"));
        }
        for tok in t.split_whitespace() {
            match ws.iter().position(|w| w == tok) {
                Some(i) => got[i] = true,
                None => wrong += tok.len(),
            }
        }
    }
    Score {
        sent: ws.len(),
        got: got.iter().filter(|g| **g).count(),
        wrong_chars: wrong,
        minutes: sec / 60.0,
    }
}

fn main() {
    let a = args();
    println!(
        "# {} at {:.1} Hz, drift {} Hz/min, clock {} ppm, {} words x {} trials{}",
        a.mode.name(),
        a.offset,
        a.drift,
        a.ppm,
        a.words,
        a.trials,
        if a.noise_only { ", noise only" } else { "" }
    );
    println!("snr_db\twords\twrong_chars_per_min");
    let mut snr = a.snr.0;
    while snr <= a.snr.1 + 1e-9 {
        let (mut sent, mut got, mut wrong, mut min) = (0, 0, 0, 0.0);
        for t in 0..a.trials {
            let s = trial(&a, snr, 1000 + t);
            sent += s.sent;
            got += s.got;
            wrong += s.wrong_chars;
            min += s.minutes;
        }
        println!(
            "{snr:.1}\t{:.3}\t{:.1}",
            got as f64 / sent as f64,
            wrong as f64 / min
        );
        if a.noise_only {
            break;
        }
        snr += a.snr.2.max(0.1);
    }
}
