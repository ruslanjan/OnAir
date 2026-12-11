// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ACARS from a recording: complex float32 samples (cf32, I then Q) at 48 kHz with the channel near the
//! centre. Prints each block and the receiver's status at the end.
//!
//!   cargo run --profile ci -p rusty-air-sdr-modes --no-default-features --example acars_file -- FILE [--gain DB]

use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
use rusty_air_sdr_modes::acars::AcarsReceiver;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let path = a.get(1).expect("a cf32 file at 48 kHz");
    let gain_db: f32 = a
        .iter()
        .position(|x| x == "--gain")
        .and_then(|i| a.get(i + 1)?.parse().ok())
        .unwrap_or(0.0);
    let g = 10f32.powf(gain_db / 20.0);
    let bytes = std::fs::read(path).expect("read the file");
    let iq: Vec<Complex32> = bytes
        .chunks_exact(8)
        .map(|c| {
            let f = |b: &[u8]| f32::from_le_bytes([b[0], b[1], b[2], b[3]]) * g;
            Complex32::new(f(&c[..4]), f(&c[4..]))
        })
        .collect();
    let mut rx = AcarsReceiver::new();
    rx.join_blocks = false;
    let mut out = RxOutput::default();
    // a second of silence after the end lets the last block out
    let tail = vec![Complex32::default(); 48_000];
    for (k, chunk) in iq.chunks(4096).chain(tail.chunks(4096)).enumerate() {
        out.clear();
        Receiver::process(&mut rx, chunk, &mut out);
        for d in &out.decodes {
            println!("{:7.3} s  {}", (k * 4096) as f64 / 48_000.0, d.summary);
        }
    }
    let s = Receiver::status(&rx);
    println!("{}", s.text);
}
