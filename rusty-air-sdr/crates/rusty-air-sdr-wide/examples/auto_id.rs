// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! How the Wide search ("Identify all signals") names one carrier of a cs8
//! recording: the carrier brought to baseband as `auto.rs` does, 1.2 s at a
//! time, named by plain `identify` and by `identify_verified`.
//!
//! cargo run --release -p rusty-air-sdr-wide --example auto_id -- <file.cs8> <rate> <centre MHz> <carrier MHz> [width Hz]

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_wide::channel::{ChannelPath, Source};
use rusty_air_sdr_wide::sigid;
use std::time::Instant;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let b = std::fs::read(&a[1]).expect("read");
    let fs: f64 = a[2].parse().unwrap();
    let f: f64 = a[3].parse::<f64>().unwrap() * 1e6;
    let abs: f64 = a[4].parse::<f64>().unwrap() * 1e6;
    let width: f64 = a.get(5).map(|s| s.parse().unwrap()).unwrap_or(12_500.0);
    let x: Vec<Complex32> = b
        .chunks_exact(2)
        .map(|c| Complex32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0))
        .collect();
    let out = (3.0 * width.max(12_500.0)).clamp(8e3, fs);
    let mut p = ChannelPath::new(Source::Direct, fs, abs - f, out);
    let mut y = Vec::new();
    p.process(&x, &mut y);
    let orate = p.out_rate();
    let n = (1.2 * orate) as usize;
    let o = sigid::Options {
        rf_hz: abs,
        lo_hz: 0.0,
        hi_hz: 0.0,
    };
    for (i, w) in y.chunks_exact(n).enumerate() {
        let r = sigid::identify(w, orate, &o);
        let t0 = Instant::now();
        let v = sigid::identify_verified(w, orate, &o, sigid::MAX_TRIES);
        let name = |r: &sigid::IdResult| {
            r.cands
                .first()
                .map(|c| format!("{} {:.2} dec {:?}", c.name, c.confidence, c.decodes))
                .unwrap_or("-".into())
        };
        println!(
            "{:5.1} s  plain: {:<40} verified: {:<40} {:.0} ms  [{}]",
            i as f64 * 1.2,
            name(&r),
            name(&v),
            t0.elapsed().as_secs_f64() * 1e3,
            r.summary
        );
    }
}
