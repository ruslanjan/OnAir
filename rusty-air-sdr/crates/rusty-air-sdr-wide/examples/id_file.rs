// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Name every signal of a cs8 recording, 2 s at a time, the way the
//! identifier panel's "All signals" does (`sigid::identify_all`).
//!
//! cargo run --release -p rusty-air-sdr-wide --example id_file -- <file.cs8> <rate> <centre MHz> [start s] [windows]

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_wide::sigid;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let b = std::fs::read(&a[1]).expect("read");
    let fs: f64 = a[2].parse().unwrap();
    let f: f64 = a[3].parse::<f64>().unwrap() * 1e6;
    let start: f64 = a.get(4).map(|s| s.parse().unwrap()).unwrap_or(0.0);
    let windows: usize = a.get(5).map(|s| s.parse().unwrap()).unwrap_or(1);
    let x: Vec<Complex32> = b
        .chunks_exact(2)
        .map(|c| Complex32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0))
        .collect();
    let n = (fs * 2.0) as usize;
    for w in 0..windows {
        let s0 = (start * fs) as usize + w * n;
        if s0 + n > x.len() {
            break;
        }
        let found = sigid::identify_all(&x[s0..s0 + n], fs, f, 12, |_| true);
        println!(
            "== window at {:.1} s: {} signals",
            s0 as f64 / fs,
            found.len()
        );
        for (reg, r) in &found {
            let c = r.cands.first();
            println!(
                "{:.4}\t{:.1} kHz\t{:.1} dB\t{} [{}] conf {:.2} dec {:?}\t{}",
                (f + reg.centre_hz) / 1e6,
                reg.bw_hz / 1e3,
                reg.snr_db,
                c.map(|c| c.name.as_str()).unwrap_or("-"),
                c.and_then(|c| c.mode).map(|m| m.0).unwrap_or("-"),
                c.map(|c| c.confidence).unwrap_or(0.0),
                c.and_then(|c| c.decodes),
                r.summary
            );
            if std::env::var("ID_DEBUG").is_ok() {
                println!(
                    "\t\t\t  valid {} why {:?} mod {:?} obw {:.0} bw20 {:.0} carrier {:.1} kurt {:.2} lines {:?} headline {:?} cands {}",
                    r.f.valid,
                    r.f.why,
                    r.f.module,
                    r.f.obw_hz,
                    r.f.bw20_hz,
                    r.f.carrier_db,
                    r.f.env_kurt,
                    r.f.line_db,
                    r.headline,
                    r.cands.len()
                );
            }
            for c in r.cands.iter().skip(1).take(3) {
                println!(
                    "\t\t\t  also {} conf {:.2} dec {:?}",
                    c.name, c.confidence, c.decodes
                );
            }
        }
    }
}
