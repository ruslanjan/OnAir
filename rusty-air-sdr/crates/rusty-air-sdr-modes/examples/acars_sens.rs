// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ACARS sensitivity: the share of the blocks of the test signal that decode, against the SNR.
//!
//!   cargo run --profile ci -p rusty-air-sdr-modes --no-default-features --example acars_sens -- \
//!       [--snr FROM:TO:STEP] [--seconds N] [--seeds N] [--offset HZ] [--ppm N] [--noise-only 1]
//!       [--tail SECONDS]
//!
//! The SNR is the power of the signal while it is on over the noise in 8 kHz (as `perf_curves` and
//! docs/PERFORMANCE.md count it). "wrong" counts blocks that came out but were not sent like that;
//! "bits_repaired" is the share of the bits of the good blocks that the decoder turned (near the raw bit
//! error rate of the demodulator when most blocks decode). `--tail` is how long the carrier stays after the
//! DEL that ends a block, its 3 ms fall included (6 ms by default; transmitters on the air may key off
//! right after the DEL).

use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};
use rusty_air_sdr_modes::acars::{AcarsGen, AcarsReceiver, GenOptions};

struct Rng(u64);
impl Rng {
    fn uni(&mut self) -> f64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        (x.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 / (1u64 << 53) as f64
    }
    fn gauss(&mut self) -> f32 {
        let u = self.uni().max(1e-300);
        let v = self.uni();
        ((-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()) as f32
    }
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map_or("", |(_, v)| v.as_str())
}

fn arg(name: &str) -> Option<String> {
    let a: Vec<String> = std::env::args().collect();
    a.iter()
        .position(|x| x == name)
        .and_then(|i| a.get(i + 1).cloned())
}

fn main() {
    let num = |n: &str, d: f64| arg(n).and_then(|v| v.parse().ok()).unwrap_or(d);
    let seconds = num("--seconds", 120.0);
    let seeds = num("--seeds", 4.0) as u64;
    let (offset, ppm) = (num("--offset", 0.0), num("--ppm", 0.0));
    let noise_only = num("--noise-only", 0.0) > 0.0;
    let tail_s = num("--tail", 0.006);
    let range = arg("--snr").unwrap_or_else(|| "4:12:1".into());
    let r: Vec<f64> = range.split(':').filter_map(|v| v.parse().ok()).collect();
    let (from, to, step) = (r[0], *r.get(1).unwrap_or(&r[0]), *r.get(2).unwrap_or(&1.0));
    println!("snr_db  sent  good  wrong  share  bits_repaired");
    let mut snr = from;
    while snr <= to + 1e-9 {
        let (mut sent, mut good, mut wrong) = (0usize, 0usize, 0usize);
        let (mut fixed, mut bits) = (0usize, 0usize);
        for seed in 1..=seeds {
            let opt = GenOptions {
                seed,
                freq_hz: offset,
                sro_ppm: ppm,
                tail_s,
                ..Default::default()
            };
            let (amp, depth) = (opt.amp as f64, opt.depth as f64);
            // power while on: carrier and both sidebands; noise given in 8 kHz, spread over 48 kHz
            let on = amp * amp * (1.0 + depth * depth / 2.0);
            let sd = ((on / 10f64.powf(snr / 10.0) * 6.0 / 2.0).sqrt()) as f32;
            let mut g = AcarsGen::new(opt);
            let mut rx = AcarsReceiver::new();
            rx.join_blocks = false;
            let mut noise =
                Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (snr * 64.0) as i64 as u64 | 1);
            let mut buf = vec![Complex32::default(); 4096];
            let mut out = RxOutput::default();
            let mut decodes = Vec::new();
            let total = (seconds * 48_000.0) as usize;
            let mut done = 0;
            while done < total {
                let n = buf.len().min(total - done);
                g.generate(&mut buf[..n]);
                if noise_only {
                    buf[..n].fill(Complex32::default());
                }
                for v in &mut buf[..n] {
                    *v += Complex32::new(noise.gauss() * sd, noise.gauss() * sd);
                }
                out.clear();
                Receiver::process(&mut rx, &buf[..n], &mut out);
                decodes.append(&mut out.decodes);
                done += n;
            }
            let all: Vec<(String, String, String)> = g
                .sent
                .iter()
                .filter(|(t, _)| *t + 0.7 < seconds)
                .map(|(_, s)| {
                    let text = s.text.clone().unwrap_or_default();
                    (
                        s.reg.trim_start_matches('.').to_string(),
                        String::from_utf8_lossy(&s.label).into_owned(),
                        text.get(10..).unwrap_or("").to_string(),
                    )
                })
                .collect();
            if !noise_only {
                sent += all.len();
            }
            let mut j = 0;
            for d in &decodes {
                fixed += field(d, "repaired_bits").parse::<usize>().unwrap_or(0);
                bits += (field(d, "text").len() + 26) * 8;
                let gx = (
                    field(d, "reg").to_string(),
                    field(d, "label").to_string(),
                    field(d, "text").to_string(),
                );
                match all[j.min(all.len())..].iter().position(|w| *w == gx) {
                    Some(k) if !noise_only => {
                        j += k + 1;
                        good += 1;
                    }
                    _ => {
                        // a block sent in the last 0.7 s is not in `all`: not wrong
                        if noise_only
                            || !g.sent.iter().any(|(_, s)| {
                                s.text
                                    .as_deref()
                                    .is_some_and(|t| t.get(10..) == Some(gx.2.as_str()))
                            })
                        {
                            wrong += 1;
                            eprintln!("wrong: {}", d.summary);
                        }
                    }
                }
            }
        }
        println!(
            "{snr:6.1} {sent:5} {good:5} {wrong:6}  {:.3}  {:.4}",
            good as f64 / sent.max(1) as f64,
            fixed as f64 / bits.max(1) as f64
        );
        snr += step;
    }
}
