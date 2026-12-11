// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `dmr_sens`: how the DMR receiver holds up as the signal gets worse, one line per SNR.
//!
//! The test signal of the generator, with a carrier offset, a clock error and flat Rayleigh fading if asked for, plus
//! white noise. For each SNR (carrier over noise in 12.5 kHz): the bursts that decoded and the decodes that match
//! those of the clean signal, as fractions of the clean run.
//!
//! With `--file` the signal is a recording of a strong DMR carrier instead (the noise is added to it; "clean" is the
//! recording as it is).
//!
//! ```text
//! cargo run --release -p rusty-air-sdr-mode-dmr --example dmr_sens -- --snr 3:10:0.5 --offset 600 --ppm 20 --fade 10
//! cargo run --release -p rusty-air-sdr-mode-dmr --example dmr_sens -- --file rec.cs8 --rate 2400000 --carrier 301800
//! ```

use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};
use rusty_air_sdr_mode_dmr::common::{Rng, add_noise};
use rusty_air_sdr_mode_dmr::dmr::{DmrGen, DmrReceiver, GenOptions};
use std::collections::HashMap;

struct Opts {
    snr: (f32, f32, f32),
    offset: f64,
    ppm: f64,
    fade_hz: f64,
    secs: f64,
    trials: u64,
    direct: bool,
    /// Print the fraction of each decode of the clean run.
    items: bool,
    /// No signal, only the noise: what the receiver makes of it.
    noise_only: bool,
    /// A recording (interleaved 8 bit I and Q) instead of the test signal, its sample rate and the offset of the
    /// DMR carrier from its centre (Hz).
    file: Option<String>,
    rate: f64,
    carrier: f64,
}

/// What a run gave: the decodes by their text and the good bursts.
struct Got {
    items: HashMap<String, usize>,
    good: u64,
    failed: u64,
}

/// Flat Rayleigh fading: complex Gaussian noise through three one-pole filters at the Doppler spread, unit mean power.
struct Fade {
    rng: Rng,
    a: f32,
    s: [Complex32; 3],
    gain: f32,
}

impl Fade {
    fn new(hz: f64, seed: u64) -> Fade {
        let a = (-2.0 * std::f64::consts::PI * hz / 48_000.0).exp() as f32;
        let mut f = Fade {
            rng: Rng::new(seed),
            a,
            s: [Complex32::default(); 3],
            gain: 1.0,
        };
        // settle, then measure the gain
        let n = (48_000.0 * 20.0 / hz.max(0.5)) as usize;
        for _ in 0..n {
            f.step();
        }
        let mut p = 0.0f64;
        for _ in 0..n {
            p += f64::from(f.step().norm_sqr());
        }
        f.gain = (n as f64 / p.max(1e-30)).sqrt() as f32;
        f
    }
    fn step(&mut self) -> Complex32 {
        let mut x = Complex32::new(self.rng.gauss(), self.rng.gauss());
        for s in &mut self.s {
            *s = *s * self.a + x * (1.0 - self.a);
            x = *s;
        }
        x * self.gain
    }
}

/// The channel of a recording at 48 kHz: mixed down from `carrier`, averaged and filtered. With its power while the
/// carrier is on (the samples above a quarter of the 95th percentile).
fn load(path: &str, rate: f64, carrier: f64) -> (Vec<Complex32>, f32) {
    let raw = std::fs::read(path).unwrap_or_else(|e| {
        eprintln!("{path}: {e}");
        std::process::exit(1)
    });
    let dec = (rate / 48_000.0).round() as usize;
    assert!(
        dec >= 1 && (rate / dec as f64 - 48_000.0).abs() < 1.0,
        "the rate must be a multiple of 48 kHz"
    );
    // average down to 240 kHz or less, then a filter at 12 kHz
    let first = (1..=dec)
        .rev()
        .find(|d| dec.is_multiple_of(*d) && dec / d >= 5.min(dec))
        .unwrap_or(1);
    let second = dec / first;
    let mid_rate = (rate / first as f64) as f32;
    let mut fir = rusty_air_sdr_dsp::Fir::new(rusty_air_sdr_dsp::fir::lowpass_taps(
        12_000.0 / mid_rate,
        10_000.0 / mid_rate,
    ));
    let step = -2.0 * std::f64::consts::PI * carrier / rate;
    let (mut acc, mut out) = (Complex32::default(), Vec::new());
    for (i, iq) in raw.chunks_exact(2).enumerate() {
        let ph = step * i as f64;
        let x = Complex32::new(
            f32::from(iq[0] as i8) / 128.0,
            f32::from(iq[1] as i8) / 128.0,
        );
        acc += x * Complex32::new(ph.cos() as f32, ph.sin() as f32);
        if (i + 1) % first == 0 {
            let y = fir.process_sample(acc / first as f32);
            acc = Complex32::default();
            if (i + 1) / first % second == 0 {
                out.push(y);
            }
        }
    }
    let mut p: Vec<f32> = out.iter().map(|c| c.norm_sqr()).collect();
    p.sort_by(f32::total_cmp);
    let gate = 0.25 * p[p.len() * 95 / 100];
    let on: Vec<f32> = p.into_iter().filter(|&v| v > gate).collect();
    let power = on.iter().sum::<f32>() / on.len().max(1) as f32;
    (out, power)
}

fn run(o: &Opts, snr_db: Option<f32>, seed: u64) -> Got {
    if let Some((sig, power)) = FILE.get() {
        return run_file(sig, *power, snr_db, seed);
    }
    let amp = 0.5f32;
    let mut g = DmrGen::new(GenOptions {
        direct: o.direct,
        amp,
        ppm: o.ppm,
        offset_hz: o.offset,
        seed: 1,
    });
    let mut rx = DmrReceiver::new();
    let mut rng = Rng::new(1000 + seed);
    let mut fade = (o.fade_hz > 0.0 && snr_db.is_some()).then(|| Fade::new(o.fade_hz, 77 + seed));
    let var = snr_db.map_or(0.0, |s| {
        amp * amp / 10f32.powf(s / 10.0) * (48_000.0 / 12_500.0)
    });
    let total = (o.secs * 48_000.0) as usize;
    let mut buf = vec![Complex32::default(); 4800];
    let mut out = RxOutput::default();
    let mut got = Got {
        items: HashMap::new(),
        good: 0,
        failed: 0,
    };
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        if let Some(f) = &mut fade {
            for v in &mut buf[..n] {
                *v *= f.step();
            }
        }
        if o.noise_only && snr_db.is_some() {
            buf[..n].fill(Complex32::default());
        }
        add_noise(&mut rng, &mut buf[..n], var);
        out.clear();
        Receiver::process(&mut rx, &buf[..n], &mut out);
        for d in &out.decodes {
            *got.items.entry(d.summary.clone()).or_default() += 1;
        }
        done += n;
    }
    let c = rx.counts();
    (got.good, got.failed) = (c.0, c.1);
    got
}

static FILE: std::sync::OnceLock<(Vec<Complex32>, f32)> = std::sync::OnceLock::new();

/// As `run` for a recording: the noise is added to the channel at 48 kHz.
fn run_file(sig: &[Complex32], power: f32, snr_db: Option<f32>, seed: u64) -> Got {
    let mut rx = DmrReceiver::new();
    let mut rng = Rng::new(1000 + seed);
    let var = snr_db.map_or(0.0, |s| {
        power / 10f32.powf(s / 10.0) * (48_000.0 / 12_500.0)
    });
    let mut out = RxOutput::default();
    let mut got = Got {
        items: HashMap::new(),
        good: 0,
        failed: 0,
    };
    for block in sig.chunks(4800) {
        let mut buf = block.to_vec();
        add_noise(&mut rng, &mut buf, var);
        out.clear();
        Receiver::process(&mut rx, &buf, &mut out);
        for d in &out.decodes {
            *got.items.entry(d.summary.clone()).or_default() += 1;
        }
    }
    let c = rx.counts();
    (got.good, got.failed) = (c.0, c.1);
    got
}

fn main() {
    let mut o = Opts {
        snr: (3.0, 10.0, 1.0),
        offset: 0.0,
        ppm: 0.0,
        fade_hz: 0.0,
        secs: 60.0,
        trials: 3,
        direct: false,
        items: false,
        noise_only: false,
        file: None,
        rate: 2_400_000.0,
        carrier: 0.0,
    };
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let v = it.next().unwrap_or_default();
        let f = || v.parse::<f64>().expect("a number");
        match a.as_str() {
            "--snr" => {
                let p: Vec<f32> = v
                    .split(':')
                    .map(|x| x.parse().expect("lo:hi:step"))
                    .collect();
                o.snr = (p[0], p[1], p[2]);
            }
            "--offset" => o.offset = f(),
            "--ppm" => o.ppm = f(),
            "--fade" => o.fade_hz = f(),
            "--secs" => o.secs = f(),
            "--trials" => o.trials = f() as u64,
            "--direct" => o.direct = v != "0",
            "--items" => o.items = v != "0",
            "--noise-only" => o.noise_only = v != "0",
            "--file" => o.file = Some(v.clone()),
            "--rate" => o.rate = f(),
            "--carrier" => o.carrier = f(),
            _ => {
                eprintln!(
                    "dmr_sens [--snr LO:HI:STEP] [--offset HZ] [--ppm PPM] [--fade HZ] [--secs S] [--trials N] [--direct 1] [--items 1] [--noise-only 1]\n         [--file IQ.cs8 --rate HZ --carrier HZ]"
                );
                std::process::exit(2);
            }
        }
    }
    if let Some(path) = &o.file {
        let (sig, power) = load(path, o.rate, o.carrier);
        o.secs = sig.len() as f64 / 48_000.0;
        let _ = FILE.set((sig, power));
    }
    let clean = run(&o, None, 0);
    let clean_n: usize = clean.items.values().sum();
    println!(
        "# offset {} Hz, clock {} ppm, fading {} Hz, {} s x {}: clean {} bursts, {} decodes",
        o.offset, o.ppm, o.fade_hz, o.secs, o.trials, clean.good, clean_n
    );
    if o.noise_only {
        let t = std::time::Instant::now();
        let g = run(&o, Some(0.0), 0);
        println!(
            "noise only, {} s: {} good bursts, {} failed, {:.2} s of processor time",
            o.secs,
            g.good,
            g.failed,
            t.elapsed().as_secs_f64()
        );
        for (k, n) in &g.items {
            println!("    {n} x {k}");
        }
        return;
    }
    println!("snr_db\tbursts\tdecodes\tfailed");
    let mut snr = o.snr.0;
    while snr <= o.snr.1 + 1e-3 {
        let (mut b, mut d, mut bad) = (0.0, 0.0, 0.0);
        let mut each: HashMap<&str, usize> = HashMap::new();
        for t in 0..o.trials {
            let g = run(&o, Some(snr), t);
            b += g.good as f64 / clean.good.max(1) as f64;
            bad += g.failed as f64 / clean.good.max(1) as f64;
            let mut m = 0;
            for (k, &n) in &clean.items {
                let got = n.min(g.items.get(k).copied().unwrap_or(0));
                m += got;
                *each.entry(k.as_str()).or_default() += got;
            }
            d += m as f64 / clean_n.max(1) as f64;
        }
        let n = o.trials as f64;
        println!("{snr:.1}\t{:.3}\t{:.3}\t{:.3}", b / n, d / n, bad / n);
        if o.items {
            let mut keys: Vec<&String> = clean.items.keys().collect();
            keys.sort();
            for k in keys {
                println!(
                    "    {:.2}  {k}",
                    each[k.as_str()] as f64 / (clean.items[k] as f64 * n)
                );
            }
        }
        snr += o.snr.2;
    }
}
