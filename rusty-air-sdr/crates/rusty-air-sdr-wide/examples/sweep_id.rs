// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Live test of the identifier on a real radio: tune to each centre of a
//! list, record a few seconds (cs8), and name every signal of the span the
//! way the identifier panel's "All signals" does (`sigid::identify_all`).
//! Receive only: the RF amplifier stays off (`amp=0` is always passed to a
//! HackRF), nothing is transmitted.
//!
//! cargo run --release -p rusty-air-sdr-wide --example sweep_id -- \
//!     <hackrf|rtl> <rate Hz> <seconds> <gain dB> <out dir> <MHz[,MHz...] | start:stop:step>
//!
//! Prints one line per signal and writes `<out>/sweep.tsv`; the IQ goes to
//! `<out>/sweep_<radio>_<MHz>MHz_<rate>.cs8` (decode it again with
//! rustyairsdr-cli --file ... --rate ... --offset ...).

use rusty_air_sdr_core::{Complex32, Source};
use rusty_air_sdr_wide::sigid;
use std::io::Write;
use std::time::{Duration, Instant};

fn centres(s: &str) -> Vec<f64> {
    if let Some((a, rest)) = s.split_once(':') {
        let (b, st) = rest.split_once(':').expect("start:stop:step");
        let (a, b, st): (f64, f64, f64) =
            (a.parse().unwrap(), b.parse().unwrap(), st.parse().unwrap());
        let mut v = Vec::new();
        let mut f = a;
        while f <= b + 1e-9 {
            v.push(f);
            f += st;
        }
        v
    } else {
        s.split(',').map(|x| x.trim().parse().unwrap()).collect()
    }
}

fn read_n(src: &mut dyn Source, n: usize) -> Vec<Complex32> {
    let mut out = vec![Complex32::new(0.0, 0.0); n];
    let mut got = 0;
    let mut buf = vec![Complex32::new(0.0, 0.0); 65536];
    let t0 = Instant::now();
    while got < n {
        let k = src.read(&mut buf).expect("read");
        if k == 0 {
            std::thread::sleep(Duration::from_millis(2));
            if t0.elapsed() > Duration::from_secs(30) {
                panic!("radio stopped sending");
            }
            continue;
        }
        let k = k.min(n - got);
        out[got..got + k].copy_from_slice(&buf[..k]);
        got += k;
    }
    out
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    if a.len() < 7 {
        eprintln!("usage: sweep_id <hackrf|rtl> <rate> <seconds> <gain> <outdir> <centres MHz>");
        std::process::exit(2);
    }
    let radio = a[1].as_str();
    let tag = radio.split(':').next().unwrap_or(radio);
    let rate: f64 = a[2].parse().unwrap();
    let secs: f64 = a[3].parse().unwrap();
    let gain: f32 = a[4].parse().unwrap();
    let out = std::path::PathBuf::from(&a[5]);
    std::fs::create_dir_all(&out).unwrap();
    let list = centres(&a[6]);
    let mut src: Box<dyn Source> = match radio {
        "hackrf" => rusty_air_sdr_sdr::open(
            "hackrf",
            &format!("rate={rate},amp=0,freq={}", list[0] * 1e6),
            rate,
        )
        .expect("open hackrf"),
        "rtl" => Box::new(
            rusty_air_sdr_source::rtlusb::RtlUsbSource::open_with(
                0,
                rusty_air_sdr_source::rtlusb::RtlUsbConfig {
                    sample_rate: rate as u32,
                    center: list[0] * 1e6,
                    gain: Some(gain),
                    ..Default::default()
                },
            )
            .expect("open rtl"),
        ),
        // another driver of rusty-air-sdr-sdr (bandsim for a dry run)
        other => {
            let (d, args) = other.split_once(':').unwrap_or((other, ""));
            rusty_air_sdr_sdr::open(d, args, rate).expect("open")
        }
    };
    src.set_gain(Some(gain)).expect("gain");
    let fs = src.sample_rate();
    eprintln!("{} at {fs} S/s", src.describe());
    let mut tsv = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(out.join("sweep.tsv"))
        .unwrap();
    for mhz in list {
        let f = src.set_center_frequency(mhz * 1e6).expect("tune");
        let _ = read_n(src.as_mut(), (fs * 0.4) as usize); // settle
        let n = (fs * secs) as usize;
        let x = read_n(src.as_mut(), n);
        let name = out.join(format!("sweep_{tag}_{mhz:.3}MHz_{}.cs8", fs as u64));
        let mut bytes = Vec::with_capacity(n * 2);
        let mut peak = 0f32;
        for s in &x {
            peak = peak.max(s.re.abs()).max(s.im.abs());
            bytes.push((s.re * 127.0).round().clamp(-127.0, 127.0) as i8 as u8);
            bytes.push((s.im * 127.0).round().clamp(-127.0, 127.0) as i8 as u8);
        }
        std::fs::write(&name, &bytes).unwrap();
        // the identifier panel captures 2 s
        let m = n.min((fs * 2.0) as usize);
        let t0 = Instant::now();
        let found = sigid::identify_all(&x[..m], fs, f, 12, |_| true);
        println!(
            "== {:.3} MHz: {} signals, peak {peak:.2}, {:.1} s",
            f / 1e6,
            found.len(),
            t0.elapsed().as_secs_f64()
        );
        for (reg, r) in &found {
            let c = r.cands.first();
            let line = format!(
                "{:.3}\t{:.4}\t{:+.0}\t{:.1}\t{:.1}\t{}\t{}\t{:.2}\t{}\t{}",
                f / 1e6,
                (f + reg.centre_hz) / 1e6,
                reg.centre_hz,
                reg.bw_hz / 1e3,
                reg.snr_db,
                c.map(|c| c.name.as_str()).unwrap_or("-"),
                c.and_then(|c| c.mode).map(|m| m.0).unwrap_or("-"),
                c.map(|c| c.confidence).unwrap_or(0.0),
                c.and_then(|c| c.decodes)
                    .map(|d| d.to_string())
                    .unwrap_or("-".into()),
                r.summary
            );
            println!("{line}");
            writeln!(tsv, "{tag}\t{line}").unwrap();
        }
    }
}
