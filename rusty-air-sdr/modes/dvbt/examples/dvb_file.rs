// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Runs the DVB receivers over an IQ file, as the engine would feed them: the file's samples are shifted by
//! `--offset` and resampled to the mode's rate (64/7 Msps). `--radio <rate>` first cuts the file down to what a
//! slower radio would pass (a wide recording seen through a 2.4 Msps RTL-SDR, say); `--snr` adds white noise at the
//! radio's rate. Prints every decode and the status line once a second.
//!
//! `cargo run --release -p rusty-air-sdr-mode-dvbt --example dvb_file -- <file> <cf32|ci16|cs8|cu8> <rate>
//!  [--radio <rate>] [--offset <Hz>] [--snr <dB>] [--mode dvb|tv_auto] [--seconds <s>] [--param key=value]... [--conj]`
use rusty_air_sdr_core::{Complex32, RxOutput};
use rusty_air_sdr_dsp::Channelizer;
use rusty_air_sdr_mode_dvbt::MODES;
use rusty_air_sdr_mode_dvbt::receiver::RATE;
use std::io::Read;

fn read(path: &str, fmt: &str, max: usize) -> Vec<Complex32> {
    let mut f = std::fs::File::open(path).expect("open");
    let mut raw = Vec::new();
    let per = match fmt {
        "cf32" => 8,
        "ci16" => 4,
        _ => 2,
    };
    f.by_ref()
        .take((max * per) as u64)
        .read_to_end(&mut raw)
        .expect("read");
    raw.chunks_exact(per)
        .map(|c| match fmt {
            "cf32" => Complex32::new(
                f32::from_le_bytes([c[0], c[1], c[2], c[3]]),
                f32::from_le_bytes([c[4], c[5], c[6], c[7]]),
            ),
            "ci16" => Complex32::new(
                i16::from_le_bytes([c[0], c[1]]) as f32 / 32768.0,
                i16::from_le_bytes([c[2], c[3]]) as f32 / 32768.0,
            ),
            "cs8" => Complex32::new(c[0] as i8 as f32 / 128.0, c[1] as i8 as f32 / 128.0),
            _ => Complex32::new((c[0] as f32 - 127.5) / 128.0, (c[1] as f32 - 127.5) / 128.0),
        })
        .collect()
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    if a.len() < 4 {
        eprintln!(
            "usage: dvb_file <file> <cf32|ci16|cs8|cu8> <rate> [--radio R] [--offset Hz] [--snr dB] [--mode id] [--seconds s]"
        );
        std::process::exit(2);
    }
    let opt = |k: &str| {
        a.iter()
            .position(|v| v == k)
            .and_then(|i| a.get(i + 1))
            .cloned()
    };
    let rate: f64 = a[3].parse().expect("rate");
    let radio: Option<f64> = opt("--radio").map(|v| v.parse().expect("radio"));
    let offset: f64 = opt("--offset").map_or(0.0, |v| v.parse().expect("offset"));
    let snr: Option<f64> = opt("--snr").map(|v| v.parse().expect("snr"));
    let mode = opt("--mode").unwrap_or_else(|| "dvb".into());
    let seconds: f64 = opt("--seconds").map_or(30.0, |v| v.parse().expect("seconds"));
    let mut x = read(&a[1], &a[2], (seconds * rate) as usize);
    if a.iter().any(|v| v == "--conj") {
        x.iter_mut().for_each(|v| *v = v.conj());
    }
    // the radio: the file seen through a slower radio tuned `offset` away
    let (mut y, rrate, shift_left) = match radio {
        Some(r) => {
            let mut c = Channelizer::new(rate, r, -offset);
            let mut y = Vec::new();
            c.process(&x, &mut y);
            (y, r, 0.0)
        }
        None => (x, rate, offset),
    };
    if let Some(s) = snr {
        let p = y.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / y.len().max(1) as f64;
        let sd = (p / 10f64.powf(s / 10.0) / 2.0).sqrt();
        let mut st = 0x9E37_79B9_7F4A_7C15u64;
        let mut u = || {
            st ^= st >> 12;
            st ^= st << 25;
            st ^= st >> 27;
            ((st.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        for v in y.iter_mut() {
            let r = (-2.0 * u().ln()).sqrt();
            let t = std::f64::consts::TAU * u();
            *v += Complex32::new((sd * r * t.cos()) as f32, (sd * r * t.sin()) as f32);
        }
    }
    // the engine: shift and resample to the mode's rate
    let mut ch = Channelizer::new(rrate, RATE, -shift_left);
    let m = MODES.iter().find(|m| m.info.id.0 == mode).expect("mode");
    let mut rx = (m.receiver)();
    for (i, v) in a.iter().enumerate() {
        if v == "--param"
            && let Some((k, val)) = a.get(i + 1).and_then(|p| p.split_once('='))
        {
            rx.set_param(k, val).expect("param");
        }
    }
    let mut out = RxOutput::default();
    let block = (rrate / 50.0) as usize;
    let mut z = Vec::new();
    let mut next_print = 1.0;
    let t0 = std::time::Instant::now();
    for (i, c) in y.chunks(block.max(1)).enumerate() {
        ch.process(c, &mut z);
        rx.process(&z, &mut out);
        let t = (i + 1) as f64 * block as f64 / rrate;
        for d in out.decodes.drain(..) {
            println!("{t:6.2} s  {}  {:?}", d.summary, d.fields);
        }
        if t >= next_print {
            let st = rx.status();
            println!(
                "{t:6.2} s  status: {} (SNR {:?}, level {:.1} dB)",
                st.text, st.snr_db, st.level_db
            );
            next_print += 1.0;
        }
    }
    let st = rx.status();
    println!(
        "end: {:.2} s of signal in {:.2} s | locked {} | {}",
        y.len() as f64 / rrate,
        t0.elapsed().as_secs_f64(),
        st.locked,
        st.text
    );
}
