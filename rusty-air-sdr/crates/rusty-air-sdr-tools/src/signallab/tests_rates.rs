// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Continuous FSK / GMSK control channels at common rates, as a channel
//! capture of the app gives them (finding F32: a 3600 Bd SmartNet control
//! channel read "FSK, 18.9 Bd, 3 Hz wide, offset -10630 Hz").

use super::testgen::{GenSpec, generate};
use super::*;
use crate::util::Cf;

/// A continuous stream of `secs` seconds.
fn stream(m: Mod, fs: f64, baud: f64, h: f64, secs: f64, seed: u64) -> Vec<Cf> {
    let bits_per_frame = 32 + 16 + 8 * 30;
    let frames = ((secs * baud) / bits_per_frame as f64).ceil() as usize;
    let g = GenSpec {
        modulation: m,
        order: 2,
        fs,
        baud,
        h,
        snr_db: 20.0,
        sync: string_to_bits("0010110111010100"),
        payload_bytes: 30,
        frames,
        gap_sec: 0.0,
        seed,
        ..Default::default()
    };
    generate(&g).0
}

/// Add a narrow line at `hz`, `rel_db` over the signal's mean power.
fn add_line(x: &mut [Cf], fs: f64, hz: f64, rel_db: f64) {
    let p: f64 = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len() as f64;
    let a = (p * 10f64.powf(rel_db / 10.0)).sqrt();
    for (i, v) in x.iter_mut().enumerate() {
        let ph = std::f64::consts::TAU * hz * i as f64 / fs;
        *v += Cf::new((a * ph.cos()) as f32, (a * ph.sin()) as f32);
    }
}

fn check(name: &str, x: &[Cf], fs: f64, baud: f64, bw: (f64, f64)) {
    let a = analyse(x, fs, &Options::default());
    let txt = a.log.join("\n");
    assert!(
        (a.rate.baud - baud).abs() < baud * 0.02,
        "{name}: {} Bd\n{txt}",
        a.rate.baud
    );
    assert!(
        a.channel.bw99_hz > bw.0 && a.channel.bw99_hz < bw.1,
        "{name}: {} Hz wide\n{txt}",
        a.channel.bw99_hz
    );
    assert!(
        a.channel.offset_hz.abs() < 600.0,
        "{name}: offset {}\n{txt}",
        a.channel.offset_hz
    );
    assert!(
        matches!(a.used_mod, Mod::Fsk | Mod::Msk | Mod::Gmsk),
        "{name}: {:?}\n{txt}",
        a.used_mod
    );
}

#[test]
fn smartnet_like_2fsk_3600() {
    // 3600 Bd, +-1250 Hz (h 0.69), at the channel rate of the app (36 kS/s)
    let fs = 36_000.0;
    let x = stream(Mod::Fsk, fs, 3600.0, 0.69, 2.0, 3);
    check("clean", &x, fs, 3600.0, (3_000.0, 12_000.0));
    let mut y = x.clone();
    add_line(&mut y, fs, -10_630.0, 6.0);
    check("with a spur", &y, fs, 3600.0, (3_000.0, 12_000.0));
    let mut z = x.clone();
    add_line(&mut z, fs, 0.0, 3.0);
    check("with a DC line", &z, fs, 3600.0, (3_000.0, 12_000.0));
    // through the channel filter of the app (12.5 kHz): the noise outside
    // the passband is lower than inside
    let f = low_pass(&x, fs, 7_000.0);
    check("filtered", &f, fs, 3600.0, (3_000.0, 12_000.0));
}

/// A windowed-sinc low pass (no decimation).
fn low_pass(x: &[Cf], fs: f64, cut_hz: f64) -> Vec<Cf> {
    let taps = 129usize;
    let c = (taps / 2) as f64;
    let h: Vec<f32> = (0..taps)
        .map(|i| {
            let t = i as f64 - c;
            let s = if t == 0.0 {
                2.0 * cut_hz / fs
            } else {
                (std::f64::consts::TAU * cut_hz / fs * t).sin() / (std::f64::consts::PI * t)
            };
            let w = 0.54 - 0.46 * (std::f64::consts::TAU * i as f64 / (taps - 1) as f64).cos();
            (s * w) as f32
        })
        .collect();
    (0..x.len())
        .map(|n| {
            let mut a = Cf::new(0.0, 0.0);
            for (k, hk) in h.iter().enumerate() {
                if let Some(v) = (n + k).checked_sub(taps / 2).and_then(|j| x.get(j)) {
                    a += *v * *hk;
                }
            }
            a
        })
        .collect()
}

#[test]
fn gmsk_and_fsk_at_other_rates() {
    for (m, baud, fs, h) in [
        (Mod::Gmsk, 3600.0, 36_000.0, 0.5),
        (Mod::Gmsk, 9600.0, 96_000.0, 0.5),
        (Mod::Fsk, 1200.0, 24_000.0, 1.0),
        (Mod::Fsk, 4800.0, 48_000.0, 0.8),
    ] {
        let x = stream(m, fs, baud, h, 1.5, 5);
        check(
            &format!("{m:?} {baud}"),
            &x,
            fs,
            baud,
            (baud * 0.5, baud * 4.0),
        );
    }
}

/// A real full-band capture (cs8): a DC spike 32 dB over the floor at the
/// centre, a DMR base station (4FSK, 4800 Bd) 19 dB over the floor at
/// +172.6 kHz. Signal Lab took the DC spike for the signal. Run with `SIGNALLAB_CLIP=<file.cs8> cargo test --release
/// -p rusty-air-sdr-tools -- --ignored real_clip` (the clip is not in the
/// repository).
#[test]
#[ignore]
fn real_clip_dmr_beside_the_dc_spike() {
    let Ok(path) = std::env::var("SIGNALLAB_CLIP") else {
        return;
    };
    let fs = 2.4e6;
    let raw = std::fs::read(path).unwrap();
    let n = (0.4 * fs) as usize;
    let x: Vec<Cf> = raw
        .chunks_exact(2)
        .take(n)
        .map(|c| Cf::new(f32::from(c[0] as i8) / 128.0, f32::from(c[1] as i8) / 128.0))
        .collect();
    let a = analyse(&x, fs, &Options::default());
    let txt = a.log.join("\n");
    assert!((a.channel.offset_hz - 172_600.0).abs() < 3_000.0, "{txt}");
    assert!(
        a.channel.bw99_hz > 6_000.0 && a.channel.bw99_hz < 16_000.0,
        "{txt}"
    );
    assert!(a.used_mod.is_fsk(), "{txt}");
    // the symbol rate is not checked: in this clip the 4800 Bd line of the
    // frequency is not stronger than the others (8.5 dB over the median,
    // the line at 4374 Hz 9.4 dB), so no blind method finds it for sure
}
