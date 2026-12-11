// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn noise(n: usize, amp: f32, seed: u64) -> Vec<Complex32> {
    let mut s = seed | 1;
    let mut r = || {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        (s >> 40) as f32 / (1u64 << 24) as f32 - 0.5
    };
    (0..n)
        .map(|_| Complex32::new(r(), r()) * (amp * 3.46))
        .collect()
}

pub(super) fn of_mode(mode: &str, secs: f64, noise_amp: f32) -> (Vec<Complex32>, f64, f64) {
    let id = ModeId(rusty_air_sdr_modes::registry::lookup(mode).unwrap().info.id.0);
    let info = rusty_air_sdr_modes::registry::info(id).unwrap();
    let mut g = rusty_air_sdr_modes::registry::generator(id).unwrap();
    let mut x = vec![Complex32::default(); (info.sample_rate * secs) as usize];
    g.generate(&mut x);
    let nz = noise(x.len(), noise_amp, 7);
    for (v, n) in x.iter_mut().zip(nz) {
        *v += n;
    }
    (x, info.sample_rate, info.default_frequency)
}

#[test]
fn table_is_complete_and_sane() {
    let s = signatures();
    assert!(known::HAND.len() > 100);
    assert!(s.len() >= known::HAND.len());
    // every registry mode has a row
    for d in rusty_air_sdr_modes::registry::all() {
        assert!(s.iter().any(|r| r.mode == Some(d.info.id)), "{}", d.info.id);
    }
    // the hand-written rows map to Rust modes where the port has them
    let mapped = known::HAND.iter().filter(|k| k.mode().is_some()).count();
    assert!(mapped * 2 > known::HAND.len(), "{mapped}");
}

#[test]
fn pocsag_test_signal() {
    let (x, fs, rf) = of_mode("pocsag", 2.0, 0.01);
    let r = identify(
        &x,
        fs,
        &Options {
            rf_hz: rf,
            ..Options::default()
        },
    );
    assert!(r.f.valid, "{}", r.f.why);
    assert!(
        matches!(r.f.module, Mod::Fsk2 | Mod::Gmsk),
        "{}",
        to_text(&r)
    );
    let top = &r.cands[0];
    assert_eq!(top.mode, Some(ModeId("pocsag")), "{}", to_text(&r));
    assert!(top.sync_hits >= 1, "{}", to_text(&r));
}

#[test]
fn ais_test_signal() {
    // As the C++ test: about 30 bursts per second on one channel. The
    // generator sends a few bursts on each channel with long gaps, so keep
    // the bursts of channel B (+25 kHz) and close the gaps to 7 ms.
    let (raw, fs, rf) = of_mode("ais", 6.5, 0.0);
    let mut x = Vec::new();
    let mut i = 0;
    while i < raw.len() {
        if raw[i].norm() < 1e-6 {
            i += 1;
            continue;
        }
        let mut e = i;
        while e < raw.len() && raw[e].norm() >= 1e-6 {
            e += 1;
        }
        let turn: f64 = raw[i..e]
            .windows(2)
            .map(|w| (w[1] * w[0].conj()).arg() as f64)
            .sum();
        if turn > 0.0 {
            x.extend_from_slice(&raw[i..e]);
            x.extend(std::iter::repeat_n(
                Complex32::default(),
                (0.007 * fs) as usize,
            ));
        }
        i = e;
    }
    assert!(x.len() as f64 > 0.8 * fs, "{}", x.len());
    for (v, n) in x.iter_mut().zip(noise(raw.len(), 0.01, 7)) {
        *v += n;
    }
    // channel B (+25 kHz)
    let r = identify(
        &x,
        fs,
        &Options {
            rf_hz: rf,
            lo_hz: 15e3,
            hi_hz: 35e3,
        },
    );
    assert!(r.f.valid, "{}", r.f.why);
    assert!((r.f.centre_hz - 25e3).abs() < 2e3, "{}", to_text(&r));
    assert!(
        r.cands
            .iter()
            .take(3)
            .any(|c| c.mode == Some(ModeId("ais"))),
        "{}",
        to_text(&r)
    );
}

#[test]
fn a_carrier_and_noise() {
    let fs = 48e3;
    let n = 96_000;
    let mut x = noise(n, 0.001, 3);
    for (i, v) in x.iter_mut().enumerate() {
        let a = 2.0 * PI * 3000.0 * i as f64 / fs;
        *v += Complex32::new(a.cos() as f32, a.sin() as f32) * 0.5;
    }
    let r = identify(&x, fs, &Options::default());
    assert_eq!(r.f.module, Mod::Carrier, "{}", to_text(&r));
    assert!((r.f.centre_hz - 3000.0).abs() < 50.0);
    let r = identify(&noise(n, 0.1, 5), fs, &Options::default());
    assert!(!r.f.valid);
    assert_eq!(r.verdict, Verdict::Unknown);
}

#[test]
fn ofdm_symbol_length() {
    // 256 carriers of QPSK, Tu 256 samples, guard 1/8, at 1 Msps
    let fs = 1e6;
    let (nfft, ng) = (256usize, 32usize);
    let mut seed = 99u64;
    let mut x = Vec::new();
    let fft = rustfft::FftPlanner::<f32>::new().plan_fft_inverse(nfft);
    for _ in 0..1500 {
        let mut b: Vec<Complex32> = (0..nfft)
            .map(|k| {
                seed = seed
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                let q = (seed >> 62) as u32;
                if k == 0 || (k > 100 && k < 156) {
                    Complex32::default()
                } else {
                    Complex32::new(
                        if q & 1 == 0 { 1.0 } else { -1.0 },
                        if q & 2 == 0 { 1.0 } else { -1.0 },
                    ) * 0.05
                }
            })
            .collect();
        fft.process(&mut b);
        x.extend_from_slice(&b[nfft - ng..]);
        x.extend_from_slice(&b);
    }
    let r = identify(&x, fs, &Options::default());
    assert_eq!(r.f.module, Mod::Ofdm, "{}", to_text(&r));
    assert!(
        (r.f.ofdm_tu_sec * fs - nfft as f64).abs() < 2.0,
        "{}",
        r.f.ofdm_tu_sec
    );
}

#[test]
fn regions_of_a_span() {
    let fs = 1e6;
    let n = 1 << 18;
    let mut x = noise(n, 0.001, 11);
    for (f0, a) in [(-200e3, 0.3f32), (150e3, 0.1)] {
        for (i, v) in x.iter_mut().enumerate() {
            let p = 2.0 * PI * f0 * i as f64 / fs;
            *v += Complex32::new(p.cos() as f32, p.sin() as f32) * a;
        }
    }
    let r = find_regions(&x, fs, 8, 10.0);
    assert_eq!(r.len(), 2, "{r:?}");
    assert!((r[0].centre_hz + 200e3).abs() < 1e3);
    assert!((r[1].centre_hz - 150e3).abs() < 1e3);
    let at = region_at(&x, fs, 150e3, 25e3);
    assert!((at.centre_hz - 150e3).abs() < 1e3);
    let none = region_at(&x, fs, 0.0, 25e3);
    assert_eq!(none.bw_hz, 25e3);
}

#[test]
fn bad_input() {
    let r = identify(&[], 48e3, &Options::default());
    assert!(!r.f.valid);
    let junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 10_000];
    let _ = identify(&junk, 48e3, &Options::default());
    let _ = identify(&junk, f64::NAN, &Options::default());
    let _ = find_regions(&junk, 48e3, 4, 6.0);
    let mut x = noise(10_000, 0.1, 1);
    x[5] = Complex32::new(1e30, -1e30);
    let _ = identify(
        &x,
        48e3,
        &Options {
            rf_hz: 1e6,
            lo_hz: 5.0,
            hi_hz: 1.0,
        },
    );
    assert_eq!(capture_seconds(48e3), 2.0);
    assert_eq!(capture_seconds(10e6), 0.6);
}

#[test]
fn smartnet_control_channel_is_offered() {
    // findings N5 and F25: a continuous 3600 Bd FSK carrier on 428.85 MHz
    // (outside the 435-438 MHz satellite band) is a Motorola Type II
    // control channel, not CubeSat telemetry
    let (x, fs, _) = of_mode("motorola_type_ii", 2.0, 0.01);
    let r = identify(
        &x,
        fs,
        &Options {
            rf_hz: 428.85e6,
            ..Options::default()
        },
    );
    assert!(r.f.valid, "{}", r.f.why);
    assert!((r.f.sym_rate - 3600.0).abs() < 40.0, "{}", to_text(&r));
    let pos = |id: &str| {
        r.cands
            .iter()
            .position(|c| c.mode.is_some_and(|m| m.0 == id))
    };
    let mt = pos("motorola_type_ii");
    assert!(mt.is_some_and(|i| i < 3), "{}", to_text(&r));
    if let Some(cs) = r.cands.iter().position(|c| c.name == "CubeSat telemetry") {
        assert!(cs > mt.unwrap(), "{}", to_text(&r));
    }
}

/// Noise with a raised, flat band of `w` Hz in the middle (`rise` dB):
/// built in the frequency domain.
fn shaped_noise(n: usize, fs: f64, w: f64, rise: f64) -> Vec<Complex32> {
    let mut s = 12345u64;
    let mut r = || {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        (s >> 11) as f64 / (1u64 << 53) as f64
    };
    let mut out = Vec::with_capacity(n);
    let m = 8192;
    let fft = rustfft::FftPlanner::<f32>::new().plan_fft_inverse(m);
    while out.len() < n {
        let mut b: Vec<Complex32> = (0..m)
            .map(|k| {
                let f = if k < m / 2 {
                    k as f64
                } else {
                    k as f64 - m as f64
                } * fs
                    / m as f64;
                let a = if f.abs() < w / 2.0 {
                    10f64.powf(rise / 20.0)
                } else {
                    1.0
                };
                let ph = 2.0 * PI * r();
                let g = (-2.0 * (r().max(1e-12)).ln()).sqrt();
                Complex32::from_polar((a * g * 1e-3) as f32, ph as f32)
            })
            .collect();
        fft.process(&mut b);
        out.extend_from_slice(&b);
    }
    out.truncate(n);
    out
}

#[test]
fn flat_noise_in_the_tuned_channel_is_noise() {
    // finding N4: a tuned channel of flat noise (on a raised part of the
    // span) read "QAM, 199 kHz wide, DVB-C"
    let fs = 2.4e6;
    let x = shaped_noise(1 << 21, fs, 1.0e6, 9.0);
    let r = identify(
        &x,
        fs,
        &Options {
            rf_hz: 429.525e6,
            lo_hz: 100e3,
            hi_hz: 300e3,
        },
    );
    assert!(!r.f.valid, "{}", to_text(&r));
    assert_eq!(r.f.module, Mod::Noise);
    assert_eq!(r.headline, "Nothing but noise here.");
    // a real 25 kHz signal in the same place is still found
    let mut y = x.clone();
    let mut ph = 0.0f64;
    let mut seed = 77u32;
    for (i, v) in y.iter_mut().enumerate() {
        if i % 10 == 0 {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
        }
        let dev = if seed >> 31 == 1 { 6e3 } else { -6e3 };
        ph += 2.0 * PI * (200e3 + dev) / fs;
        *v += Complex32::from_polar(0.05, ph as f32);
    }
    let r = identify(
        &y,
        fs,
        &Options {
            rf_hz: 429.525e6,
            lo_hz: 100e3,
            hi_hz: 300e3,
        },
    );
    assert!(r.f.valid, "{}", to_text(&r));
}
