// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Deterministic white noise.
pub(super) struct Lcg(pub(super) u64);
impl Lcg {
    pub(super) fn next(&mut self) -> f32 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 40) as f32 / (1u64 << 24) as f32) * 2.0 - 1.0
    }
}

pub(super) fn rms(x: &[f32]) -> f32 {
    (x.iter().map(|v| v * v).sum::<f32>() / x.len().max(1) as f32).sqrt()
}

pub(super) fn mono_to_st(x: &[f32]) -> Vec<f32> {
    x.iter().flat_map(|&v| [v, v]).collect()
}

/// Power of a tone at `hz` in `x` (Goertzel-like projection).
pub(super) fn tone_amp(x: &[f32], hz: f32, rate: f32) -> f32 {
    let (mut c, mut s) = (0.0f32, 0.0f32);
    for (i, v) in x.iter().enumerate() {
        let p = 2.0 * PI * hz * i as f32 / rate;
        c += v * p.cos();
        s += v * p.sin();
    }
    2.0 * (c * c + s * s).sqrt() / x.len() as f32
}

#[test]
fn off_is_bit_exact() {
    let mut c = CleanupChain::new(48000);
    let mut r = Lcg(1);
    let x: Vec<f32> = (0..4000).map(|_| r.next()).collect();
    let mut y = x.clone();
    c.process(&mut y);
    assert_eq!(x, y);
}

#[test]
fn fft_known_answer() {
    let f = Fft::new(8);
    let mut re = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let mut im = [0.0; 8];
    f.run(&mut re, &mut im);
    assert!(re.iter().all(|&v| (v - 1.0).abs() < 1e-6));
    let mut re: Vec<f32> = (0..8).map(|i| (2.0 * PI * i as f32 / 8.0).cos()).collect();
    let mut im = vec![0.0; 8];
    f.run(&mut re, &mut im);
    assert!((re[1] - 4.0).abs() < 1e-4 && (re[7] - 4.0).abs() < 1e-4 && re[0].abs() < 1e-4);
}

#[test]
fn auto_notch_removes_a_whistle() {
    let rate = 48000.0;
    let mut c = CleanupChain::new(48000);
    c.set(CleanupSettings {
        master: true,
        auto_notch: true,
        ..Default::default()
    });
    let mut r = Lcg(2);
    let n = 48000 * 3;
    let x: Vec<f32> = (0..n)
        .map(|i| 0.3 * (2.0 * PI * 1234.0 * i as f32 / rate).sin() + 0.02 * r.next())
        .collect();
    let mut st = mono_to_st(&x);
    c.process(&mut st);
    let out: Vec<f32> = st.chunks(2).map(|f| f[0]).collect();
    let tail = &out[n - 24000..];
    let a = tone_amp(tail, 1234.0, rate);
    assert!(a < 0.3 * 0.125, "tone left {a}"); // at least 18 dB down (the limit of the C++ test)
    assert!(
        c.stats()
            .notch_hz
            .iter()
            .any(|&h| (h - 1234.0).abs() < 15.0),
        "{:?}",
        c.stats()
    );
}

#[test]
fn manual_notch() {
    let rate = 8000.0;
    let mut c = CleanupChain::new(8000);
    c.set(CleanupSettings {
        master: true,
        notch: true,
        notch_hz: 1000.0,
        notch_width: 0.3,
        ..Default::default()
    });
    let n = 16000;
    let x: Vec<f32> = (0..n)
        .map(|i| {
            let t = i as f32 / rate;
            0.3 * (2.0 * PI * 1000.0 * t).sin() + 0.3 * (2.0 * PI * 400.0 * t).sin()
        })
        .collect();
    let mut st = mono_to_st(&x);
    c.process(&mut st);
    let out: Vec<f32> = st.chunks(2).map(|f| f[0]).skip(8000).collect();
    assert!(tone_amp(&out, 1000.0, rate) < 0.01);
    assert!(tone_amp(&out, 400.0, rate) > 0.27);
}

#[test]
fn noise_reduction_lowers_steady_noise() {
    let mut c = CleanupChain::new(16000);
    c.set(CleanupSettings {
        master: true,
        nr: true,
        nr_strength: 1.0,
        ..Default::default()
    });
    let mut r = Lcg(3);
    let x: Vec<f32> = (0..16000 * 4).map(|_| 0.1 * r.next()).collect();
    let mut st = mono_to_st(&x);
    c.process(&mut st);
    let out: Vec<f32> = st.chunks(2).map(|f| f[0]).collect();
    let before = rms(&x[48000..]);
    let after = rms(&out[48000..]);
    assert!(after < before * 0.3, "{before} -> {after}"); // > 10 dB
    assert!(c.stats().nr_gain_db < -10.0);
}

#[test]
fn leveller_brings_quiet_speech_up_and_limits() {
    let mut c = CleanupChain::new(8000);
    c.set(CleanupSettings {
        master: true,
        level: true,
        level_amount: 1.0,
        level_hold: false,
        ..Default::default()
    });
    let x: Vec<f32> = (0..8000 * 6)
        .map(|i| 0.01 * (i as f32 * 0.3).sin())
        .collect(); // -43 dBFS
    let mut st = mono_to_st(&x);
    c.process(&mut st);
    let out: Vec<f32> = st.chunks(2).map(|f| f[0]).collect();
    let db = 20.0 * rms(&out[40000..]).log10();
    assert!(db > -28.0, "{db}"); // up by the 18 dB limit
    let mut c = CleanupChain::new(8000);
    c.set(CleanupSettings {
        master: true,
        level: true,
        ..Default::default()
    });
    let mut loud = mono_to_st(&vec![3.0f32; 8000]);
    c.process(&mut loud);
    // the master switch fades in over some ms: dry sound passes until then
    assert!(loud[4000..].iter().all(|v| v.abs() <= 1.0));
}

#[test]
fn gate_closes_on_noise_and_opens_on_speech() {
    let mut c = CleanupChain::new(8000);
    c.set(CleanupSettings {
        master: true,
        gate: true,
        ..Default::default()
    });
    let mut r = Lcg(4);
    let mut st = mono_to_st(&(0..8000 * 6).map(|_| 0.003 * r.next()).collect::<Vec<_>>());
    c.process(&mut st);
    assert!(!c.stats().gate_open);
    assert!(rms(&st[st.len() - 8000..]) < 0.0002);
    let mut sp = mono_to_st(
        &(0..4000)
            .map(|i| 0.3 * (i as f32 * 0.2).sin())
            .collect::<Vec<_>>(),
    );
    c.process(&mut sp);
    assert!(c.stats().gate_open);
}

#[test]
fn sub_audible_tone_removed() {
    let rate = 8000.0;
    let mut c = CleanupChain::new(8000);
    c.set(CleanupSettings {
        master: true,
        sub_hp: true,
        ..Default::default()
    });
    let x: Vec<f32> = (0..16000)
        .map(|i| {
            0.2 * (2.0 * PI * 100.0 * i as f32 / rate).sin()
                + 0.2 * (2.0 * PI * 1000.0 * i as f32 / rate).sin()
        })
        .collect();
    let mut st = mono_to_st(&x);
    c.process(&mut st);
    let out: Vec<f32> = st.chunks(2).map(|f| f[0]).skip(8000).collect();
    assert!(tone_amp(&out, 100.0, rate) < 0.002);
    assert!(tone_amp(&out, 1000.0, rate) > 0.18);
}

#[test]
fn every_stage_survives_bad_input() {
    for p in AudioProfile::ALL {
        let mut c = CleanupChain::new(22050);
        c.set(p.preset().with_master(true));
        let mut r = Lcg(5);
        let mut x: Vec<f32> = (0..30000).map(|_| r.next() * 2.0).collect();
        x[100] = f32::NAN;
        x[200] = f32::INFINITY;
        c.process(&mut x);
        c.process(&mut []);
        c.process(&mut [0.5]);
        assert!(x.iter().all(|v| v.is_finite()), "{p:?}");
    }
}

#[test]
fn same_output_for_any_block_size() {
    let mut r = Lcg(6);
    let x: Vec<f32> = mono_to_st(&(0..20000).map(|_| 0.2 * r.next()).collect::<Vec<_>>());
    let s = AudioProfile::Nfm.preset().with_master(true);
    let run = |bs: usize| {
        let mut c = CleanupChain::new(16000);
        c.set(s.clone());
        let mut y = x.clone();
        for ch in y.chunks_mut(bs) {
            c.process(ch);
        }
        y
    };
    let a = run(2 * 4096);
    // Stage control steps of 32 samples start per call, so only block sizes
    // that keep that grid give the same bits.
    assert_eq!(a, run(2 * 1024));
    assert_eq!(a, run(2 * 64));
}

#[test]
fn settings_clamp() {
    let s = CleanupSettings {
        nr_strength: 9.0,
        notch_hz: f32::NAN,
        ..Default::default()
    }
    .clamped();
    assert_eq!(s.nr_strength, 1.0);
    assert_eq!(s.notch_hz, 1000.0);
}
