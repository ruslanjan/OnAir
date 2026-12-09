// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the stages added in the port: the SNR of a tone in noise, the
//! CTCSS tone, the neural noise remover, the profiles and the bank.

use super::tests::{Lcg, mono_to_st, rms, tone_amp};
use super::*;

fn left(st: &[f32]) -> Vec<f32> {
    st.chunks(2).map(|f| f[0]).collect()
}

#[test]
fn noise_reduction_raises_the_snr_of_a_tone_in_noise() {
    // A keyed tone (0.25 s on, 0.25 s off, like speech): a steady tone is
    // noise to the minimum-statistics tracker, as in the C++.
    let rate = 16000.0;
    let mut c = CleanupChain::new(16000);
    c.set(CleanupSettings {
        master: true,
        nr: true,
        nr_strength: 0.8,
        ..Default::default()
    });
    let mut r = Lcg(11);
    let on = |i: usize| (i / 4000).is_multiple_of(2);
    let x: Vec<f32> = (0..16000 * 6)
        .map(|i| {
            let t = if on(i) { 0.1 } else { 0.0 };
            t * (2.0 * PI * 1000.0 * i as f32 / rate).sin() + 0.1 * r.next()
        })
        .collect();
    let mut st = mono_to_st(&x);
    c.process(&mut st);
    let out = left(&st);
    let d = c.latency();
    // SNR: tone in the middle of the on parts against the noise in the off parts
    let snr = |y: &[f32], shift: usize| {
        let (mut tone, mut noise) = (0.0, 0.0);
        for k in 6..12 {
            let a = k * 8000 + shift;
            tone += tone_amp(&y[a + 1000..a + 3000], 1000.0, rate).powi(2) / 2.0;
            noise += rms(&y[a + 5000..a + 7000]).powi(2);
        }
        10.0 * (tone / noise.max(1e-12)).log10()
    };
    let before = snr(&x, 0);
    let after = snr(&out, d);
    assert!(after > before + 6.0, "{before} dB -> {after} dB");
}

#[test]
fn ctcss_88_5_hz_removed_voice_kept() {
    let rate = 48000.0;
    let mut c = CleanupChain::new(48000);
    c.set(CleanupSettings {
        master: true,
        sub_hp: true,
        ..Default::default()
    });
    let x: Vec<f32> = (0..48000 * 2)
        .map(|i| {
            let t = i as f32 / rate;
            0.15 * (2.0 * PI * 88.5 * t).sin() + 0.3 * (2.0 * PI * 800.0 * t).sin()
        })
        .collect();
    let mut st = mono_to_st(&x);
    c.process(&mut st);
    let out = left(&st)[48000..].to_vec();
    let ctcss = tone_amp(&out, 88.5, rate);
    assert!(ctcss < 0.15 * 0.03, "88.5 Hz left: {ctcss}"); // more than 30 dB down
    assert!(tone_amp(&out, 800.0, rate) > 0.27);
}

#[test]
fn gate_mutes_silence_with_noise() {
    let mut c = CleanupChain::new(48000);
    c.set(AudioProfile::Nfm.preset().with_master(true));
    let mut r = Lcg(12);
    let mut st = mono_to_st(&(0..48000 * 6).map(|_| 0.002 * r.next()).collect::<Vec<_>>());
    c.process(&mut st);
    assert!(!c.stats().gate_open);
    assert!(rms(&st[st.len() - 48000..]) < 0.0002);
}

#[test]
fn neural_off_and_master_off_are_bit_exact() {
    // master on, every stage off: the noise reduction delay stays, so
    // compare the neural stage alone: off it does not touch the samples
    let mut n = NeuralNr::new(48000).unwrap();
    let mut r = Lcg(13);
    let x: Vec<f32> = (0..5000).map(|_| 0.3 * r.next()).collect();
    let mut y = x.clone();
    n.process(&mut y, false, 1.0);
    assert_eq!(x, y);
    // master off with every stage set: untouched
    let mut c = CleanupChain::new(48000);
    let mut s = AudioProfile::Nfm.preset();
    s.neural = true;
    c.set(s);
    let mut y = x.clone();
    c.process(&mut y);
    assert_eq!(x, y);
}

#[test]
fn neural_rates_and_delay() {
    assert!(NeuralNr::rate_supported(48000));
    assert!(NeuralNr::rate_supported(8000));
    assert!(!NeuralNr::rate_supported(44100));
    assert!(NeuralNr::new(44100).is_none());
    let c = CleanupChain::new(44100);
    assert!(!c.stats().neural_ok);
    for rate in [8000u32, 16000, 48000] {
        let mut n = NeuralNr::new(rate).unwrap();
        // strength 0 gives the dry sound, delayed by latency()
        let x: Vec<f32> = (0..rate as usize / 2)
            .map(|i| (i as f32 * 0.05).sin() * 0.5)
            .collect();
        let mut y = x.clone();
        n.process(&mut y, true, 0.0);
        let d = n.latency();
        assert!(d > 0 && d < rate as usize / 20, "{rate}: {d}");
        for i in d..x.len() {
            assert!((y[i] - x[i - d]).abs() < 1e-6, "{rate} at {i}");
        }
    }
}

#[test]
fn neural_lowers_steady_noise() {
    let mut n = NeuralNr::new(48000).unwrap();
    let mut r = Lcg(14);
    let x: Vec<f32> = (0..48000 * 3).map(|_| 0.05 * r.next()).collect();
    let mut y = x.clone();
    n.process(&mut y, true, 1.0);
    let before = rms(&x[48000..]);
    let after = rms(&y[48000..]);
    assert!(after < before * 0.5, "{before} -> {after}");
    assert!(y.iter().all(|v| v.is_finite()));
    // 16 kHz through the resampler too
    let mut n = NeuralNr::new(16000).unwrap();
    let x: Vec<f32> = (0..16000 * 3).map(|_| 0.05 * r.next()).collect();
    let mut y = x.clone();
    n.process(&mut y, true, 1.0);
    assert!(rms(&y[16000..]) < rms(&x[16000..]) * 0.5);
}

#[test]
fn automatic_profiles() {
    assert_eq!(AudioProfile::auto_for("fm"), AudioProfile::Wfm);
    assert_eq!(AudioProfile::auto_for("airband"), AudioProfile::Am);
    assert_eq!(AudioProfile::auto_for("nfm"), AudioProfile::Nfm);
    assert_eq!(AudioProfile::auto_for("usb"), AudioProfile::Ssb);
    assert_eq!(AudioProfile::auto_for("cw"), AudioProfile::Cw);
    assert_eq!(AudioProfile::auto_for("dmr"), AudioProfile::DigitalVoice);
    assert_eq!(AudioProfile::auto_for("tetra"), AudioProfile::DigitalVoice);
    assert_eq!(AudioProfile::auto_for("adsb"), AudioProfile::Off);
    assert!(AudioProfile::Nfm.preset().sub_hp);
    assert!(!AudioProfile::Off.preset().nr);
}

#[test]
fn bank_keeps_settings_per_kind_and_choice_per_mode() {
    let mut b = CleanupBank::default();
    assert_eq!(b.profile_for("dmr"), (AudioProfile::DigitalVoice, true));
    let mut s = b.get(AudioProfile::DigitalVoice);
    s.master = true;
    s.neural = true;
    b.set(AudioProfile::DigitalVoice, s.clone());
    assert_eq!(b.settings_for("dmr"), s);
    b.choose("dmr", CleanupChoice::Profile(AudioProfile::Nfm));
    assert_eq!(b.profile_for("dmr"), (AudioProfile::Nfm, false));
    assert_eq!(b.settings_for("dmr"), AudioProfile::Nfm.preset());
    b.choose("dmr", CleanupChoice::Automatic);
    b.reset(AudioProfile::DigitalVoice);
    let r = b.get(AudioProfile::DigitalVoice);
    assert!(r.master && !r.neural);
    let j = serde_json::to_string(&b).unwrap();
    let back: CleanupBank = serde_json::from_str(&j).unwrap();
    assert_eq!(back, b);
}
