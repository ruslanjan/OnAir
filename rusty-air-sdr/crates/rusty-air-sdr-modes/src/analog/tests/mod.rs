// SPDX-License-Identifier: GPL-3.0-or-later
//! Generator -> channel (noise, frequency and clock offsets) -> receiver tests.
//!
//! SNR here is the ratio of the signal power to the noise power over the whole
//! input band (240 kHz for FM broadcast, 48 kHz for the others).

use super::*;
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput, RxStatus};

fn receiver(mode: ModeId) -> Box<dyn Receiver> {
    crate::registry::receiver(mode).expect("analog mode")
}

fn generator(mode: ModeId) -> Box<dyn Generator> {
    crate::registry::generator(mode).expect("analog mode")
}
use rusty_air_sdr_dsp::goertzel::tone_amplitude;

const PS: &str = "ONAIR RS";
const RT: &str = "RustyAirSDR test signal";

/// splitmix64, with Box-Muller for Gaussian samples.
struct Rng(u64);

impl Rng {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    fn gauss(&mut self) -> f64 {
        let (u, v) = (self.uniform(), self.uniform());
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
    }
}

fn generate(g: &mut dyn Generator, secs: f64) -> Vec<Complex32> {
    let n = (secs * crate::registry::info(g.mode()).map_or(0.0, |i| i.sample_rate)) as usize;
    let mut v = vec![Complex32::default(); n];
    for c in v.chunks_mut(4096) {
        g.generate(c);
    }
    v
}

fn power(x: &[Complex32]) -> f64 {
    x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len().max(1) as f64
}

/// Add white Gaussian noise for `snr_db` against the given signal power.
fn add_noise(x: &mut [Complex32], signal_power: f64, snr_db: f64, seed: u64) {
    let mut r = Rng(seed);
    let s = (signal_power / 10f64.powf(snr_db / 10.0) / 2.0).sqrt();
    for v in x {
        *v += Complex32::new((s * r.gauss()) as f32, (s * r.gauss()) as f32);
    }
}

fn noisy(mut x: Vec<Complex32>, snr_db: f64, seed: u64) -> Vec<Complex32> {
    let p = power(&x);
    add_noise(&mut x, p, snr_db, seed);
    x
}

fn shift(x: &mut [Complex32], hz: f64, fs: f64) {
    for (i, v) in x.iter_mut().enumerate() {
        let ph = std::f64::consts::TAU * hz * i as f64 / fs;
        *v *= Complex32::from_polar(1.0, ph as f32);
    }
}

/// The signal as a receiver whose clock runs `ppm` fast sees it (linear interpolation).
fn rate_offset(x: &[Complex32], ppm: f64) -> Vec<Complex32> {
    let r = 1.0 + ppm * 1e-6;
    let n = ((x.len() as f64 - 2.0) / r) as usize;
    (0..n)
        .map(|i| {
            let t = i as f64 * r;
            let k = t as usize;
            let f = (t - k as f64) as f32;
            x[k] * (1.0 - f) + x[k + 1] * f
        })
        .collect()
}

struct Run {
    decodes: Vec<Decode>,
    audio: Vec<f32>,
    channels: u16,
    status: RxStatus,
}

fn run(rx: &mut dyn Receiver, x: &[Complex32], block: usize) -> Run {
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let mut audio = Vec::new();
    let mut channels = 0;
    for c in x.chunks(block.max(1)) {
        out.clear();
        rx.process(c, &mut out);
        decodes.append(&mut out.decodes);
        if let Some(a) = out.audio.take() {
            channels = a.channels;
            audio.extend_from_slice(&a.samples);
        }
    }
    Run {
        decodes,
        audio,
        channels,
        status: rx.status(),
    }
}

fn has(decodes: &[Decode], key: &str, value: &str) -> usize {
    decodes
        .iter()
        .filter(|d| d.fields.iter().any(|(k, v)| k == key && v == value))
        .count()
}

fn fm_run(x: &[Complex32]) -> Run {
    run(&mut WfmReceiver::new(), x, 4096)
}

// ------------------------------------------------------------------ FM broadcast

/// RDS PS and RT at 14 dB SNR (240 kHz band). The sweep (`rds_threshold`):
/// PS from 10-11 dB, RT (7 groups that must each be clean) from 14 dB within 8 s.
#[test]
fn fm_rds_ps_and_rt() {
    let x = noisy(
        generate(&mut FmGenerator::new(FmGenConfig::default()), 8.0),
        14.0,
        1,
    );
    let r = fm_run(&x);
    assert_eq!(has(&r.decodes, "ps", PS), 1, "{:?}", r.decodes);
    assert_eq!(has(&r.decodes, "rt", RT), 1, "{:?}", r.decodes);
    assert_eq!(r.decodes.len(), 2, "{:?}", r.decodes);
    assert!(
        r.decodes
            .iter()
            .all(|d| has(std::slice::from_ref(d), "pi", "C201") == 1)
    );
    assert!(r.status.locked);
    assert!(r.status.text.starts_with("stereo"), "{}", r.status.text);
    assert!(
        r.status.text.contains("RDS: PS=ONAIR RS"),
        "{}",
        r.status.text
    );
    assert_eq!(r.status.decodes, 2);
    assert_eq!(r.channels, 2);
    assert!(r.audio.iter().all(|v| v.is_finite()));
    // 48 kHz stereo: two samples per output frame, 8 s
    assert!(
        (r.audio.len() as i64 - 2 * 8 * 48_000).abs() < 1000,
        "{}",
        r.audio.len()
    );
}

/// Run with `cargo test -p rusty-air-sdr-modes rds_threshold -- --ignored --nocapture`.
#[test]
#[ignore]
fn rds_threshold() {
    let clean = generate(&mut FmGenerator::new(FmGenConfig::default()), 8.0);
    for snr in [6.0, 8.0, 9.0, 10.0, 11.0, 12.0, 14.0] {
        let r = fm_run(&noisy(clean.clone(), snr, 7));
        println!(
            "{snr} dB: PS {} RT {} locked {} text {}",
            has(&r.decodes, "ps", PS),
            has(&r.decodes, "rt", RT),
            r.status.locked,
            r.status.text
        );
    }
}

#[test]
fn fm_rds_ps_at_11_db() {
    let x = noisy(
        generate(&mut FmGenerator::new(FmGenConfig::default()), 6.0),
        11.0,
        6,
    );
    let r = fm_run(&x);
    assert_eq!(has(&r.decodes, "ps", PS), 1, "{:?}", r.decodes);
    assert!(r.decodes.iter().all(|d| {
        d.fields
            .iter()
            .any(|(k, v)| (k == "ps" && v == PS) || (k == "rt" && v == RT))
    }));
}

#[test]
fn fm_stereo_separation_and_pilot() {
    let cfg = FmGenConfig {
        left: vec![(1_000.0, 0.8)],
        right: vec![],
        swell: 0.0,
        ..FmGenConfig::default()
    };
    let x = noisy(generate(&mut FmGenerator::new(cfg), 1.5), 30.0, 2);
    let mut rx = WfmReceiver::new();
    let r = run(&mut rx, &x, 4096);
    assert!(rx.pilot_locked());
    assert!(
        (rx.pilot_level() - 0.09).abs() < 0.01,
        "{}",
        rx.pilot_level()
    );
    assert!(rx.stereo_blend() > 0.95);
    let tail = &r.audio[r.audio.len() - 2 * 24_000..];
    let l: Vec<f32> = tail.iter().step_by(2).copied().collect();
    let rr: Vec<f32> = tail.iter().skip(1).step_by(2).copied().collect();
    let al = tone_amplitude(&l, 48_000.0, 1_000.0);
    let ar = tone_amplitude(&rr, 48_000.0, 1_000.0);
    let sep = 20.0 * (al / ar.max(1e-9)).log10();
    assert!((al - 0.8).abs() < 0.1, "left {al}");
    println!("stereo separation {sep:.1} dB");
    assert!(sep > 20.0, "separation {sep} dB (L {al}, R {ar})");
}

#[test]
fn fm_mono_without_pilot_still_decodes_rds() {
    let cfg = FmGenConfig {
        stereo: false,
        pilot: 0.0,
        ..FmGenConfig::default()
    };
    let x = noisy(generate(&mut FmGenerator::new(cfg), 4.0), 20.0, 3);
    let r = fm_run(&x);
    assert!(!r.status.locked);
    assert!(r.status.text.starts_with("mono"), "{}", r.status.text);
    assert_eq!(has(&r.decodes, "ps", PS), 1, "{:?}", r.decodes);
}

#[test]
fn fm_frequency_and_clock_offsets() {
    let clean = generate(&mut FmGenerator::new(FmGenConfig::default()), 4.0);
    for (hz, ppm) in [
        (1_000.0, 0.0),
        (-1_000.0, 0.0),
        (0.0, 50.0),
        (1_000.0, -50.0),
    ] {
        let mut x = if ppm != 0.0 {
            rate_offset(&clean, ppm)
        } else {
            clean.clone()
        };
        shift(&mut x, hz, 240_000.0);
        let x = noisy(x, 15.0, 4);
        let r = fm_run(&x);
        assert_eq!(
            has(&r.decodes, "ps", PS),
            1,
            "{hz} Hz {ppm} ppm: {:?}",
            r.decodes
        );
        assert!(r.status.locked, "{hz} Hz {ppm} ppm");
    }
}

#[test]
fn fm_block_size_independence() {
    let x = noisy(
        generate(&mut FmGenerator::new(FmGenConfig::default()), 3.0),
        15.0,
        5,
    );
    let summaries = |b| {
        run(&mut WfmReceiver::new(), &x, b)
            .decodes
            .into_iter()
            .map(|d| d.summary)
            .collect::<Vec<_>>()
    };
    let a = summaries(4096);
    assert!(!a.is_empty());
    assert_eq!(a, summaries(37));
    assert_eq!(a, summaries(1));
}

#[test]
fn fm_deemphasis_setting_and_reset() {
    let mut rx = WfmReceiver::new();
    assert_eq!(rx.deemphasis_us(), 50.0);
    rx.set_deemphasis_us(75.0);
    assert!((rx.deemphasis_us() - 75.0).abs() < 1e-3);
    let x = generate(&mut FmGenerator::new(FmGenConfig::default()), 0.5);
    run(&mut rx, &x, 4096);
    rx.reset();
    assert!((rx.deemphasis_us() - 75.0).abs() < 1e-3);
    assert!(!rx.pilot_locked());
}

// ------------------------------------------------------------------ NFM

#[test]
fn nfm_squelch_closes_on_noise_only() {
    let mut r = Rng(9);
    let x: Vec<Complex32> = (0..48_000)
        .map(|_| Complex32::new(0.05 * r.gauss() as f32, 0.05 * r.gauss() as f32))
        .collect();
    let mut rx = NfmReceiver::new();
    let out = run(&mut rx, &x, 4096);
    assert!(!out.status.locked, "noise {}", rx.noise());
    assert!(out.audio.iter().all(|v| v.abs() < 1e-6));
}

#[test]
fn nfm_bursts_open_the_squelch() {
    // one period: 1.8 s of voice, 1.2 s gap; noise everywhere at 15 dB below the carrier
    let clean = generate(&mut NfmGenerator::new(), 3.0);
    let p = power(&clean[..48_000]);
    let mut x = clean;
    add_noise(&mut x, p, 15.0, 10);
    let mut rx = NfmReceiver::new();
    let burst = run(&mut rx, &x[..86_400], 4096);
    assert!(burst.status.locked, "noise {}", rx.noise());
    assert!(
        burst.status.snr_db.is_some_and(|s| s > 12.0),
        "{:?}",
        burst.status.snr_db
    );
    let a = &burst.audio[24_000..86_400];
    let rms = (a.iter().map(|v| v * v).sum::<f32>() / a.len() as f32).sqrt();
    assert!(rms > 0.05, "rms {rms}");
    // the CTCSS tone is filtered out of the audio
    let speech = tone_amplitude(&a[..48_000], 48_000.0, 400.0);
    assert!(tone_amplitude(&a[..48_000], 48_000.0, 88.5) < 0.1 * speech.max(0.01));
    let gap = run(&mut rx, &x[86_400 + 24_000..], 4096);
    assert!(!gap.status.locked, "noise {}", rx.noise());
    let g = &gap.audio[12_000..];
    assert!(g.iter().all(|v| v.abs() < 1e-6));
}

// ------------------------------------------------------------------ AM / SSB

fn dominant_tone(audio: &[f32], candidates: &[f64]) -> (f64, f32) {
    candidates
        .iter()
        .map(|&f| (f, tone_amplitude(audio, 48_000.0, f as f32)))
        .fold((0.0, 0.0), |b, c| if c.1 > b.1 { c } else { b })
}

#[test]
fn am_tone_recovered() {
    let clean = generate(&mut AmGenerator::default(), 3.0);
    for hz in [0.0, 1_000.0, -1_000.0] {
        let mut x = clean.clone();
        shift(&mut x, hz, 48_000.0);
        let x = noisy(x, 20.0, 11);
        let r = run(&mut AmReceiver::new(), &x, 4096);
        let tail = &r.audio[r.audio.len() - 24_000..];
        let (f, a) = dominant_tone(tail, &[400.0, 800.0, 1_000.0, 1_200.0, 2_000.0]);
        assert_eq!(f, AM_TONE_HZ, "offset {hz}");
        assert!(a > 0.3, "offset {hz}: amplitude {a}");
        assert!(r.status.locked, "offset {hz}: {}", r.status.text);
        assert!(
            r.status.snr_db.is_some_and(|s| s > 15.0),
            "offset {hz}: {:?}",
            r.status.snr_db
        );
        assert_eq!(r.channels, 1);
    }
}

#[test]
fn ssb_two_tones_recovered() {
    for (mode, lower) in [(crate::analog::USB, false), (crate::analog::LSB, true)] {
        let x = noisy(generate(&mut SsbGenerator::new(lower), 2.0), 20.0, 12);
        let r = run(&mut *receiver(mode), &x, 4096);
        let tail = &r.audio[r.audio.len() - 24_000..];
        let a = tone_amplitude(tail, 48_000.0, SSB_TONES_HZ[0] as f32);
        let b = tone_amplitude(tail, 48_000.0, SSB_TONES_HZ[1] as f32);
        let off = tone_amplitude(tail, 48_000.0, 1_300.0);
        assert!(
            a > 0.1 && b > 0.1 && (a / b - 1.0).abs() < 0.2,
            "{mode:?}: {a} {b}"
        );
        assert!(off < 0.1 * a, "{mode:?}: {off}");
        assert!(r.status.locked, "{mode:?}");
        assert!(
            r.status.snr_db.is_some_and(|s| s > 20.0),
            "{mode:?} {:?}",
            r.status.snr_db
        );
        // the opposite sideband is rejected
        let other = if lower {
            crate::analog::USB
        } else {
            crate::analog::LSB
        };
        let w = run(&mut *receiver(other), &x, 4096);
        let wt = &w.audio[w.audio.len() - 24_000..];
        let leak = tone_amplitude(wt, 48_000.0, SSB_TONES_HZ[0] as f32);
        assert!(leak < 0.2 * a, "{mode:?} leak {leak}");
        assert!(!w.status.locked, "{mode:?} {:?}", w.status.snr_db);
    }
}

// ------------------------------------------------------------------ robustness

#[test]
fn bad_input_never_panics_or_gives_nan() {
    let mut r = Rng(13);
    let random: Vec<Complex32> = (0..20_000)
        .map(|_| Complex32::new(r.gauss() as f32 * 1e3, r.gauss() as f32 * 1e-3))
        .collect();
    let mut bad = random.clone();
    for (i, v) in bad.iter_mut().enumerate() {
        match i % 7 {
            0 => *v = Complex32::new(f32::NAN, 0.0),
            1 => *v = Complex32::new(f32::INFINITY, f32::NEG_INFINITY),
            2 => *v = Complex32::new(f32::MAX, f32::MAX),
            _ => {}
        }
    }
    for mode in [
        crate::analog::FM,
        crate::analog::NFM,
        crate::analog::AM,
        crate::analog::USB,
        crate::analog::LSB,
    ] {
        let mut rx = receiver(mode);
        assert_eq!(rx.mode(), mode);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        for x in [&random, &bad, &random] {
            for b in [1usize, 37, 4096] {
                let r = run(&mut *rx, &x[..b.min(x.len())], b);
                assert!(
                    r.audio.iter().all(|v| v.is_finite() && v.abs() <= 1.0),
                    "{mode:?}"
                );
            }
            let r = run(&mut *rx, x, 4096);
            assert!(
                r.audio.iter().all(|v| v.is_finite() && v.abs() <= 1.0),
                "{mode:?}"
            );
            assert!(r.status.level_db.is_finite(), "{mode:?}");
        }
        // after the garbage, a clean signal still works
        rx.reset();
        let mut g = generator(mode);
        assert_eq!(g.mode(), mode);
        let x = generate(&mut *g, 1.0);
        let r = run(&mut *rx, &x, 4096);
        assert!(r.audio.iter().all(|v| v.is_finite()));
        assert!(r.audio.iter().any(|v| v.abs() > 0.01), "{mode:?} silent");
    }
}

#[test]
fn generators_are_block_size_independent() {
    for mode in [
        crate::analog::FM,
        crate::analog::NFM,
        crate::analog::AM,
        crate::analog::USB,
        crate::analog::LSB,
    ] {
        let a = generate(&mut *generator(mode), 0.2);
        let mut g = generator(mode);
        let mut b = vec![Complex32::default(); a.len()];
        for c in b.chunks_mut(37) {
            g.generate(c);
        }
        assert_eq!(a, b, "{mode:?}");
        let peak = a.iter().map(|v| v.norm()).fold(0.0f32, f32::max);
        assert!(peak > 0.3 && peak < 0.6, "{mode:?} {peak}");
    }
}
mod general;
mod settings;
