// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use crate::txgen::{self, DabGenerator};
use crate::*;
use rusty_air_sdr_core::{Generator, Receiver};

/// Deterministic Gaussian noise (xorshift + Box-Muller).
struct Noise(u64);
impl Noise {
    fn uni(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    fn gauss(&mut self) -> f32 {
        let (a, b) = (self.uni(), self.uni());
        ((-2.0 * a.ln()).sqrt() * (std::f64::consts::TAU * b).cos()) as f32
    }
}

/// The test signal: `secs` seconds, with noise at `snr_db` (signal power over the 1.536 MHz band against noise power in the same band),
/// a carrier offset and a sample clock offset (ppm).
fn signal(secs: f64, snr_db: Option<f64>, cfo_hz: f64, ppm: f64) -> Vec<Complex32> {
    let n = (secs * fec::RATE) as usize;
    let mut g = DabGenerator::new();
    let mut x = vec![Complex32::new(0.0, 0.0); n];
    g.generate(&mut x);
    if ppm != 0.0 {
        let mut rs = rusty_air_sdr_dsp::Resampler::new(fec::RATE, fec::RATE * (1.0 + ppm * 1e-6));
        let mut y = Vec::new();
        rs.process(&x, &mut y);
        x = y;
    }
    if cfo_hz != 0.0 {
        let w = std::f64::consts::TAU * cfo_hz / fec::RATE;
        for (i, v) in x.iter_mut().enumerate() {
            let p = (w * i as f64) % std::f64::consts::TAU;
            *v *= Complex32::new(p.cos() as f32, p.sin() as f32);
        }
    }
    if let Some(snr) = snr_db {
        // signal power 0.04 over 1.536 of 2.048 MHz; noise is white over 2.048 MHz
        let band = 0.04f64;
        let sigma = ((band / 10f64.powf(snr / 10.0)) * (2.048 / 1.536) / 2.0).sqrt() as f32;
        let mut nz = Noise(0x9E37_79B9_7F4A_7C15);
        for v in x.iter_mut() {
            *v += Complex32::new(nz.gauss() * sigma, nz.gauss() * sigma);
        }
    }
    x
}

#[derive(Default)]
struct Result_ {
    summaries: Vec<String>,
    audio: Vec<f32>,
    images: Vec<ImageOut>,
    tables: Vec<TableOut>,
}

fn run(rx: &mut DabReceiver, x: &[Complex32], block: usize) -> Result_ {
    let mut r = Result_::default();
    let mut out = RxOutput::default();
    for c in x.chunks(block.max(1)) {
        out.clear();
        rx.process(c, &mut out);
        r.summaries
            .extend(out.decodes.iter().map(|d| d.summary.clone()));
        if let Some(a) = &out.audio {
            assert_eq!((a.rate, a.channels), (48_000, 2));
            r.audio.extend_from_slice(&a.samples);
        }
        r.images.append(&mut out.images);
        r.tables.append(&mut out.tables);
    }
    r
}

fn tone(stereo: &[f32], ch: usize, hz: f32) -> f32 {
    let x: Vec<f32> = stereo.chunks_exact(2).map(|f| f[ch]).collect();
    rusty_air_sdr_dsp::goertzel::tone_amplitude(&x, 48_000.0, hz)
}

fn check_dab_plus(r: &Result_, rx: &DabReceiver) {
    let s = &r.summaries;
    assert!(s.iter().any(|x| x == "Ensemble RustyAirSDR Test"), "{s:?}");
    assert!(s.iter().any(|x| x == "Service RustyAirSDR DAB+"), "{s:?}");
    assert!(s.iter().any(|x| x == "Service RustyAirSDR MP2"), "{s:?}");
    assert!(s.iter().any(|x| x.ends_with(txgen::DLS_TEXT)), "{s:?}");
    assert!(
        s.iter().any(|x| x.starts_with("Slide RustyAirSDR test slide")),
        "{s:?}"
    );
    let st = rx.audio_stats().unwrap();
    assert!(st.superframes_ok >= 3 && st.au_ok >= 18, "{st:?}");
    // the slide is the generator's picture
    let img = r.images.last().unwrap();
    let (w, h, rgb) = txgen::slide_rgb();
    assert_eq!((img.width, img.height), (w, h));
    let want: Vec<u8> = rgb
        .chunks_exact(3)
        .flat_map(|c| [c[0], c[1], c[2], 255])
        .collect();
    assert_eq!(img.rgba, want);
    // the audio: 1 kHz left, 2 kHz right
    assert!(r.audio.len() > 48_000, "{}", r.audio.len());
    let tail = &r.audio[r.audio.len() - 2 * 24_000..];
    let (l1, l2, r1, r2) = (
        tone(tail, 0, 1000.0),
        tone(tail, 0, 2000.0),
        tone(tail, 1, 1000.0),
        tone(tail, 1, 2000.0),
    );
    assert!(l1 > 0.05 && l1 > 10.0 * l2, "left {l1} {l2}");
    assert!(r2 > 0.05 && r2 > 10.0 * r1, "right {r1} {r2}");
    let t = r.tables.last().unwrap();
    assert_eq!(t.rows.len(), 2);
}

#[test]
fn clean_signal_decodes_everything() {
    let x = signal(3.0, None, 0.0, 0.0);
    let mut rx = DabReceiver::new();
    let r = run(&mut rx, &x, 65536);
    check_dab_plus(&r, &rx);
}

#[test]
fn noise_7db_and_carrier_offset() {
    // 7 dB SNR in the ensemble bandwidth, 3.3 kHz carrier offset (the threshold is about 5 dB)
    let x = signal(3.0, Some(7.0), 3300.0, 0.0);
    let mut rx = DabReceiver::new();
    let r = run(&mut rx, &x, 65536);
    check_dab_plus(&r, &rx);
}

#[test]
fn large_carrier_offset_and_mirrored_spectrum() {
    // 37.4 kHz off, and I / Q swapped (the receiver tries the mirrored spectrum after a failed search)
    let mut x = signal(3.5, Some(15.0), -37_400.0, 0.0);
    for v in x.iter_mut() {
        *v = Complex32::new(v.im, v.re);
    }
    let mut rx = DabReceiver::new();
    let r = run(&mut rx, &x, 65536);
    check_dab_plus(&r, &rx);
}

#[test]
fn sample_clock_offset() {
    let x = signal(3.0, Some(15.0), 1000.0, 40.0);
    let mut rx = DabReceiver::new();
    let r = run(&mut rx, &x, 65536);
    check_dab_plus(&r, &rx);
    assert!(
        (rx.ofdm.sro_ppm() - 40.0).abs() < 10.0,
        "{}",
        rx.ofdm.sro_ppm()
    );
}

#[test]
fn mp2_service() {
    let x = signal(2.0, Some(12.0), 0.0, 0.0);
    let mut rx = DabReceiver::new();
    rx.set_param("service", "RustyAirSDR MP2").unwrap();
    let r = run(&mut rx, &x, 65536);
    let st = rx.audio_stats().unwrap();
    assert!(st.mp2_frames > 20, "{st:?}");
    assert!(r.audio.len() > 20 * 1152 * 2);
    let tail = &r.audio[r.audio.len() - 2 * 12_000..];
    let (a, b) = (tone(tail, 0, 500.0), tone(tail, 0, 1500.0));
    assert!(a > 0.05 && a > 10.0 * b, "{a} {b}");
    // selected by SId too, and the table says which one plays
    rx.set_param("service", "ce01").unwrap();
    let t = rx.services_table();
    assert!(
        t.rows.iter().any(|r| r[0] == "CE01" && r[6] == "playing"),
        "{t:?}"
    );
    assert!(rx.set_param("nope", "1").is_err());
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let x = signal(1.6, Some(15.0), 500.0, 0.0);
    let mut want = None;
    for b in [4096usize, 37, 1] {
        let mut rx = DabReceiver::new();
        let r = run(&mut rx, &x, b);
        assert!(
            r.summaries.iter().any(|s| s == "Service RustyAirSDR DAB+"),
            "{b}: {:?}",
            r.summaries
        );
        match &want {
            None => want = Some((r.summaries, r.audio.len())),
            Some(w) => assert_eq!(&(r.summaries, r.audio.len()), w, "block {b}"),
        }
    }
}

#[test]
fn garbage_does_not_panic() {
    let mut rx = DabReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut nz = Noise(7);
    let noise: Vec<Complex32> = (0..1_000_000)
        .map(|_| Complex32::new(nz.gauss(), nz.gauss()))
        .collect();
    rx.process(&noise, &mut out);
    let bad = vec![Complex32::new(f32::NAN, f32::INFINITY); 300_000];
    rx.process(&bad, &mut out);
    let huge = vec![Complex32::new(1e30, -1e30); 300_000];
    rx.process(&huge, &mut out);
    // pulsed noise looks like null symbols
    let pulsed: Vec<Complex32> = (0..1_200_000)
        .map(|i| {
            if i % 196_608 < 3000 {
                Complex32::new(0.0, 0.0)
            } else {
                Complex32::new(nz.gauss(), nz.gauss())
            }
        })
        .collect();
    rx.process(&pulsed, &mut out);
    assert!(out.decodes.is_empty());
    // then a real signal still decodes
    let x = signal(2.0, None, 0.0, 0.0);
    rx.reset();
    let r = run(&mut rx, &x, 100_000);
    assert!(r.summaries.iter().any(|s| s == "Ensemble RustyAirSDR Test"));
    let _ = rx.status();
    let _ = rx.params();
}

#[test]
fn audio_decoders_take_garbage() {
    let mut nz = Noise(3);
    for plus in [true, false] {
        let mut a = audio::AudioDecoder::new(plus);
        for i in 0..400 {
            let n = [288usize, 384, 0, 1, 7, 72][i % 6];
            let f: Vec<u8> = (0..n).map(|_| (nz.uni() * 256.0) as u8).collect();
            a.push(&f, i % 11 == 0);
        }
        let mut f = vec![0xFFu8, 0xFD, 0x84, 0xC4];
        f.resize(384, 0x55);
        a.push(&f, false);
    }
    let mut p = pad::PadDecoder::new();
    for _ in 0..2000 {
        let n = (nz.uni() * 300.0) as usize;
        let f: Vec<u8> = (0..n).map(|_| (nz.uni() * 256.0) as u8).collect();
        p.access_unit(&f);
        p.mp2_frame(&f);
    }
    assert!(pad::decode_picture(&[0x89, b'P', b'N', b'G', 1, 2, 3], 3).is_none());
    assert!(pad::decode_picture(&[0xFF, 0xD8, 0xFF, 0xE0, 0, 0], 1).is_none());
}

#[test]
fn he_aac_configurations_open() {
    // every superframe header combination (32 / 48 kHz, SBR, PS, mono / stereo) gives a config rusty_aac accepts
    for h in 0u8..16 {
        let p = audio::AacParams::from_header(h << 3);
        if p.ps && !p.sbr {
            continue;
        }
        let d = rusty_aac::AacDecoder::with_config_bytes(&p.asc())
            .unwrap_or_else(|e| panic!("header {h:#x}: {e:?}"));
        let want = if p.dac48 { 48_000 } else { 32_000 };
        assert_eq!(d.output_sample_rate(), Some(want), "header {h:#x}");
    }
}

#[test]
#[ignore]
fn scan() {
    for snr in [12.0, 10.0, 8.0, 7.0, 6.0, 5.0, 4.0] {
        let x = signal(3.0, Some(snr), 3300.0, 0.0);
        let mut rx = DabReceiver::new();
        let r = run(&mut rx, &x, 65536);
        eprintln!(
            "snr {snr}: {:?} {:?} fib {} {} snrest {:?}",
            r.summaries,
            rx.audio_stats(),
            rx.ens.fib_ok,
            rx.ens.fib_bad,
            rx.status()
        );
    }
}
