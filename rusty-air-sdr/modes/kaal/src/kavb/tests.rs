// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::av::{AvPacket, Depacketiser, TYPE_DATA};
use super::live::{INPUT_RATE, KavbRx};
use super::phy::{Profile, SYM_RATES};
use super::rx::FrameRx;
use super::signal::Sender;
use crate::testutil::{add_noise, burst_power, clock, garbage, run, shift, summaries};
use rusty_air_sdr_core::{Complex32, Receiver};

fn file(n: usize) -> Vec<u8> {
    (0..n).map(|i| (i * 13 + i / 7) as u8).collect()
}

/// A transmission at 4 samples per symbol of `profile`, Es/N0 `snr` (noise in the symbol rate).
fn signal(
    profile: usize,
    fec: usize,
    data: &[u8],
    snr: f64,
    hz: f64,
    ppm: f64,
    seed: u64,
) -> Vec<Complex32> {
    signal_s(profile, fec, data, 0.3, snr, hz, ppm, seed)
}

#[allow(clippy::too_many_arguments)]
fn signal_s(
    profile: usize,
    fec: usize,
    data: &[u8],
    seconds: f64,
    snr: f64,
    hz: f64,
    ppm: f64,
    seed: u64,
) -> Vec<Complex32> {
    let mut x = Sender::new(profile, fec, "LY1KA", seconds, data).all();
    let ps = burst_power(&x);
    if ppm != 0.0 {
        x = clock(&x, ppm);
    }
    let rate = SYM_RATES[profile] * 4.0;
    shift(&mut x, hz, rate);
    add_noise(&mut x, ps, snr, SYM_RATES[profile], rate, seed);
    x
}

/// Frames straight from the frame receiver, then the data packets they carry.
fn data_packets(profile: usize, x: &[Complex32]) -> (usize, usize, Vec<u8>) {
    let mut rx = FrameRx::new(0.0);
    let mut frames = Vec::new();
    for c in x.chunks(50_000) {
        rx.push(c, &mut frames);
    }
    let mut dep = Depacketiser::new(&Profile::new(profile, false));
    for f in &frames {
        dep.push_frame(f);
    }
    dep.flush();
    let data: Vec<u8> = dep
        .take_packets()
        .iter()
        .filter(|p: &&AvPacket| p.kind == TYPE_DATA)
        .flat_map(|p| p.payload.clone())
        .collect();
    (
        frames.len(),
        frames.iter().filter(|f| f.all_ok).count(),
        data,
    )
}

#[test]
fn file_through_profiles_a_and_d() {
    let d = file(30_000);
    // A: 16-QAM 3/4 at 13 dB with +12 kHz and 20 ppm; D: 64-QAM 3/4 at 21 dB
    for (prof, snr, hz, ppm) in [(0usize, 13.0, 12_000.0, 20.0), (3, 21.0, -20_000.0, 0.0)] {
        let x = signal(prof, 1, &d, snr, hz, ppm, 1 + prof as u64);
        let (n, ok, got) = data_packets(prof, &x);
        assert!(n > 10, "P{prof}: {n} frames");
        assert_eq!(got, d, "P{prof}: {ok} of {n} frames good");
    }
}

#[test]
fn fec_fills_lost_blocks() {
    // at 11 dB some blocks fail; FEC 12+4 brings the file back
    let d = file(20_000);
    let x = signal(0, 2, &d, 11.0, 3_000.0, 0.0, 5);
    let (n, ok, got) = data_packets(0, &x);
    assert!(ok < n, "all {n} frames good: raise the noise");
    assert_eq!(got, d, "{ok} of {n} frames good");
}

#[test]
fn live_receiver_and_block_sizes() {
    // the live receiver at 2.8 Msps, a carrier 40 kHz off (found by the mixer search), 1.2 s of synthetic video
    let x = signal_s(0, 1, &[], 1.2, 15.0, 40_000.0, 10.0, 7);
    assert_eq!(INPUT_RATE, SYM_RATES[0] * 4.0);
    let mut lead = vec![Complex32::new(0.0, 0.0); (0.3 * INPUT_RATE) as usize];
    add_noise(
        &mut lead,
        burst_power(&x),
        15.0,
        SYM_RATES[0],
        INPUT_RATE,
        8,
    );
    lead.extend_from_slice(&x);
    let want = summaries(&run(&mut KavbRx::new(), &lead, 4096));
    assert_eq!(want, vec!["KAVB de LY1KA".to_string()]);
    for b in [1, 37] {
        assert_eq!(
            summaries(&run(&mut KavbRx::new(), &lead, b)),
            want,
            "block {b}"
        );
    }
}

#[test]
fn noise_and_garbage() {
    let mut x = vec![Complex32::new(0.0, 0.0); INPUT_RATE as usize];
    add_noise(&mut x, 1.0, 0.0, INPUT_RATE, INPUT_RATE, 9);
    let mut rx = KavbRx::new();
    assert!(run(&mut rx, &x, 65536).is_empty());
    assert!(rx.status().text.contains("0 frames good"));
    garbage(&mut KavbRx::new(), INPUT_RATE);
}

/// Es/N0 at which every frame of a file decodes (cargo test --release -- --ignored kavb_thresholds --nocapture).
#[test]
#[ignore]
fn kavb_thresholds() {
    let d = file(20_000);
    for prof in [0usize, 3] {
        for snr10 in (80..260).step_by(5) {
            let snr = f64::from(snr10) / 10.0;
            let ok = (0..2).all(|s| {
                let (n, ok, _) =
                    data_packets(prof, &signal(prof, 0, &d, snr, 1_000.0, 0.0, 30 + s));
                n > 0 && ok == n
            });
            if ok {
                println!("P{prof}: all frames at {snr} dB");
                break;
            }
        }
    }
}
