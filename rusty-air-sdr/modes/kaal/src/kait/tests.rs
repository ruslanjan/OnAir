// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::codec::{self, Image};
use super::frame::{BANDWIDTH_HZ, RATE};
use super::live::KaitRx;
use super::rx;
use super::signal::burst;
use crate::testutil::{add_noise, burst_power, clock, garbage, run, shift, summaries};
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
use std::sync::OnceLock;

fn picture() -> &'static Image {
    static P: OnceLock<Image> = OnceLock::new();
    P.get_or_init(|| codec::synthetic_picture(192, 108))
}

/// 0.5 s of silence, a burst of `seconds`, 1 s of silence; SNR in the 190 kHz bandwidth.
fn signal(profile: usize, seconds: f64, snr: f64, hz: f64, ppm: f64, seed: u64) -> Vec<Complex32> {
    let b = burst(picture(), "LY1KA", profile, seconds);
    assert!(!b.is_empty());
    let mut x = vec![Complex32::new(0.0, 0.0); (0.5 * RATE) as usize];
    x.extend_from_slice(&b);
    x.extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), RATE as usize));
    let ps = burst_power(&b);
    if ppm != 0.0 {
        x = clock(&x, ppm);
    }
    shift(&mut x, hz, RATE);
    add_noise(&mut x, ps, snr, BANDWIDTH_HZ, RATE, seed);
    x
}

#[test]
fn whole_picture_with_offsets() {
    let x = signal(0, 2.0, 12.0, 4_000.0, 25.0, 1);
    let r = rx::decode_burst(&x, false, true);
    assert!(r.header_ok && r.end_sweep, "{r:?}");
    assert_eq!(r.layers_complete, r.hdr.layers.len());
    assert!((r.cfo_hz - 4_000.0).abs() < 50.0, "{}", r.cfo_hz);
    assert!((r.clock_ppm + 25.0).abs() < 5.0, "{}", r.clock_ppm);
    assert!(codec::psnr_rgb(picture(), &r.image) > 35.0);
}

#[test]
fn live_and_block_sizes() {
    let x = signal(0, 1.5, 8.0, -3_000.0, 0.0, 2);
    let mut rx = KaitRx::new();
    let mut out = RxOutput::default();
    let mut images = 0;
    for c in x.chunks(4096) {
        out.clear();
        rx.process(c, &mut out);
        images += out.images.len();
    }
    assert_eq!(images, 1);
    let want = summaries(&run(&mut KaitRx::new(), &x, 4096));
    assert_eq!(want.len(), 1, "{want:?}");
    assert!(want[0].starts_with("LY1KA picture 192x108"), "{want:?}");
    for b in [1, 37] {
        assert_eq!(
            summaries(&run(&mut KaitRx::new(), &x, b)),
            want,
            "block {b}"
        );
    }
}

#[test]
fn weak_signal_gives_the_robust_layers() {
    // -6 dB: the BPSK layers with repetition come through, the rest does not
    let x = signal(0, 2.0, -6.0, 1_000.0, 0.0, 3);
    let r = rx::decode_burst(&x, false, true);
    assert!(r.header_ok);
    assert!(
        r.layers_complete >= 2 && r.layers_complete < r.hdr.layers.len(),
        "{:?}",
        r.layers
    );
    assert!(!r.image.rgb.is_empty());
}

#[test]
fn noise_and_garbage() {
    let mut x = vec![Complex32::new(0.0, 0.0); 3 * RATE as usize];
    add_noise(&mut x, 1.0, 0.0, RATE, RATE, 9);
    assert!(run(&mut KaitRx::new(), &x, 65536).is_empty());
    garbage(&mut KaitRx::new(), RATE);
    assert!(!rx::decode_burst(&x, false, true).synced);
}

/// SNR (190 kHz) at which each layer of the Balanced profile completes (cargo test --release -- --ignored kait_layers --nocapture).
#[test]
#[ignore]
fn kait_layers() {
    for snr in [
        -14.0, -12.0, -10.0, -8.0, -6.0, -4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0,
    ] {
        let lc: Vec<usize> = (0..3)
            .map(|s| {
                rx::decode_burst(&signal(0, 2.0, snr, 500.0, 0.0, 50 + s), false, false)
                    .layers_complete
            })
            .collect();
        println!("{snr} dB: layers {lc:?}");
    }
    let _ = KaitRx::new().status();
}

#[test]
fn generator_runs() {
    use rusty_air_sdr_core::Generator;
    let mut g = super::signal::KaitGen::new();
    let mut b = vec![Complex32::new(0.0, 0.0); 4096];
    g.generate(&mut b);
    assert!(b.iter().any(|v| v.norm() > 0.1));
}
