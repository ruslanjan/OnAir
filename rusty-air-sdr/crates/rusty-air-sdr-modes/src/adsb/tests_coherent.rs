// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests of the coherent slicer: near the threshold it decodes more frames than the power slicers alone, with a carrier
//! offset, and it makes no frame that was not sent.

use super::AdsbReceiver;
use super::signal::{AdsbGen, GenOptions, Rng};
use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};

/// Frames that passed the CRC, and the decodes, at `snr_db` (pulse power over noise power per sample).
fn good_frames(coherent: bool, snr_db: f32, freq_hz: f64) -> (u64, usize, usize) {
    let opt = GenOptions {
        seed: 7,
        freq_hz,
        sro_ppm: 15.0,
        ..GenOptions::default()
    };
    let amp = opt.amp;
    let mut g = AdsbGen::new(opt);
    g.keep_sent = true;
    let mut rx = AdsbReceiver::new();
    rx.demod.coherent = coherent;
    let mut rng = Rng::new(5);
    let s = (amp * amp / 10f32.powf(snr_db / 10.0) / 2.0).sqrt();
    let mut gauss = || {
        let u = rng.uni().max(1e-300);
        let v = rng.uni();
        ((-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()) as f32 * s
    };
    let mut buf = vec![Complex32::default(); 8192];
    let mut out = RxOutput::default();
    let mut decodes = 0;
    for _ in 0..(3.0 * 2e6 / 8192.0) as usize {
        g.generate(&mut buf);
        for v in buf.iter_mut() {
            *v += Complex32::new(gauss(), gauss());
        }
        out.clear();
        rx.process(&buf, &mut out);
        decodes += out.decodes.len();
    }
    (rx.demod.good, decodes, g.sent.len())
}

#[test]
fn coherent_slicer_gains_near_the_threshold() {
    for freq in [0.0, 180e3] {
        let (mut power, mut coh, mut sent) = (0, 0, 0);
        for snr in [10.0, 11.0, 12.0, 13.0] {
            let (p, _, s) = good_frames(false, snr, freq);
            let (c, decodes, _) = good_frames(true, snr, freq);
            eprintln!("{freq} Hz, {snr} dB: power {p}, coherent {c} of {s}");
            assert!(decodes <= s, "{decodes} decodes of {s} frames");
            (power, coh, sent) = (power + p, coh + c, sent + s);
        }
        assert!(
            coh as f64 >= power as f64 * 1.05 + 2.0,
            "{freq} Hz: power {power}, coherent {coh} of {sent}"
        );
    }
}

#[test]
fn coherent_slicer_alone_keeps_strong_frames() {
    let (power, _, _) = good_frames(false, 20.0, 50e3);
    let (coh, _, sent) = good_frames(true, 20.0, 50e3);
    assert!(
        coh >= power && coh as usize <= sent,
        "power {power}, coherent {coh} of {sent}"
    );
}
