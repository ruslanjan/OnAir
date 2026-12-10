// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// AWGN thresholds (SNR in the nominal channel width, noise seed 3; `snr_sweep` prints the whole curve): no audio frame lost at
/// 18 dB for 64-QAM rate 0.6 (mode B), 10 dB for 16-QAM rate 0.5 (mode B, SDC 4-QAM), 10 dB for DRM+ 16-QAM rate 0.5, 6 dB for DRM+ 4-QAM rate 1/3.
#[test]
pub(super) fn noise_thresholds() {
    let x = |frames| Expect {
        label: "RustyAirSDR DRM",
        text: true,
        slide: false,
        frames,
        bad: 0,
    };
    expect(
        short(MODE_B),
        Impair {
            snr_db: 18.0,
            noise_seed: 3,
            ..Default::default()
        },
        10.0,
        4096,
        x(60),
    );
    expect(
        TxConfig {
            msc_qam: 16,
            prot_b: 0,
            sdc_mode: 1,
            ..short(MODE_B)
        },
        Impair {
            snr_db: 10.0,
            noise_seed: 3,
            ..Default::default()
        },
        10.0,
        4096,
        x(60),
    );
    expect(
        short(MODE_E),
        Impair {
            snr_db: 10.0,
            noise_seed: 3,
            ..Default::default()
        },
        5.0,
        4096,
        x(60),
    );
    expect(
        TxConfig {
            msc_qam: 4,
            prot_b: 1,
            ..short(MODE_E)
        },
        Impair {
            snr_db: 6.0,
            noise_seed: 3,
            ..Default::default()
        },
        5.0,
        4096,
        x(60),
    );
}

#[test]
#[ignore]
pub(super) fn snr_sweep() {
    for (name, cfg) in [
        ("B 64-QAM", short(MODE_B)),
        (
            "B 16-QAM",
            TxConfig {
                msc_qam: 16,
                prot_b: 0,
                ..short(MODE_B)
            },
        ),
        ("E 16-QAM", short(MODE_E)),
        (
            "E 4-QAM",
            TxConfig {
                msc_qam: 4,
                prot_b: 1,
                ..short(MODE_E)
            },
        ),
    ] {
        for snr in [6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0] {
            let (rx, d, _) = run(
                cfg.clone(),
                Impair {
                    snr_db: snr,
                    noise_seed: 3,
                    ..Default::default()
                },
                10.0,
                4096,
            );
            let (ok, bad) = rx.audio_counts();
            eprintln!(
                "{name} {snr} dB: frames ok {ok} bad {bad} exact {} decodes {}  {}",
                check_frames(&rx, &cfg),
                d.len(),
                rx.status().text
            );
        }
    }
}
