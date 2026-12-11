// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::rx::{RATE, Vdl2Rx};
use super::tx::{Options, Vdl2Gen};
use crate::common::testutil::{bad_input, feed, run, samples};
use rusty_air_sdr_core::{Decode, Receiver};

/// Decodes `secs` of the test signal; returns the decodes and the count of frames sent in that time.
fn decode(o: Options, secs: f64, block: usize) -> (Vec<Decode>, usize) {
    let mut g = Vdl2Gen::new(o);
    g.keep_log = true;
    let mut rx = Vdl2Rx::new();
    rx.set_param("track", "false").unwrap();
    let (d, _) = run(&mut g, &mut rx, RATE, secs, block);
    let sent = g.sent.iter().filter(|s| s.0 < secs - 0.1).count();
    (d, sent)
}

#[test]
fn clean_signal_every_channel() {
    let (d, sent) = decode(
        Options {
            rate_factor: 4.0,
            ..Options::default()
        },
        12.0,
        4096,
    );
    assert!(sent > 30);
    assert!(d.len() >= sent, "sent {sent} decoded {}", d.len());
    // every channel of the European list is heard
    let freqs: std::collections::HashSet<String> = d
        .iter()
        .filter_map(|x| {
            x.fields
                .iter()
                .find(|f| f.0 == "freq_mhz")
                .map(|f| f.1.clone())
        })
        .collect();
    assert_eq!(freqs.len(), 8, "{freqs:?}");
    assert!(
        d.iter()
            .any(|x| x.summary.contains("ADS-C position report") && x.position.is_some())
    );
    assert!(
        d.iter()
            .any(|x| x.summary.contains("GSIF") && x.position.is_some())
    );
    assert!(d.iter().any(|x| x.summary.contains("CLNP")));
    assert!(d.iter().any(|x| x.summary.contains("CPDLC")));
}

#[test]
fn noise_threshold() {
    // Es/N0 of the strongest bursts (the aircraft are up to 6 dB weaker): 21 dB nearly every frame, 18 dB most
    let o = Options {
        snr_db: 21.0,
        seed: 2,
        ..Options::default()
    };
    let (d, sent) = decode(o, 12.0, 4096);
    assert!(
        d.len() * 100 >= sent * 90,
        "21 dB: sent {sent} decoded {}",
        d.len()
    );
    let o = Options {
        snr_db: 18.0,
        seed: 3,
        ..Options::default()
    };
    let (d, sent) = decode(o, 12.0, 4096);
    assert!(
        d.len() * 100 >= sent * 60,
        "18 dB: sent {sent} decoded {}",
        d.len()
    );
    // equal levels: 18 dB nearly all, 15 dB about half
    let o = Options {
        snr_db: 18.0,
        level_spread_db: 0.0,
        ..Options::default()
    };
    let (d, sent) = decode(o, 10.0, 4096);
    assert!(
        d.len() * 100 >= sent * 95,
        "18 dB equal: sent {sent} decoded {}",
        d.len()
    );
    let o = Options {
        snr_db: 15.0,
        level_spread_db: 0.0,
        ..Options::default()
    };
    let (d, sent) = decode(o, 10.0, 4096);
    assert!(
        d.len() * 100 >= sent * 45,
        "15 dB equal: sent {sent} decoded {}",
        d.len()
    );
}

/// A mirrored spectrum (I and Q swapped): the bursts are found by their training sequence turned round and decode as
/// well. The two channels lie either side of the centre, so the mirror puts each on the other.
#[test]
fn mirrored_spectrum() {
    let o = Options {
        channels: vec![136.825e6, 136.875e6],
        snr_db: 25.0,
        cfo_hz: 1500.0,
        ..Options::default()
    };
    let mut g = Vdl2Gen::new(o.clone());
    let mut x = samples(&mut g, RATE, 8.0);
    let sent = feed(&mut Vdl2Rx::new(), &x, 4096).len();
    x.iter_mut().for_each(|v| *v = v.conj());
    let got = feed(&mut Vdl2Rx::new(), &x, 4096).len();
    assert!(
        sent > 10 && got * 100 >= sent * 95,
        "sent {sent} mirrored {got}"
    );
}

#[test]
fn frequency_and_clock_offset() {
    let o = Options {
        cfo_hz: 1500.0,
        snr_db: 25.0,
        ..Options::default()
    };
    let (d, sent) = decode(o, 10.0, 4096);
    assert!(
        d.len() * 100 >= sent * 95,
        "cfo: sent {sent} decoded {}",
        d.len()
    );
    let o = Options {
        clock_ppm: 50.0,
        snr_db: 25.0,
        ..Options::default()
    };
    let (d, sent) = decode(o, 10.0, 4096);
    assert!(
        d.len() * 100 >= sent * 95,
        "clock: sent {sent} decoded {}",
        d.len()
    );
}

#[test]
fn tuning_and_channel_list() {
    // tuned 100 kHz higher: the receiver is told, so the channels are still found
    let mut g = Vdl2Gen::new(Options {
        center: 136.95e6,
        ..Options::default()
    });
    let x = samples(&mut g, RATE, 8.0);
    let mut rx = Vdl2Rx::new();
    rx.set_tuning(136.95e6, 0.0);
    rx.set_param("channels", "136.975, 136.875 136.900")
        .unwrap();
    let d = feed(&mut rx, &x, 4096);
    assert!(!d.is_empty());
    assert!(rx.set_param("channels", "99.9").is_err());
    assert!(rx.set_param("channels", "world").is_ok());
    assert!(rx.set_param("track", "maybe").is_err());
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let mut g = Vdl2Gen::new(Options {
        aircraft: 3,
        rate_factor: 3.0,
        ..Options::default()
    });
    let x = samples(&mut g, RATE, 3.0);
    let mut out = Vec::new();
    for b in [1usize, 37, 4096] {
        let mut rx = Vdl2Rx::new();
        rx.set_param("track", "false").unwrap();
        out.push(feed(&mut rx, &x, b));
    }
    assert!(!out[2].is_empty());
    assert_eq!(out[0], out[2]);
    assert_eq!(out[1], out[2]);
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = Vdl2Rx::new();
    bad_input(&mut rx);
}

#[test]
fn implausible_position_is_ignored() {
    use crate::common::pos_plausible;
    assert!(pos_plausible(51.0, 0.0, 0.0, 51.1, 0.0, 60.0));
    assert!(!pos_plausible(51.0, 0.0, 0.0, 41.0, 0.0, 60.0));
    assert!(!pos_plausible(51.0, 0.0, 0.0, 95.0, 0.0, 6000.0));
}

#[test]
#[ignore]
fn snr_sweep() {
    for snr in [18.0, 16.0, 15.0, 14.0, 13.0] {
        let mut g = Vdl2Gen::new(Options {
            snr_db: snr,
            level_spread_db: 0.0,
            ..Options::default()
        });
        g.keep_log = true;
        let mut rx = Vdl2Rx::new();
        rx.set_param("track", "false").unwrap();
        let (d, last) = run(&mut g, &mut rx, RATE, 10.0, 4096);
        let sent = g.sent.iter().filter(|s| s.0 < 9.9).count();
        eprintln!(
            "snr {snr}: sent {sent} got {} | {}",
            d.len(),
            rx.status().text
        );
        if let Some(t) = last.tables.iter().find(|t| t.key == "vdl2_channels") {
            for r in &t.rows {
                eprintln!("  {r:?}");
            }
        }
    }
}
