// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generator through receiver: clean, noisy, multipath, offsets, block sizes and junk input.

use crate::fec::TS_BYTES;
use crate::modulator::{AtscGen, Channel, Echo};
use crate::receiver::{ATSC, AtscReceiver, RATE};
use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};

struct Run {
    rx: AtscReceiver,
    sent: Vec<[u8; TS_BYTES]>,
    got: Vec<([u8; TS_BYTES], bool)>,
    services: Vec<String>,
}

fn run(ch: Channel, seconds: f64, block: usize) -> Run {
    let mut g = AtscGen::new(ATSC, RATE, ch);
    g.set_log(true);
    let mut rx = AtscReceiver::new(RATE);
    rx.set_capture(true);
    let total = (seconds * RATE) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); 65536];
    let mut out = RxOutput::default();
    let mut services = Vec::new();
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        for c in buf[..n].chunks(block) {
            rx.process(c, &mut out);
            for d in out.decodes.drain(..) {
                services.push(d.summary);
            }
            out.clear();
        }
        done += n;
    }
    let sent = g.take_log();
    let got = rx.take_capture();
    Run {
        rx,
        sent,
        got,
        services,
    }
}

/// The received packets against the sent ones: (good, bad), after checking that every good
/// packet is the one sent at its place (aligned on the first good packet that is not a null packet).
fn compare(r: &Run) -> (usize, usize) {
    let is_null = |p: &[u8; TS_BYTES]| p[1] & 0x1F == 0x1F && p[2] == 0xFF;
    let Some(first) = r.got.iter().position(|p| p.1 && !is_null(&p.0)) else {
        return (0, r.got.len());
    };
    let start = r
        .sent
        .iter()
        .position(|s| *s == r.got[first].0)
        .expect("first good packet was never sent");
    let off = start as i64 - first as i64;
    let mut good = 0;
    let mut bad = 0;
    for (i, (p, ok)) in r.got.iter().enumerate() {
        let k = i as i64 + off;
        if *ok {
            assert!(
                k >= 0 && (k as usize) < r.sent.len(),
                "packet {i} out of range"
            );
            assert_eq!(
                &p[..],
                &r.sent[k as usize][..],
                "packet {i} differs from the one sent"
            );
            good += 1;
        } else {
            bad += 1;
        }
    }
    (good, bad)
}

fn has_services(r: &Run) -> bool {
    let a = r.services.iter().any(|s| s.contains("ONAIR-1"));
    let b = r.services.iter().any(|s| s.contains("ONAIR-2"));
    a && b
}

#[test]
fn clean_signal_bit_exact() {
    let r = run(Channel::default(), 0.6, 4096);
    let (good, bad) = compare(&r);
    eprintln!(
        "clean: {good} good {bad} bad, services {:?}, {:?}",
        r.services,
        r.rx.telemetry().snr_db
    );
    assert!(good > 3000, "{good} packets");
    assert_eq!(bad, 0);
    assert!(has_services(&r), "{:?}", r.services);
    assert!(r.rx.status().locked);
}

#[test]
#[ignore]
fn explore() {
    let cases: Vec<(&str, Channel)> = vec![
        (
            "snr 20",
            Channel {
                snr_db: 20.0,
                ..Default::default()
            },
        ),
        (
            "snr 16",
            Channel {
                snr_db: 16.0,
                ..Default::default()
            },
        ),
        (
            "snr 15.5",
            Channel {
                snr_db: 15.5,
                ..Default::default()
            },
        ),
        (
            "snr 15",
            Channel {
                snr_db: 15.0,
                ..Default::default()
            },
        ),
        (
            "snr 14.5",
            Channel {
                snr_db: 14.5,
                ..Default::default()
            },
        ),
        (
            "cfo 20k",
            Channel {
                cfo_hz: 20e3,
                snr_db: 25.0,
                ..Default::default()
            },
        ),
        (
            "cfo -150k",
            Channel {
                cfo_hz: -150e3,
                snr_db: 25.0,
                ..Default::default()
            },
        ),
        (
            "sro 30",
            Channel {
                sro_ppm: 30.0,
                snr_db: 25.0,
                ..Default::default()
            },
        ),
        (
            "echo -6dB 3us",
            Channel {
                snr_db: 25.0,
                echoes: vec![Echo {
                    delay_us: 3.0,
                    gain_db: -6.0,
                    phase_deg: 40.0,
                }],
                ..Default::default()
            },
        ),
        (
            "echoA -3dB 10us",
            Channel {
                snr_db: 99.0,
                echoes: vec![Echo {
                    delay_us: 10.0,
                    gain_db: -3.0,
                    phase_deg: 120.0,
                }],
                ..Default::default()
            },
        ),
        (
            "echoB -10dB -2us",
            Channel {
                snr_db: 25.0,
                echoes: vec![Echo {
                    delay_us: -2.0,
                    gain_db: -10.0,
                    phase_deg: 0.0,
                }],
                ..Default::default()
            },
        ),
        (
            "echoC -6dB 5us",
            Channel {
                snr_db: 25.0,
                echoes: vec![Echo {
                    delay_us: 5.0,
                    gain_db: -6.0,
                    phase_deg: 0.0,
                }],
                ..Default::default()
            },
        ),
        (
            "echo -3dB 10us + pre -10dB -2us",
            Channel {
                snr_db: 25.0,
                echoes: vec![
                    Echo {
                        delay_us: 10.0,
                        gain_db: -3.0,
                        phase_deg: 120.0,
                    },
                    Echo {
                        delay_us: -2.0,
                        gain_db: -10.0,
                        phase_deg: 0.0,
                    },
                ],
                ..Default::default()
            },
        ),
    ];
    let only = std::env::var("ATSC_CASE").unwrap_or_default();
    for (name, ch) in cases {
        if !name.contains(only.as_str()) {
            continue;
        }
        let t = std::time::Instant::now();
        let r = run(ch, 0.6, 4096);
        let (good, bad) = compare(&r);
        let tel = r.rx.telemetry();
        eprintln!(
            "{name}: {good} good {bad} bad, svc {} snr {:.1}/{:.1} cfo {:.0} sro {:.1} dfe {} {:?}",
            has_services(&r),
            tel.snr_db,
            tel.data_snr_db,
            tel.cfo_hz,
            tel.sro_ppm,
            tel.dfe,
            t.elapsed()
        );
    }
}

/// Bad packets among the last `frac` of the received ones.
fn bad_tail(r: &Run, frac: f64) -> (usize, usize) {
    let n = r.got.len();
    let from = n - (n as f64 * frac) as usize;
    let bad = r.got[from..].iter().filter(|p| !p.1).count();
    (bad, n - from)
}

/// 8-VSB's threshold of visibility is about 15 dB: from there on the steady state is free of errors.
#[test]
fn white_noise_at_15_db() {
    let r = run(
        Channel {
            snr_db: 15.0,
            seed: 7,
            ..Default::default()
        },
        0.9,
        4096,
    );
    let (good, bad) = compare(&r);
    let (tb, tn) = bad_tail(&r, 0.5);
    eprintln!(
        "15 dB: {good} good {bad} bad, last half {tb}/{tn} bad, {:?}",
        r.services
    );
    assert!(good > 7000, "{good}");
    assert!(tb * 100 <= tn, "{tb} of {tn} bad in the second half");
    assert!(has_services(&r), "{:?}", r.services);
}

/// A strong post-echo beyond the plain equaliser (-3 dB at 10 us, 108 symbols) and a pre-echo (-10 dB at -2 us).
#[test]
fn multipath_echoes() {
    let ch = Channel {
        snr_db: 25.0,
        echoes: vec![
            Echo {
                delay_us: 10.0,
                gain_db: -3.0,
                phase_deg: 120.0,
            },
            Echo {
                delay_us: -2.0,
                gain_db: -10.0,
                phase_deg: 0.0,
            },
        ],
        seed: 3,
        ..Default::default()
    };
    let r = run(ch, 0.7, 4096);
    let (good, bad) = compare(&r);
    let (tb, tn) = bad_tail(&r, 0.5);
    eprintln!(
        "echoes: {good} good {bad} bad, last half {tb}/{tn}, {:?}",
        r.services
    );
    assert!(good > 6000, "{good}");
    // The data SNR left after equalisation is about 16 dB here: near the threshold, a few packets in a thousand fail.
    // The count depends on the last bits of sin, cos and exp, which differ between the C libraries of the systems:
    // 44 of 4030 (1.1 %) with the Microsoft library, under 1 % with glibc. The limit is 2 %: an equaliser that
    // did not cancel the echo loses most packets, not one in fifty.
    assert!(tb * 50 <= tn, "{tb} of {tn} bad in the second half");
    assert!(has_services(&r), "{:?}", r.services);
    assert!(r.rx.telemetry().dfe);
}

/// Carrier offset -150 kHz (found by the pilot search) and a sample clock 30 ppm fast.
#[test]
fn carrier_and_clock_offset() {
    let ch = Channel {
        snr_db: 25.0,
        cfo_hz: -150e3,
        sro_ppm: 30.0,
        seed: 5,
        ..Default::default()
    };
    let r = run(ch, 0.6, 4096);
    let (good, _) = compare(&r);
    let (tb, tn) = bad_tail(&r, 0.5);
    let t = r.rx.telemetry();
    eprintln!(
        "offsets: {good} good, last half {tb}/{tn}, cfo {:.0} sro {:.1}",
        t.cfo_hz, t.sro_ppm
    );
    assert!(good > 5000, "{good}");
    assert_eq!(tb, 0);
    assert!((t.cfo_hz + 150e3).abs() < 100.0, "{}", t.cfo_hz);
    assert!((t.sro_ppm - 30.0).abs() < 3.0, "{}", t.sro_ppm);
    assert!(has_services(&r));
}

/// I and Q swapped (a mirrored spectrum): the pilot search finds it at the upper edge.
#[test]
fn mirrored_spectrum() {
    let mut g = AtscGen::new(
        ATSC,
        RATE,
        Channel {
            snr_db: 30.0,
            ..Default::default()
        },
    );
    let mut rx = AtscReceiver::new(RATE);
    let mut out = RxOutput::default();
    let mut services = Vec::new();
    let mut buf = vec![Complex32::new(0.0, 0.0); 65536];
    for _ in 0..(0.5 * RATE) as usize / buf.len() {
        g.generate(&mut buf);
        for v in buf.iter_mut() {
            *v = Complex32::new(v.im, v.re);
        }
        rx.process(&buf, &mut out);
        services.extend(out.decodes.drain(..).map(|d| d.summary));
        out.clear();
    }
    assert!(rx.telemetry().mirrored);
    assert!(
        services.iter().any(|s| s.contains("ONAIR-1")),
        "{services:?}"
    );
}

/// Blocks of 1, 37 and 4096 samples give the same services and the same (bit-exact) packets.
#[test]
fn block_sizes() {
    let mut results = Vec::new();
    for block in [1usize, 37, 4096] {
        let r = run(Channel::default(), 0.4, block);
        let (good, bad) = compare(&r);
        assert_eq!(bad, 0, "block {block}");
        let mut svc = r.services.clone();
        svc.sort();
        let first_good = r
            .got
            .iter()
            .filter(|p| p.1)
            .map(|p| p.0)
            .collect::<Vec<_>>();
        results.push((block, good, svc, first_good));
    }
    for w in results.windows(2) {
        assert_eq!(w[0].2, w[1].2, "services, blocks {} and {}", w[0].0, w[1].0);
        assert_eq!(w[0].3, w[1].3, "packets, blocks {} and {}", w[0].0, w[1].0);
    }
    assert!(results[0].1 > 3000);
}

/// Junk never panics: empty, NaN, infinities, huge values, random noise, a rate too low.
#[test]
fn junk_input() {
    let mut rx = AtscReceiver::new(RATE);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 300_000],
        &mut out,
    );
    rx.process(&vec![Complex32::new(1e30, -1e30); 300_000], &mut out);
    let mut n = crate::modulator::Noise::new(9);
    let noise: Vec<Complex32> = (0..2_000_000)
        .map(|_| Complex32::new(n.gauss() as f32, n.gauss() as f32))
        .collect();
    rx.process(&noise, &mut out);
    assert!(!rx.status().locked);
    rx.reset();
    rx.process(&noise[..1000], &mut out);
    let mut slow = AtscReceiver::new(1e6);
    slow.process(&noise[..10000], &mut out);
    assert!(!slow.status().locked);
    let mut nan_rate = AtscReceiver::new(f64::NAN);
    nan_rate.process(&noise[..100], &mut out);
    for (k, v) in [("service", "x"), ("nope", "1")] {
        let _ = rx.set_param(k, v);
    }
    let _ = rx.params();
}

/// The generator at another rate (8 Msps) with the receiver at that rate.
#[test]
fn other_rate() {
    let rate = 8e6;
    let mut g = AtscGen::new(
        ATSC,
        rate,
        Channel {
            snr_db: 30.0,
            ..Default::default()
        },
    );
    let mut rx = AtscReceiver::new(rate);
    let mut out = RxOutput::default();
    let mut buf = vec![Complex32::new(0.0, 0.0); 65536];
    let mut found = false;
    for _ in 0..(0.4 * rate) as usize / buf.len() {
        g.generate(&mut buf);
        rx.process(&buf, &mut out);
        found |= out.decodes.iter().any(|d| d.summary.contains("ONAIR-2"));
        out.clear();
    }
    assert!(found);
    assert!(rx.status().locked);
}
