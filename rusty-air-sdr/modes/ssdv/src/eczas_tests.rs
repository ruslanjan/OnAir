// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! e-Czas: the frame codec and the test signal through the receiver (as C++ tests/eczas/test_eczas_live.cpp).

use crate::eczas::*;
use crate::eczas_gen::{EczasGen, GenConfig, frame_for, poland_offset_hours};
use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};

struct Res {
    rx: EczasRx,
    ok: usize,
    wrong_stamp: usize,
    bias_ms: f64,
    max_dev_ms: f64,
    decodes: Vec<String>,
}

fn run_block(mut gc: GenConfig, secs: f64, block: usize) -> Res {
    gc.start_utc = unix_of(2026, 8, 13, 17, 0, 0) as f64;
    let start = gc.start_utc;
    let mut g = EczasGen::new(gc.clone());
    let mut rx = EczasRx::new();
    rx.set_clock_mode(ClockMode::Origin(start));
    rx.set_location(52.23, 21.01);
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let total = (secs * gc.rate) as usize;
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        decodes.extend(out.decodes.iter().map(|d| d.summary.clone()));
        done += n;
    }
    let (mut ok, mut wrong, mut sum, mut cnt, mut maxd) = (0, 0, 0.0, 0, 0.0f64);
    for l in rx.log().filter(|l| l.kind == 0) {
        ok += 1;
        let p: Vec<i64> = l.text[..19]
            .split(|c: char| !c.is_ascii_digit())
            .filter_map(|s| s.parse().ok())
            .collect();
        let t = unix_of(
            p[0],
            p[1] as u32,
            p[2] as u32,
            p[3] as u32,
            p[4] as u32,
            p[5] as u32,
        );
        if t % 3 != 0 {
            wrong += 1;
        }
        let true_start = (t as f64 - start) * (1.0 + gc.clock_ppm * 1e-6) + gc.delay_ms * 1e-3;
        let dev = (l.stream_sec - true_start) * 1000.0;
        if dev.abs() > 1500.0 {
            wrong += 1;
        }
        sum += dev;
        cnt += 1;
        maxd = maxd.max(dev.abs());
    }
    Res {
        rx,
        ok,
        wrong_stamp: wrong,
        bias_ms: sum / cnt.max(1) as f64,
        max_dev_ms: maxd,
        decodes,
    }
}

fn run(gc: GenConfig, secs: f64) -> Res {
    run_block(gc, secs, 8192)
}

#[test]
fn frame_codec() {
    for (per, tz, fl, sk) in [
        (0u32, 0, 0u8, 0u8),
        (0x3FFF_FFFF, 3, 7, 3),
        (12345678, 2, 4, 1),
        (999, 1, 1, 2),
    ] {
        let f = encode_time_frame(per, tz, fl, sk);
        let p = decode_time_frame(&f).unwrap();
        assert_eq!((p.periods3s, p.tz_hours, p.tx_state), (per, tz, sk));
        assert_eq!(
            (p.leap_announce, p.leap_subtract, p.dst_change_soon),
            (fl & 4 != 0, fl & 2 != 0, fl & 1 != 0)
        );
        assert_eq!(p.utc_sec, EPOCH_UTC + per as i64 * 3);
        assert_eq!(p.local_sec, p.utc_sec + 3600 * tz as i64);
    }
    // every single bit error in the scrambled payload and check byte is caught
    let f = encode_time_frame(1000, 2, 0, 0);
    let mut caught = 0;
    for bit in 24..96 {
        if (64..88).contains(&bit) {
            continue;
        }
        let mut g = f;
        g[bit / 8] ^= 1 << (7 - bit % 8);
        if decode_time_frame(&g).is_err() {
            caught += 1;
        }
    }
    assert_eq!(caught, 48);
    assert_eq!(
        civil(unix_of(2028, 2, 29, 23, 59, 59)),
        (2028, 2, 29, 23, 59, 59)
    );
    assert_eq!(poland_offset_hours(unix_of(2026, 3, 29, 0, 59, 59)), 1);
    assert_eq!(poland_offset_hours(unix_of(2026, 3, 29, 1, 0, 0)), 2);
    assert_eq!(poland_offset_hours(unix_of(2026, 10, 25, 0, 59, 59)), 2);
    assert_eq!(poland_offset_hours(unix_of(2026, 10, 25, 1, 0, 0)), 1);
    assert!(decode_time_frame(&frame_for(0, 1, &GenConfig::default())).is_err());
}

#[test]
fn clean_signal() {
    let r = run(
        GenConfig {
            snr_db: 99.0,
            delay_ms: 0.63,
            ..GenConfig::default()
        },
        60.0,
    );
    assert!(
        r.ok >= 4 && r.wrong_stamp == 0,
        "{} ok {} wrong",
        r.ok,
        r.wrong_stamp
    );
    assert_eq!(r.rx.packet().map(|p| p.tz_hours), Some(2));
    assert!(
        r.bias_ms.abs() < 12.0 && r.max_dev_ms < 25.0,
        "bias {} max {}",
        r.bias_ms,
        r.max_dev_ms
    );
    let off = r.rx.clock_offset_ms().unwrap();
    assert!(off.abs() < 25.0, "clock offset {off}");
    assert!(r.rx.snr_db() > 25.0 && r.rx.other_frames() >= 5);
    assert!(r.rx.status().locked);
    assert_eq!(r.decodes.len(), r.ok);
}

#[test]
fn carrier_offsets() {
    for cfo in [-150.0, -30.0, 0.0, 45.0, 140.0] {
        let r = run(
            GenConfig {
                snr_db: 30.0,
                cfo_hz: cfo,
                ..GenConfig::default()
            },
            60.0,
        );
        assert!(r.ok >= 4 && r.wrong_stamp == 0, "{cfo} Hz: {} ok", r.ok);
        assert!(
            (r.rx.cfo_hz() - cfo).abs() < 3.0,
            "{cfo} tracked {}",
            r.rx.cfo_hz()
        );
    }
}

#[test]
fn snr_levels_and_fading() {
    for snr in [17.0, 22.0, 30.0] {
        let r = run(
            GenConfig {
                snr_db: snr,
                ..GenConfig::default()
            },
            120.0,
        );
        if snr < 20.0 {
            assert_eq!(r.wrong_stamp, 0);
            assert!(
                (r.rx.snr_db() - snr).abs() < 3.0,
                "{snr} measured {}",
                r.rx.snr_db()
            );
            continue;
        }
        assert!(
            r.wrong_stamp == 0 && r.ok >= 7,
            "{snr} dB: {} ok of 10",
            r.ok
        );
        assert!(
            (r.rx.snr_db() - snr).abs() < 3.0,
            "{snr} measured {}",
            r.rx.snr_db()
        );
    }
    let r = run(
        GenConfig {
            snr_db: 40.0,
            amp: 0.03,
            ..GenConfig::default()
        },
        30.0,
    );
    assert!(
        r.ok >= 2 && (r.rx.level_db() - 20.0 * 0.03f64.log10()).abs() < 2.0,
        "level {}",
        r.rx.level_db()
    );
    let r = run(
        GenConfig {
            snr_db: 30.0,
            am_depth: 0.6,
            ..GenConfig::default()
        },
        60.0,
    );
    assert!(r.ok >= 3 && r.wrong_stamp == 0);
}

#[test]
fn clock_rate_offset() {
    for ppm in [-100.0, 100.0] {
        let r = run(
            GenConfig {
                snr_db: 30.0,
                clock_ppm: ppm,
                ..GenConfig::default()
            },
            60.0,
        );
        assert!(r.ok >= 3 && r.wrong_stamp == 0, "{ppm} ppm: {} ok", r.ok);
    }
}

#[test]
fn flags_in_every_slot() {
    for tz in 0..4 {
        for fl in [0u8, 7] {
            let gc = GenConfig {
                snr_db: 40.0,
                tz_hours: Some(tz),
                flags: fl,
                tx_state: ((tz as u8) + fl) & 3,
                time_slot_stride: 1,
                other_slots: false,
                ..GenConfig::default()
            };
            let r = run(gc, 15.0);
            let p = r.rx.packet().unwrap();
            assert!(
                r.ok >= 3
                    && p.tz_hours == tz
                    && p.leap_announce == (fl & 4 != 0)
                    && p.dst_change_soon == (fl & 1 != 0)
            );
            assert_eq!(p.tx_state, ((tz as u8) + fl) & 3);
        }
    }
}

#[test]
fn noise_carrier_and_weak() {
    let r = run(
        GenConfig {
            snr_db: -10.0,
            carrier_only: true,
            ..GenConfig::default()
        },
        20.0,
    );
    assert!(r.ok == 0 && !r.rx.carrier());
    let r = run(
        GenConfig {
            snr_db: 30.0,
            carrier_only: true,
            ..GenConfig::default()
        },
        20.0,
    );
    assert!(r.ok == 0 && r.rx.carrier() && r.rx.snr_db() > 20.0);
    let r = run(
        GenConfig {
            snr_db: 5.0,
            ..GenConfig::default()
        },
        60.0,
    );
    assert_eq!(r.wrong_stamp, 0);
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let gc = GenConfig {
        snr_db: 30.0,
        cfo_hz: 20.0,
        ..GenConfig::default()
    };
    let a = run_block(gc.clone(), 30.0, 4096).decodes;
    assert!(a.len() >= 2, "{a:?}");
    for bs in [1, 37] {
        assert_eq!(a, run_block(gc.clone(), 30.0, bs).decodes, "block {bs}");
    }
}

#[test]
fn bad_input_does_not_panic() {
    let mut r = EczasRx::new();
    let mut out = RxOutput::default();
    r.process(&[], &mut out);
    let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 50_000];
    junk[9] = Complex32::new(1e30, 1e30);
    r.process(&junk, &mut out);
    let mut rng = crate::util::Rng::new(3);
    let rnd: Vec<_> = (0..200_000)
        .map(|_| Complex32::new(rng.gauss() as f32 * 1e4, rng.gauss() as f32))
        .collect();
    r.process(&rnd, &mut out);
    assert!(
        r.set_param("lat", "NaN").is_err()
            && r.set_param("lat", "45").is_ok()
            && r.set_param("clock", "x").is_err()
    );
    r.reset();
    let _ = r.status();
    let mut g = EczasGen::new(GenConfig {
        rate: f64::NAN,
        snr_db: f64::NAN,
        start_utc: f64::NAN,
        ..GenConfig::default()
    });
    let mut b = vec![Complex32::default(); 100];
    g.generate(&mut b);
}
