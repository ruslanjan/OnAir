// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::msg;
use super::rx::UplinkRx;
use super::signal::{FAR, MAIN_DB, UplinkGen, UplinkGenerator, UplinkTx, uplink_scene};
use super::*;
use rusty_air_sdr_core::{Complex32, Generator, RxOutput};

/// The scene through the receiver: generator at `RATE * (1 + ppm)`, receiver at `RATE`.
fn run(snr: f64, cfo: f64, ppm: f64, secs: f64, block: usize) -> (UplinkRx, RxOutput) {
    let mut g = UplinkGen::new(RATE * (1.0 + ppm * 1e-6), snr, cfo, 9);
    let mut rx = UplinkRx::new(RATE);
    rx.keep_events = true;
    let mut out = RxOutput::default();
    let mut buf = vec![Complex32::default(); block];
    let total = (secs * RATE) as usize;
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        rx.feed(&buf[..n], &mut out);
        done += n;
    }
    rx.flush(&mut out);
    (rx, out)
}

/// The Mode S interrogations of the scene in [0, secs), main beam only (not the sidelobe roll-calls): (time, frame).
fn expected(secs: f64, ppm: f64) -> Vec<(f64, msg::Frame)> {
    let mut v = Vec::new();
    uplink_scene(0.0, secs - 0.001, &mut v, MAIN_DB as f32);
    let mut e: Vec<(f64, msg::Frame)> = v
        .iter()
        .filter(|x| x.kind == 1 && x.level_db > MAIN_DB as f32 - 12.0)
        .map(|x| (x.sec * (1.0 + ppm * 1e-6), x.frame))
        .collect();
    e.sort_by(|a, b| a.0.total_cmp(&b.0));
    e
}

/// (found, wrong): every expected message decoded at its time with its bits, and decodes that match nothing.
fn score(rx: &UplinkRx, exp: &[(f64, msg::Frame)]) -> (usize, usize) {
    let got: Vec<_> = rx.events.iter().filter(|e| e.kind == 2).collect();
    let mut found = 0;
    for (t, f) in exp {
        if got.iter().any(|e| {
            (e.sec - t).abs() < 2e-6
                && e.msg.as_ref().map(|u| &u.b[..u.nbits / 8]) == Some(&f.b[..f.nbits / 8])
        }) {
            found += 1;
        } else {
            eprintln!("missing {t:.6} {:02X?}", &f.b[..f.nbits / 8]);
        }
    }
    let far: Vec<msg::Frame> = FAR
        .iter()
        .map(|&a| msg::uf45(4, a, 0, 0, 0, msg::sd_iis(3, 0)))
        .collect();
    let wrong = got
        .iter()
        .filter(|e| {
            let u = e.msg.as_ref().unwrap();
            let b = &u.b[..u.nbits / 8];
            !exp.iter().any(|(_, f)| &f.b[..f.nbits / 8] == b)
                && !far.iter().any(|f| &f.b[..7] == b)
        })
        .inspect(|e| {
            eprintln!(
                "wrong {:.6} {}",
                e.sec,
                msg::describe(e.msg.as_ref().unwrap())
            )
        })
        .count();
    (found, wrong)
}

#[test]
fn scene_decodes_at_24db() {
    let secs = 3.0;
    let (rx, out) = run(24.0, 0.0, 0.0, secs, 4096);
    let exp = expected(secs, 0.0);
    let (found, wrong) = score(&rx, &exp);
    eprintln!(
        "24 dB: {found}/{} wrong {wrong} counts {:?}",
        exp.len(),
        rx.counts
    );
    assert_eq!(found, exp.len());
    assert_eq!(wrong, 0);
    // Mode A/C: the SSR's 15 main-beam interrogations at 1.1 s, radar 1's two intermode all-calls
    let c = &rx.counts;
    assert_eq!(c.mode_a + c.mode_c - c.mode_ac_sidelobe, 15);
    assert_eq!(c.intermode_acs, 2);
    assert!(out.decodes.len() as u64 == c.mode_s);
    assert!(out.decodes.iter().any(|d| d.summary.contains("BDS")));
    assert!(out.tables.iter().any(|t| t.key == "interrogators"));
    // the interrogators: II 3, SI 17, Mode A/C, intermode
    let ints = UplinkRx::interrogators(&mut { rx });
    assert!(ints.iter().any(|i| i.ii == 3));
    assert!(ints.iter().any(|i| i.si == 17));
}

#[test]
fn offsets_and_clock_error_at_20db() {
    let secs = 3.0;
    let (rx, _) = run(20.0, 120e3, 100.0, secs, 4096);
    let exp = expected(secs, 100.0);
    let (found, wrong) = score(&rx, &exp);
    eprintln!(
        "20 dB +120 kHz 100 ppm: {found}/{} wrong {wrong}",
        exp.len()
    );
    // the weakest of the scene are 11.5 dB over the noise here; the address / parity formats have no check, so a
    // bit error can give a wrong message (the aircraft table marks an address seen once as not confirmed)
    assert!(found * 100 >= exp.len() * 85, "{found}/{}", exp.len());
    assert!(wrong <= 1);
    // carrier offset: the mean of the transmitters' offsets (0, 15 kHz, -40 kHz) plus 120 kHz
    let m = rx.mean_cfo();
    assert!(m > 90e3 && m < 140e3, "{m}");
}

#[test]
fn rotation_and_tables_over_15s() {
    let (mut rx, _) = run(22.0, 0.0, 0.0, 15.0, 65536);
    let ints = rx.interrogators();
    let ii3 = ints.iter().find(|i| i.ii == 3).expect("II 3");
    assert!((ii3.period_sec - 4.8).abs() < 0.05, "{}", ii3.period_sec);
    let si = ints.iter().find(|i| i.si == 17).expect("SI 17");
    assert!((si.period_sec - 10.0).abs() < 0.05, "{}", si.period_sec);
    let ac = ints.iter().find(|i| i.kind == 1).expect("Mode A/C");
    assert!((ac.period_sec - 6.0).abs() < 0.05, "{}", ac.period_sec);
    assert!(ac.sidelobe > 0);
    let air = rx.aircraft();
    let a = air.iter().find(|a| a.addr == 0x4CA2B1).expect("4CA2B1");
    assert!(a.confirmed && !a.registers.is_empty());
    let t = rx.tcas();
    assert!(t.iter().any(|t| t.from == 0x4CA2B1 && t.to == 0x3C6586));
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let secs = 0.6;
    let sums = |b| {
        let (_, out) = run(22.0, 5e3, 0.0, secs, b);
        out.decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect::<Vec<_>>()
    };
    let a = sums(4096);
    assert!(a.len() >= 5);
    assert_eq!(a, sums(37));
    assert_eq!(a, sums(1));
}

#[test]
fn noise_and_junk_do_not_decode_or_panic() {
    let mut g = UplinkGenerator::new(RATE, 0.05, 0.0, 3);
    let mut rx = UplinkRx::new(RATE);
    let mut out = RxOutput::default();
    let mut buf = vec![Complex32::default(); 100_000];
    for _ in 0..20 {
        g.generate(&mut buf);
        rx.feed(&buf, &mut out);
    }
    assert_eq!(rx.counts.mode_s, 0);
    assert_eq!(rx.counts.mode_a + rx.counts.mode_c, 0);
    let mut r = receiver();
    r.process(&[], &mut out);
    r.process(&vec![Complex32::new(f32::NAN, 1.0); 70_000], &mut out);
    r.process(&vec![Complex32::new(1e30, -1e30); 70_000], &mut out);
    r.process(&vec![Complex32::new(1.0, 0.0); 70_000], &mut out);
    let mut s = 1u64;
    let junk: Vec<Complex32> = (0..200_000)
        .map(|_| {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            Complex32::new((s & 0xFF) as f32 - 128.0, ((s >> 8) & 0xFF) as f32 - 128.0)
        })
        .collect();
    r.process(&junk, &mut out);
    let _ = r.status();
    let mut rx = UplinkRx::new(f64::NAN);
    rx.flush(&mut out);
}

#[test]
fn single_mode_s_with_p5_is_counted_not_decoded() {
    let mut g = UplinkGenerator::new(RATE, 0.002, 0.0, 1);
    g.add(UplinkTx {
        sec: 0.001,
        kind: 1,
        p2_db: 0.0,
        p5: true,
        frame: msg::uf11(0, 3, 0),
        ..UplinkTx::default()
    });
    g.add(UplinkTx {
        sec: 0.002,
        kind: 1,
        p2_db: 0.0,
        frame: msg::uf24(0x123456, 1, 3, &[7; 10]),
        ..UplinkTx::default()
    });
    let mut buf = vec![Complex32::default(); 40_000];
    g.generate(&mut buf);
    let mut rx = UplinkRx::new(RATE);
    let mut out = RxOutput::default();
    rx.feed(&buf, &mut out);
    rx.flush(&mut out);
    assert_eq!(rx.counts.mode_s_sidelobe, 1);
    assert_eq!(rx.counts.uf[24], 1);
    assert!(out.decodes[0].summary.contains("123456"));
}

/// SNR sweep of single UF4 / UF20 roll-calls with random phase and 30 kHz offset (run with --ignored --nocapture).
#[test]
#[ignore]
fn snr_sweep() {
    for snr in [6.0f32, 8.0, 10.0, 12.0, 14.0, 16.0] {
        let mut g = UplinkGenerator::new(RATE, 10f64.powf((-12.0 - snr as f64) / 20.0), 30e3, 11);
        let n = 200;
        let mut frames = Vec::new();
        for i in 0..n {
            let f = if i % 2 == 0 {
                msg::uf45(4, 0x100000 + i as u32 * 7919, 0, 20, 7, msg::sd_iis(3, 0))
            } else {
                msg::uf2021(
                    20,
                    0x200000 + i as u32 * 7919,
                    0,
                    21,
                    7,
                    msg::sd_iis(3, 0),
                    &[i as u8; 7],
                )
            };
            frames.push(f);
            g.add(UplinkTx {
                sec: 0.0005 + i as f64 * 0.0002,
                kind: 1,
                p2_db: 0.0,
                phase: i as f32,
                frame: f,
                ..UplinkTx::default()
            });
        }
        let mut buf = vec![Complex32::default(); (0.0006 * RATE) as usize + n * 2000];
        g.generate(&mut buf);
        let mut rx = UplinkRx::new(RATE);
        rx.keep_events = true;
        let mut out = RxOutput::default();
        rx.feed(&buf, &mut out);
        rx.flush(&mut out);
        let got: Vec<_> = rx.events.iter().filter_map(|e| e.msg.clone()).collect();
        let ok = got
            .iter()
            .filter(|u| frames.iter().any(|f| f.b == u.b))
            .count();
        for e in rx.events.iter().filter(|e| e.kind != 2) {
            eprintln!("  kind {} at {:.6} lvl {:.1}", e.kind, e.sec, e.level_db);
        }
        for u in got.iter().filter(|u| !frames.iter().any(|f| f.b == u.b)) {
            let f = frames
                .iter()
                .max_by_key(|f| {
                    f.b.iter()
                        .zip(u.b.iter())
                        .map(|(a, b)| 8 - (a ^ b).count_ones())
                        .sum::<u32>()
                })
                .unwrap();
            let diff: Vec<usize> = (0..u.nbits)
                .filter(|&k| (f.b[k / 8] ^ u.b[k / 8]) & (0x80 >> (k % 8)) != 0)
                .collect();
            eprintln!("  wrong bits {diff:?}");
        }
        eprintln!(
            "{snr} dB: {ok}/{n} right, {} wrong, {} bad",
            got.len() - ok,
            rx.counts.bad
        );
    }
}
