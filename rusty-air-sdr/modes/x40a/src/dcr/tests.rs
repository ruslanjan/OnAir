// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn rx_at(fs: f64) -> X40Rx {
    X40Rx::new(ID, Kind::Decoder, fs, Box::<DcrDec>::default())
}
fn field<'a>(d: &'a rusty_air_sdr_core::Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|x| x.0 == k)
        .map(|x| x.1.as_str())
        .unwrap_or("")
}
fn find(o: &rusty_air_sdr_core::RxOutput, kind: &str, id: &str, text: &str) -> bool {
    o.decodes.iter().any(|d| {
        field(d, "kind") == kind && field(d, "id").contains(id) && field(d, "text").contains(text)
    })
}
fn calls(o: &rusty_air_sdr_core::RxOutput, prefix: &str) -> Vec<String> {
    o.decodes
        .iter()
        .filter(|d| field(d, "kind") == "Call" && field(d, "id").starts_with(prefix))
        .map(|d| field(d, "id").to_string())
        .collect()
}
struct Tx {
    uc: u32,
    mfr: u32,
    comm: u32,
    csm: String,
}
fn sweep(count: usize, seed: u32) -> Vec<Tx> {
    let ucs = [1, 0, 511, 256, 255, 100, 2, 384, 77, 5, 9, 33];
    let mfrs = [0, 5, 127, 64, 0, 33, 1, 0];
    let mut r = seed;
    (0..count)
        .map(|i| {
            r = r.wrapping_mul(1664525).wrapping_add(1013904223);
            let mut csm = String::new();
            for k in 0..9 {
                csm.push(char::from(b'0' + ((r >> (k + 4)) % 10) as u8));
                r = r.wrapping_mul(22695477).wrapping_add(1);
            }
            Tx {
                uc: ucs[i % 12],
                mfr: mfrs[i % 8],
                comm: if i % 3 == 2 { 1 } else { 0 },
                csm,
            }
        })
        .collect()
}
fn segs(txs: &[Tx], gap: f64) -> Vec<Seg> {
    txs.iter()
        .map(|t| Seg {
            sym: tx_syms(t.uc, t.mfr, t.comm, &t.csm, 6),
            gap,
        })
        .collect()
}
/// (found in order, wrong)
fn score(o: &rusty_air_sdr_core::RxOutput, txs: &[Tx], label: &str) -> (usize, usize) {
    let pre = if label.is_empty() {
        "UC ".to_string()
    } else {
        format!("{label} UC ")
    };
    let got = calls(o, &pre);
    let (mut found, mut gi) = (0, 0);
    for t in txs {
        let want = format!("{pre}{}", t.uc);
        if let Some(k) = (gi..got.len()).find(|&k| got[k] == want) {
            found += 1;
            gi = k + 1;
        }
    }
    (found, got.len().saturating_sub(found))
}

#[test]
fn plan_table() {
    let n351 = plan().iter().filter(|c| c.band == 351).count();
    assert_eq!(n351, 97);
    let hz = |l: &str| plan().iter().find(|c| c.label == l).map_or(-1.0, |c| c.hz);
    assert!((hz("351 MHz ch 15") - 351.2875e6).abs() < 1.0);
    assert!((hz("351 MHz ch 82") - 351.1e6).abs() < 1.0);
    assert!((hz("351 MHz S15") - 351.1625e6).abs() < 1.0);
    assert!((hz("467 MHz ch 75") - 465.153125e6).abs() < 1.0);
    assert!((hz("relay D10 output") - 468.853125e6).abs() < 1.0);
    assert!(find_channel(351.2875e6 + 300.0).is_some_and(|c| c.calling));
    assert!(find_channel(100e6).is_none());
}

#[test]
fn standard_test_frames() {
    // ARIB STD-T98 chapter 7: user code test 1 (UC 1) and the private communication test (UC 511, scrambled)
    let sigs = [
        (
            "C60DB46E960168D",
            "8E4DB4AD8F1D6FC",
            "4CAADE8B26E4F28288C68A7429A4ECD00822",
            "CEA2FC018CECDA0AA0EE8A7E2B26CCF88A08",
            1,
            "normal",
        ),
        (
            "FF0F705A9A1BBAB",
            "B74F70998307BDA",
            "EA8AACD526C46E1AAE6B36177F4F559B4B03",
            "C0A8A77326001E8E205EB25A2946C92D4193",
            511,
            "privacy scrambled",
        ),
    ];
    for fs in [48_000.0, RATE] {
        for (sb, end, t1, t2, uc, comm) in sigs {
            let s = Seg {
                sym: spec_transmission(sb, sb, end, t1, t2, 24),
                gap: 0.5,
            };
            let x = capture(
                &[s],
                &Imp {
                    fs,
                    ..Imp::default()
                },
                0.3,
                2.0,
            );
            let o = run(&mut rx_at(fs), &x, 4096);
            let id = format!("UC {uc}");
            assert!(
                find(&o, "Call", &id, comm),
                "{fs} UC {uc}: {:?}",
                o.decodes.iter().map(|d| &d.summary).collect::<Vec<_>>()
            );
            assert!(find(&o, "Call sign", "100000001", ""));
            assert!(find(&o, "Call end", &id, "end-of-communication message"));
            let vf = fact_num(&o, "voice frames");
            assert!((88.0..=100.0).contains(&vf), "{vf}");
        }
    }
}

#[test]
fn impairments() {
    // (name, fs, cfo, ppm, snr, dev, inverted)
    let cases = [
        ("clean 48 ksps", 48_000.0, 0.0, 0.0, 99.0, 1.0, false),
        ("carrier -2000 Hz", 48_000.0, -2000.0, 0.0, 99.0, 1.0, false),
        (
            "carrier +2000 Hz, 250 ksps",
            RATE,
            2000.0,
            0.0,
            99.0,
            1.0,
            false,
        ),
        ("clock +150 ppm", 48_000.0, 0.0, 150.0, 99.0, 1.0, false),
        (
            "reversed, deviation x 0.85",
            48_000.0,
            0.0,
            -150.0,
            99.0,
            0.85,
            true,
        ),
        ("deviation x 1.15", 48_000.0, 300.0, 0.0, 99.0, 1.15, false),
        (
            "18 dB in 6.25 kHz, +1000 Hz",
            48_000.0,
            1000.0,
            0.0,
            18.0,
            1.0,
            false,
        ),
        (
            "20 dB, 100 ppm, reversed",
            48_000.0,
            0.0,
            100.0,
            20.0,
            1.0,
            true,
        ),
    ];
    for (name, fs, cfo, ppm, snr, dev, inv) in cases {
        let txs = sweep(8, 11);
        let m = Imp {
            fs,
            cfo_hz: cfo,
            clock_ppm: ppm,
            snr_db: snr,
            dev_scale: dev,
            invert: inv,
            seed: 5,
            ..Imp::default()
        };
        let o = run(
            &mut rx_at(fs),
            &capture(&segs(&txs, 0.6), &m, 0.3, 2.0),
            4096,
        );
        let (found, wrong) = score(&o, &txs, "");
        let noisy = snr < 99.0;
        assert!(
            found >= if noisy { 7 } else { 8 } && wrong == 0,
            "{name}: {found} of 8, {wrong} wrong"
        );
        let csm = o
            .decodes
            .iter()
            .filter(|d| field(d, "kind") == "Call sign")
            .count();
        assert!(csm >= if noisy { 6 } else { 8 }, "{name}: {csm} call signs");
        if !noisy {
            assert!(find(&o, "Call", "UC 511", "privacy scrambled"), "{name}");
        }
    }
}

#[test]
fn messages_and_data() {
    let mut g = FrameGen::new(4242);
    let ex: Vec<u8> = (0..54).map(|i| ((i * 7 + 3) % 5 < 2) as u8).collect();
    g.sb0(0, 21, 3, "123456789");
    g.mfr_message(2, 0, 21, 3, 1, &[], 6);
    g.mfr_message(5, 0, 22, 4, 2, &ex, 4);
    g.mfr_message(9, 0, 23, 5, 4, &ex, 3);
    let da: Vec<u8> = (0..80).map(|i| ((i * 5 + 1) % 3 == 0) as u8).collect();
    let db: Vec<u8> = (0..80).map(|i| ((i * 3 + 2) % 7 < 3) as u8).collect();
    g.data(0, 24, 0, &da, &db, 6);
    let fs = 48_000.0;
    let m = Imp {
        fs,
        cfo_hz: 900.0,
        ..Imp::default()
    };
    let x = capture(&[Seg { sym: g.s, gap: 0.5 }], &m, 0.3, 2.5);
    let o = run(&mut rx_at(fs), &x, 4096);
    assert!(find(
        &o,
        "Manufacturer message",
        "UC 21",
        "manufacturer format 1, manufacturer 3, user code 21, 0 extra bits"
    ));
    assert!(find(
        &o,
        "Manufacturer message",
        "UC 22",
        &format!("18 extra bits: {}", hex_of(&ex[..18]))
    ));
    assert!(find(
        &o,
        "Manufacturer message",
        "UC 23",
        &format!("54 extra bits: {}", hex_of(&ex[..54]))
    ));
    assert!(find(&o, "Data", "TCH1", &hex_of(&da)) && find(&o, "Data", "TCH2", &hex_of(&db)));
    assert!(find(&o, "Call sign", "123456789", ""));
    // block sizes give the same rows
    let want = events(&o);
    for b in [1, 37] {
        assert_eq!(events(&run(&mut rx_at(fs), &x, b)), want, "block {b}");
    }
}

#[test]
fn noise_false_and_scan() {
    // noise, a carrier and an FM tone: no rows
    let fs = 48_000.0;
    let mut r = Rng::new(99);
    let (mut ph, mut ph2) = (0f64, 0f64);
    for mode in 0..3 {
        let x: Vec<C32> = (0..(fs * 30.0) as usize)
            .map(|_| {
                let mut v = r.cnoise(0.02);
                if mode == 1 {
                    ph += 2.0 * PI * 1000.0 / fs;
                    v += C32::new(0.1 * ph.cos() as f32, 0.1 * ph.sin() as f32);
                }
                if mode == 2 {
                    ph2 += 2.0 * PI * 1000.0 / fs;
                    ph += 2.0 * PI * 2500.0 * ph2.sin() / fs;
                    v += C32::new(0.1 * ph.cos() as f32, 0.1 * ph.sin() as f32);
                }
                v
            })
            .collect();
        assert!(
            run(&mut rx_at(fs), &x, 4096).decodes.is_empty(),
            "mode {mode}"
        );
    }
    // scan: three channels of the 351 MHz plan at different levels, tuned to 351.3 MHz at 250 ksps
    let centre = 351.3e6;
    let labels = ["351 MHz ch 15", "351 MHz ch 30", "351 MHz ch 5"];
    let amps = [0.05, 0.03, 0.02];
    let mut x: Vec<C32> = Vec::new();
    let mut all = Vec::new();
    for k in 0..3 {
        let mut txs = sweep(3, 31 + k as u32);
        for (i, t) in txs.iter_mut().enumerate() {
            t.uc = 10 * (k as u32 + 1) + i as u32;
        }
        let ch = plan()
            .iter()
            .find(|c| c.label == labels[k])
            .map_or(0.0, |c| c.hz);
        let m = Imp {
            fs: RATE,
            offset_hz: ch - centre,
            amp: amps[k],
            cfo_hz: 300.0 * (k as f64 - 1.0),
            ..Imp::default()
        };
        let f = shape(
            &segs(&txs, 0.5 + 0.2 * k as f64),
            0.3 + 0.35 * k as f64,
            1.0,
            false,
        );
        if x.is_empty() {
            x = vec![
                C32::new(0.0, 0.0);
                (f.len() as f64 / 96000.0 * RATE) as usize + (2.5 * RATE) as usize
            ];
        }
        render(&mut x, &f, &m);
        all.push(txs);
    }
    noise(
        &mut x,
        &Imp {
            fs: RATE,
            amp: 0.05,
            snr_db: 30.0,
            seed: 9,
            ..Imp::default()
        },
    );
    let mut rx = receiver();
    rx.set_tuning(centre, 0.0);
    let o = run(rx.as_mut(), &x, 4096);
    for k in 0..3 {
        let (found, wrong) = score(&o, &all[k], labels[k]);
        assert!(
            found == 3 && wrong == 0,
            "{}: {found} of 3, {wrong} wrong",
            labels[k]
        );
    }
    assert!(
        fact(&o, "mode").starts_with("scan:"),
        "{}",
        fact(&o, "mode")
    );
    assert!(fact(&o, "channel").contains("351 MHz"));
    robustness(receiver(), RATE);
}
