// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

const KINDS: [&str; 8] = [
    "Query",
    "ACK",
    "QueryRep",
    "QueryAdjust",
    "NAK",
    "Select",
    "Req_RN",
    "Read",
];

fn kinds(o: &rusty_air_sdr_core::RxOutput) -> Vec<String> {
    o.decodes
        .iter()
        .map(|d| {
            d.fields
                .iter()
                .find(|f| f.0 == "kind")
                .map(|f| f.1.clone())
                .unwrap_or_default()
        })
        .collect()
}
fn all(o: &rusty_air_sdr_core::RxOutput) -> bool {
    kinds(o) == KINDS
}
fn sigma(cnr: f64, fs: f64) -> f64 {
    (10f64.powf(-cnr / 10.0) * fs / 600e3 / 2.0).sqrt()
}

#[test]
fn content() {
    let o = run(
        receiver().as_mut(),
        &uhf_reader(Uhf::default(), &sequence(), RATE, 0.002),
        4096,
    );
    assert!(all(&o), "{:?}", kinds(&o));
    let s: Vec<&str> = o.decodes.iter().map(|d| d.summary.as_str()).collect();
    assert!(
        s[0].starts_with("Query Q=4 S2:")
            && s[0].contains("Miller 4")
            && s[0].contains("16 slots")
            && s[0].contains("target B")
    );
    assert!(s[1].starts_with("ACK BEEF:"));
    assert!(s[5].contains("1010011100110101") && s[5].contains("from bit 32"));
    assert!(s[6].starts_with("Req_RN 1234:"));
    assert!(s[7].contains("4 words") && s[7].contains("User") && s[7].contains("A5A5"));
    assert!(fact(&o, "Tari (data-0)").starts_with("12.5"));
}

#[test]
fn timing_offsets() {
    for fs in [1.0e6, 2.4e6] {
        for tari in [6.25e-6, 12.5e-6, 25e-6] {
            for one in [1.5, 2.0] {
                if fs < 2.3e6 && tari < 7e-6 {
                    continue;
                }
                let u = Uhf {
                    tari,
                    one,
                    trcal_rt: if tari < 7e-6 { 1.5 } else { 2.5 },
                    depth: 0.85,
                    ..Uhf::default()
                };
                let mut rx = X40Rx::new(ID, Kind::Decoder, fs, Box::<UhfDec>::default());
                let o = run(&mut rx, &uhf_reader(u, &sequence(), fs, 0.002), 4096);
                assert!(all(&o), "fs {fs} tari {tari} one {one}: {:?}", kinds(&o));
            }
        }
    }
    for ppm in [10000.0, -10000.0] {
        let u = Uhf {
            tari_ppm: ppm,
            ..Uhf::default()
        };
        assert!(
            all(&run(
                receiver().as_mut(),
                &uhf_reader(u, &sequence(), RATE, 0.002),
                4096
            )),
            "{ppm}"
        );
    }
    for off in [80000.0, -80000.0] {
        let mut x = uhf_reader(Uhf::default(), &sequence(), RATE, 0.002);
        let mut ph = 0f64;
        for (i, v) in x.iter_mut().enumerate() {
            // offset plus 20 kHz/s drift
            ph += 2.0 * PI * (off + 20000.0 * i as f64 / RATE) / RATE;
            *v *= C32::new(ph.cos() as f32, ph.sin() as f32);
        }
        assert!(all(&run(receiver().as_mut(), &x, 4096)), "offset {off}");
    }
    // a wrong CRC is not listed
    let mut q = query(3, 0, 0, 0, 0, 0, 0);
    if let Some(l) = q.last_mut() {
        *l ^= 1;
    }
    let mut r = read(1, 0, 2, 7);
    r[20] ^= 1;
    let o = run(
        receiver().as_mut(),
        &uhf_reader(
            Uhf::default(),
            &[(q, true), (r, false), (ack(0x0F0F), false)],
            RATE,
            0.002,
        ),
        4096,
    );
    assert_eq!(kinds(&o), ["ACK"]);
}

#[test]
fn noise_blocks_robust() {
    // CNR 20 dB in 600 kHz (depth 90 %): every command, nothing extra
    for s in 1..=4 {
        let mut x = uhf_reader(Uhf::default(), &sequence(), RATE, 0.002);
        add_noise(&mut x, sigma(20.0, RATE), s);
        assert!(all(&run(receiver().as_mut(), &x, 4096)), "seed {s}");
    }
    let x = uhf_reader(Uhf::default(), &sequence(), RATE, 0.002);
    for b in [1, 37] {
        assert!(all(&run(receiver().as_mut(), &x, b)), "block {b}");
    }
    for k in 0..4u64 {
        let mut x = vec![C32::new((k % 2) as f32, 0.0); (RATE * 3.0) as usize];
        add_noise(&mut x, sigma(20.0, RATE), 50 + k);
        assert!(
            run(receiver().as_mut(), &x, 4096).decodes.is_empty(),
            "false commands {k}"
        );
    }
    robustness(receiver(), RATE);
}
