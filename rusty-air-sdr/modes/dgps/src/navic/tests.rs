// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NavIC: subframe FEC round trip with noise, the field layout, and the
//! generator through the receiver at stated C/N0 with Doppler and a clock error.

use super::*;

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
}

#[test]
fn subframe_fec_round_trip() {
    let mut r = Rng::new(5);
    for sigma in [0.3f32, 0.6] {
        for _ in 0..20 {
            let mut b = [0u8; BITS];
            for x in b[8..262].iter_mut() {
                *x = r.bit();
            }
            set_crc_tail(&mut b);
            let sym = encode_subframe(&b);
            assert_eq!(sym[..16], SYNC);
            let soft: Vec<f32> = sym[16..]
                .iter()
                .map(|&s| (if s != 0 { -1.0 } else { 1.0 }) + sigma * r.gauss2().0)
                .collect();
            assert_eq!(decode_symbols(&soft), Some(b));
        }
    }
    let mut b = [0u8; BITS];
    set_crc_tail(&mut b);
    b[100] ^= 1;
    assert!(!crc_ok(&b));
}

#[test]
fn field_layout() {
    // TOWC 9-25, alert 26, autonav 27, ID 28-29, WN 31-40, message ID 31-36, PRN 257-262
    let mut b = [0u8; BITS];
    let put =
        |b: &mut [u8; BITS], first: usize, len: usize, v: u32| fec::put_bits(b, first - 1, len, v);
    put(&mut b, 9, 17, 70000);
    put(&mut b, 26, 1, 1);
    put(&mut b, 31, 10, 987);
    let f = parse(&b);
    assert!(f.towc == 70000 && f.alert && !f.autonav && f.subframe == 1 && f.wn == Some(987));
    put(&mut b, 28, 2, 3);
    put(&mut b, 31, 6, 26);
    put(&mut b, 257, 6, 9);
    let g = parse(&b);
    assert!(g.subframe == 4 && g.msg_id == Some(26) && g.prn_id == Some(9) && g.wn.is_none());
}

fn run(o: GenOptions, seconds: f64, block: usize) -> (Vec<Decode>, NavicRx) {
    let mut g = NavicGen::new(o);
    let mut rx = NavicRx::new();
    let total = (seconds * FS) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        decodes.append(&mut out.decodes);
        done += n;
    }
    (decodes, rx)
}

#[test]
fn two_satellites_at_41_dbhz_with_clock_error() {
    let o = GenOptions {
        n_sats: 2,
        cn0_db: 41.0,
        doppler_hz: 2800.0,
        clock_ppm: 1.5,
        ..GenOptions::default()
    };
    let (d, rx) = run(o, 13.9, 16384);
    assert_eq!(rx.front.channels.len(), 2, "no phantom satellites");
    for (prn, towc) in [(2u8, 5000u32), (5, 5001)] {
        let mine: Vec<&Decode> = d
            .iter()
            .filter(|x| field(x, "prn") == Some(&prn.to_string()[..]))
            .collect();
        assert_eq!(mine.len(), 1, "PRN {prn}: {d:?}");
        assert_eq!(field(mine[0], "towc"), Some(&towc.to_string()[..]));
        assert_eq!(field(mine[0], "subframe"), Some("1"));
        assert_eq!(field(mine[0], "week"), Some("362"));
        let c = rx.front.channels.iter().find(|c| c.prn == prn).unwrap();
        assert!((c.cn0 - 41.0).abs() < 3.0, "C/N0 {}", c.cn0);
    }
    assert!(rx.status().locked);
}

#[test]
fn block_sizes_agree() {
    let o = || GenOptions {
        n_sats: 1,
        cn0_db: 44.0,
        ..GenOptions::default()
    };
    let sum = |b| {
        let (d, _) = run(o(), 13.9, b);
        d.iter().map(|d| d.summary.clone()).collect::<Vec<_>>()
    };
    let a = sum(4096);
    assert_eq!(a.len(), 1, "{a:?}");
    assert_eq!(a, sum(37));
    assert_eq!(a, sum(1));
}

#[test]
fn bad_input() {
    let mut rx = NavicRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 30_000],
        &mut out,
    );
    rx.process(&vec![Complex32::new(1e30, -1e30); 30_000], &mut out);
    let (d, rx2) = run(
        GenOptions {
            n_sats: 0,
            ..GenOptions::default()
        },
        2.0,
        16384,
    );
    assert!(out.decodes.is_empty() && d.is_empty() && rx2.front.channels.is_empty());
    assert!(rx.set_param("doppler_range", "3000").is_ok());
    assert!(rx.set_param("nope", "1").is_err());
}
