// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn hex_right(bits: &[u8]) -> String {
    let n = bits.len();
    let pad = (4 - n % 4) % 4;
    let mut s = String::new();
    let mut i = -(pad as i64);
    while i < n as i64 {
        let mut v = 0;
        for k in 0..4 {
            let j = i + k;
            v = v * 2 + if j >= 0 { bits[j as usize] } else { 0 };
        }
        s.push(char::from_digit(v as u32, 16).unwrap().to_ascii_uppercase());
        i += 4;
    }
    s
}

#[test]
fn spec_vector() {
    let hex = "40008040EC040A4AF252A2C22A04B2829272B2A272AA";
    let mut info = [0u8; INFO_BITS];
    for i in 0..22 {
        let v = u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).unwrap();
        for k in 0..8 {
            info[i * 8 + k] = (v >> (7 - k)) & 1;
        }
    }
    let mut body = encode_info(&info);
    let v = (0..14).fold(0u32, |v, i| v * 2 + body[176 + i] as u32);
    assert!(v == 0x1C10 || v == 0x3704, "crc {v:04X}");
    assert_eq!(hex_right(&body[190..272]), "24202A6000892ADDF597B");
    assert!(mod82(&body, 0).zero());
    body[5] ^= 1;
    body[200] ^= 1;
    let e = error_table().get(&mod82(&body, 0)).copied();
    assert!(e == Some((5, 200)), "{e:?}");
}

fn count(o: &rusty_air_sdr_core::RxOutput, k: &str) -> usize {
    o.decodes
        .iter()
        .filter(|d| d.summary.starts_with(k))
        .count()
}

#[test]
fn blocks_both_polarities() {
    for inv in [false, true] {
        let mut x = darc_signal(RATE, 60, 0, inv, inv as usize, false, 11);
        add_noise(&mut x, 0.022, 18); // about 30 dB CNR in 200 kHz
        let o = run(receiver().as_mut(), &x, 4096);
        assert!(o.decodes.len() >= 50, "inv {inv}: {}", o.decodes.len());
        for k in [
            "Service block",
            "Short message channel",
            "Long message channel",
            "Block message channel",
        ] {
            assert!(count(&o, k) >= 8, "{k}");
        }
    }
}

#[test]
fn bit_errors_and_rates() {
    for e in 1..=2 {
        let x = darc_signal(RATE, 60, e, false, 0, false, 21);
        let o = run(receiver().as_mut(), &x, 4096);
        assert!(o.decodes.len() >= 50, "{e} errors: {}", o.decodes.len());
    }
    // 500 kHz input through the same decoder
    let mut rx = X40Rx::new(ID, Kind::Decoder, 500_000.0, Box::new(DarcRx::new()));
    let x = darc_signal(500_000.0, 40, 0, false, 0, false, 3);
    let o = run(&mut rx, &x, 4096);
    assert!(o.decodes.len() >= 32, "500k: {}", o.decodes.len());
}

#[test]
fn blocks_noise_robust() {
    let x = darc_signal(RATE, 30, 0, false, 0, false, 2);
    let a = run(receiver().as_mut(), &x, 1);
    let b = run(receiver().as_mut(), &x, 37);
    let c = run(receiver().as_mut(), &x, 4096);
    let s = |o: &rusty_air_sdr_core::RxOutput| {
        o.decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect::<Vec<_>>()
    };
    assert!(a.decodes.len() >= 22);
    assert_eq!(s(&a), s(&b));
    assert_eq!(s(&a), s(&c));
    let x = darc_signal(RATE, 60, 0, false, 0, true, 31);
    assert!(run(receiver().as_mut(), &x, 4096).decodes.is_empty());
    robustness(receiver(), RATE);
}
