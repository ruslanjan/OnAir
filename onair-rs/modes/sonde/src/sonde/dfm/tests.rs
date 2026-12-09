// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Facts from rs1729/RS demod/mod/dfm09mod.c (cross-checked with einergehtnochrein/ra-firmware src/dfm/dfmgps.c):
// 2500 symbols/s Manchester (pair 10 = 0, 01 = 1; DFM-06 the opposite), 1250 bit/s. A frame is 280 bits: header 0x45CF,
// a configuration block of 7 Hamming(8,4) codewords and two data blocks of 13, each block interleaved (bit j of codeword i at
// L*j+i). Data block: 48 bits and a 4-bit id (0..8). Position mode from id 0: 2 (ellipsoid height + geoid difference in id 5),
// 3 and 4 (mean sea level). Id 8: date, time and the number of satellites. Configuration: 4-bit channel and a 24 bit float;
// channels 0..4 are the thermistor measurement (Epcos B57540G0502 polyfit), the battery in channel 5, the serial number in the
// last channel (two 16 bit halves for DFM-09/17, 6 hex digits for DFM-06).
// Not in the sources: humidity and pressure of the DFM-09P / 17P, burst / kill timers.

use super::*;
#[test]
fn hamming() {
    for n in 0..16u8 {
        let c = hamming84_encode(n);
        assert_eq!(hamming84_decode(c), (n, 0));
        for k in 0..8 {
            assert_eq!(hamming84_decode(c ^ (1 << k)), (n, 1));
        }
    }
}
#[test]
fn roundtrip_variants() {
    for (var, ser, sub) in [
        (9, "20912345", "DFM-09"),
        (17, "23012345", "DFM-17"),
        (6, "A1B2C3", "DFM-06"),
    ] {
        let mut t = Truth {
            serial: ser.into(),
            lat: 52.2,
            lon: 13.4,
            alt_m: 15000.0,
            v_speed: 5.0,
            h_speed: 8.0,
            heading_deg: 45.0,
            unix_time: 1.8e9,
            temp_c: -50.0,
            ..Truth::default()
        };
        let mut d = Dfm::new();
        let mut out = Vec::new();
        for f in 0..60 {
            t.frame = f;
            d.push(&symbols(&t, var), None, f as f64 * FRAME_PERIOD_S, &mut out);
        }
        let good: Vec<_> = out
            .iter()
            .filter(|f| f.crc_ok && !f.serial.is_empty())
            .collect();
        assert!(good.len() > 5, "{var}: {out:?}");
        let f = good.last().unwrap();
        assert_eq!(f.serial, ser);
        assert_eq!(f.subtype, sub);
        let (la, lo, al) = f.pos.unwrap();
        assert!(
            (la - 52.2).abs() < 1e-6 && (lo - 13.4).abs() < 1e-6 && (al - 15000.0).abs() < 0.02,
            "{al}"
        );
        assert!(
            (f.temp_c.unwrap() + 50.0).abs() < 0.5,
            "{var} {:?}",
            f.temp_c
        );
        assert!((f.time.unwrap() - 1.8e9).abs() < 1.0);
    }
}
