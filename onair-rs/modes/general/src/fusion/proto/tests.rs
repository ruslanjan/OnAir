// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn golay_crc_fich_dch() {
    for d in [0u16, 0x123, 0xFFF] {
        assert_eq!(golay24_decode(golay24(d) ^ 0x10_0101), Some((d, 3)));
    }
    let f = Fich {
        fi: 1,
        dt: 2,
        fn_: 5,
        ft: 7,
        sql_code: 42,
        ..Fich::default()
    };
    let soft: Vec<f32> = fich_encode(&f)
        .iter()
        .map(|&b| if b != 0 { 1.0 } else { -1.0 })
        .collect();
    assert_eq!(fich_decode(&soft).map(|x| x.0), Some(f));
    for n in [10, 20] {
        let u: Vec<u8> = (0..n as u8).map(|x| x.wrapping_mul(37)).collect();
        let mut soft: Vec<f32> = dch_encode(&u)
            .iter()
            .map(|&b| if b != 0 { 1.0 } else { -1.0 })
            .collect();
        soft[3] = -soft[3];
        soft[50] = -soft[50];
        assert_eq!(dch_decode(&soft), Some(u));
    }
    let v: Vec<u8> = (0..49).map(|i| (i * 7 % 3 == 0) as u8).collect();
    assert_eq!(&vd2_voice_decode(&vd2_voice_encode(&v))[..], &v[..]);
    for (la, lo) in [
        (54.6872, 25.2797),
        (-33.86, 151.21),
        (40.0, -3.7),
        (1.5, 5.25),
        (60.0, 105.5),
    ] {
        let (a, b, r) = gps_parse(&gps_block(la, lo, 0x30)).unwrap();
        assert!((a - la).abs() < 2e-4 && (b - lo).abs() < 2e-4, "{a} {b}");
        assert_eq!(r, "FT-3D");
    }
}
